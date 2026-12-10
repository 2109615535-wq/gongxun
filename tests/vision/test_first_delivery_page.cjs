const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const {pathToFileURL}=require('node:url');

const html=path.resolve(process.argv[4]||path.join(__dirname,'../../tools/vision_xy.html'));
const moduleStub={exports:{}};
vm.runInNewContext(fs.readFileSync(html,'utf8').match(/<script>([\s\S]*?)<\/script>/)[1],{module:moduleStub});
const V=moduleStub.exports;
const fixtures=fs.readFileSync(process.argv[2],'utf8');
const info=Buffer.from(fixtures.match(/^WIRE BOOT ([\da-f]+)$/mi)[1],'hex');
assert.equal(V.decodeBinary(info.subarray(0,info.indexOf(0))).data.reset_flags,0x06000000);
function fixtureFrames(input,label){
  const frames=[];
  for(const m of input.matchAll(new RegExp('^WIRE '+label+' ([\\da-f]+)$','gmi'))){
    const bytes=Buffer.from(m[1],'hex');
    for(let start=0,end=bytes.indexOf(0);end>=0;start=end+1,end=bytes.indexOf(0,start)){
      const b=bytes.subarray(start,end);
      const packet=V.decodeBinary(b);
      if(![12,13].includes(packet.type))continue;
      const raw=[];
      for(let i=0;i<b.length;){
        const size=b[i++];
        for(let j=1;j<size;j++)raw.push(b[i++]);
        if(size!==255&&i<b.length)raw.push(0);
      }
      frames.push({packet,type:packet.type,start:packet.data.request_start??0,body:raw.slice(10,-2)});
    }
  }
  return frames;
}
const rawFrames=fixtureFrames(fixtures,'FIRST');
const packets=rawFrames.map(frame=>frame.packet);
const runs=new V.Key2Runs();
const run=runs.meta(packets[0].data);
assert.equal(run.meta.schema_version,3);
for(const p of packets.slice(1))runs.chunk(p.data);
assert(runs.summary(run).complete);
const jsonl=V.key2Jsonl(runs,run);
const rows=jsonl.trimEnd().split('\n').map(JSON.parse);
assert.equal(rows[0].format,'key3-weighted-delivery-run');
assert.equal(rows[0].version,4);
assert.equal(rows[0].retreat_cm,15);
assert.equal(rows[0].retreat_speed_cm_s,50);
assert.equal(rows[1].stage,116);
const end=rows.at(-2);
assert.equal(end.stage,208);
assert.equal(end.reason,22);
assert.equal(end.outcome,4);
assert.equal(end.released_count,1);
assert(!rows.some(row=>row.type==='DELIVERY'));
function expectGripWait(steps,trip,gripStage,returnStage){
  const closed=steps.find(r=>r.first_delivery&&r.trip===trip&&r.stage===gripStage&&r.reason===47);
  const black=closed?.target_kind===2;
  const backing=steps.find(r=>r.first_delivery&&r.trip===trip&&r.stage===gripStage&&r.reason===134);
  const returning=steps.find(r=>r.trip===trip&&r.from===gripStage&&r.stage===returnStage);
  const proof=steps.find(r=>r.type==='LOWER_DIAG'&&r.tick===returning?.tick&&r.stage===gripStage);
  assert(closed&&backing&&proof&&returning&&closed.cargo===0&&returning.cargo>0);
  assert.equal(backing.relative_ms-closed.relative_ms,300);
  assert(returning.tick>backing.tick);
  assert(Math.hypot(returning.x-backing.x,returning.y-backing.y)<5);
  if(black){
    const advance=steps.find(r=>r.first_delivery&&r.trip===trip&&r.stage===203&&r.reason===155);
    assert.equal(returning.cargo,2);
    if(advance) assert(advance.tick<closed.tick&&Math.hypot(closed.x-advance.x,closed.y-advance.y)<35);
  }
}
expectGripWait(rows,1,204,206);
{
  const first=taggedRun(fixtures,'FIRST_WEIGHTED_GREEN').trimEnd().split('\n').map(JSON.parse);
  assert(first.some(row=>row.type==='DECISION'&&row.stage===201&&row.trip===1&&row.new_kind===1));
  assert(first.some(row=>row.type==='REPLAY_TARGET'&&row.track_id===1));
  assert(first.some(row=>row.type==='REPLAY_TARGET'&&row.track_id===2));
  assert(!first.some(row=>row.first_delivery&&row.stage===210));
}

{
  const crowded=taggedRun(fixtures,'DENSE_LOWER').trimEnd().split('\n').map(JSON.parse);
  const frames=crowded.filter(row=>row.type==='LOWER_DIAG').flatMap(row=>row.frames);
  assert.deepEqual(frames.map(frame=>frame.objects.length),[24,24,24]);
  assert(frames.every(frame=>frame.in_window&&frame.vote===2));
}
{
  const packets=fixtureFrames(fixtures,'REPLAY_SCENE').map(f=>f.packet);
  const sessions=new V.Key2Runs(),sample=sessions.meta(packets[0].data);
  assert.equal(sample.meta.stream_ack,0);
  for(const p of packets.slice(1))sessions.chunk(p.data);
  assert(sessions.summary(sample).complete);
  const records=sessions.records(sample),time=r=>(r.tick-sample.meta.start_tick)>>>0;
  const motions=records.filter(r=>r.type==='REPLAY_MOTION');
  assert.equal(motions.length,3);
  assert(!motions[2].drive);
  const before=V.recordedFieldAt(records,sample.meta.start_tick,time(motions[0]));
  assert.deepEqual(Array.from(before.tracks,p=>p.track_id),[42,71]);
  assert.equal(before.pose.x,150);
  assert.equal(before.upper[0].kind,3);
  assert.equal(before.sector.points[0].x,156);
  const after=V.recordedFieldAt(records,sample.meta.start_tick,time(motions[1]));
  assert.deepEqual(Array.from(after.tracks,p=>p.track_id),[42]);
  assert.equal(after.tracks[0].x,124);
  assert.equal(after.pose.yaw,20);
  assert.equal(after.upper.length,0);
  assert.equal(after.sector.points.length,0);
  const incomplete=records.filter(r=>r.seq!==motions[0].seq);
  assert(V.recordedFieldAt(incomplete,sample.meta.start_tick,time(motions[1])).missing);
  console.log('PASS: timestamped map replay reconstructs add, move, delete, pose and live upper overlay');
}
{
  const pair=taggedRun(fixtures,'PAIR_PARTNER').trimEnd().split('\n').map(JSON.parse);
  const pickups=pair.filter(row=>row.type==='PICKUP');
  const plan=pickups.find(row=>row.event===0&&row.target_kind===2&&row.mate_kind===1);
  assert(plan && plan.separation_cm<=10 && plan.depth_cm<=4 && plan.blockers===0);
  assert(Math.abs(plan.expected-11.7)<.0001 && Math.abs(plan.weight-plan.expected/plan.seconds)<.00001);
  const received=pickups.find(row=>row.event===2&&row.trip===2);
  assert(received&&received.target_kind===1&&received.mate_kind===2&&received.received===1);
  const scene=V.recordedFieldAt(pair.filter(row=>Number.isInteger(row.seq)),pair[0].start_tick,received.relative_ms);
  assert.equal(scene.pickup.received,1);
  console.log('PASS: planned black/green pair, geometric and scoring fields, green-only receipt replay and export');
}
{
  const entry=taggedRun(fixtures,'PICKUP_ENTRY').trimEnd().split('\n').map(JSON.parse);
  const blocked=entry.find(row=>row.type==='PICKUP'&&row.event===3);
  const opened=entry.find(row=>row.type==='PICKUP'&&row.event===4);
  assert(blocked&&blocked.target_kind===3&&blocked.blockers>=1&&opened&&opened.seq>blocked.seq);
  assert(entry.some(row=>row.first_delivery&&row.stage===201&&row.reason===144));
  console.log('PASS: real detour blockage and a newly usable entrance are exported in order');
}
const plans=rows.filter(row=>row.type==='PLAN');
assert(plans.some(row=>row.stage===203&&row.next_kind===1));
assert(plans.some(row=>row.stage===206&&row.next_kind===3&&
  row.next.x===(end.team===1?165:135)&&row.next.y===(end.team===1?68:232)));
assert(plans.some(row=>row.stage===207&&row.next_kind===4&&row.next.y===(end.team===1?38:262)));
assert(plans.some(row=>row.stage===208&&row.next_kind===2&&row.next.y===(end.team===1?53:247)));
const release=rows.find(r=>r.from===207&&r.stage===208);
assert(Math.abs(release.y-(end.team===1?38:262))<.01);
const pitch=rows.find(row=>row.type==='INSERT_PITCH');
assert(pitch.stage===207&&pitch.imu_frame>0&&Math.abs(pitch.pitch_deg+4.01)<.001&&
  Math.abs(pitch.insert_cm-36)<.01&&Math.abs(pitch.yaw_error_deg)<.01&&pitch.tick===release.tick);
assert.equal(release.reason,149);
{
  const timeoutRows=taggedRun(fixtures,'INSERT_TIMEOUT').trimEnd().split('\n').map(JSON.parse);
  const push=timeoutRows.find(row=>row.first_delivery&&row.stage===207);
  const retreat=timeoutRows.find(row=>row.first_delivery&&row.from===207&&row.stage===208);
  assert.equal(retreat.tick-push.tick,2500);
  assert.match(retreat.reason_name,/推进满 2\.5 秒.*前进 30 cm/);
  assert(!timeoutRows.some(row=>row.type==='INSERT_PITCH'));
  console.log('PASS: KEY3 207 timeout exports a distinct retreat reason at 2500 ms');
}
assert(plans.every((row,i)=>i===0||row.tick-plans[i-1].tick>=250));
assert(rows.some(row=>row.stage===207&&row.reason===148&&row.substage===86));
assert.match(rows.at(-1).final_result,/KEY4/);
assert(rows.some(row=>row.stage===201&&row.trip===1));
assert(!rows.some(row=>row.trip>1));
assert.match(String.fromCharCode(...Buffer.from(V.command(9,'K',[3]))),/^C1,9,K,3\*/);
assert.equal(V.taskName({step:106}),'接近物资区库前点');
assert.equal(V.taskName({step:112}),'张爪原地摆转');
{
  const rows=taggedRun(fixtures,'UPPER_WAIT').trimEnd().split('\n').map(JSON.parse);
  const waiting=rows.filter(r=>r.type==='FIRST'&&r.stage===202&&r.reason===7);
  const ended=rows.find(r=>r.type==='END');
  assert.deepEqual(waiting.map(r=>r.upper_observation.status),['overflow','fault']);
  assert.equal(waiting[0].upper_age_ms,196);
  assert.deepEqual(waiting[0].upper_observation,{status:'overflow',status_code:4,available:false,
    fresh:false,connected:true,target_count:0,aligned:false});
  assert.equal(ended.upper_observation.status,'fault');
  assert.equal(ended.upper_age_ms,161);
  assert.equal(ended.relative_ms-waiting[0].relative_ms,3000);
  assert.equal(V.key3UpperObservation({evidence:3}),null);
  console.log('PASS: KEY3 wait exports the raw upper status, availability, age and state changes');
}
{
  const dump=taggedRun(fixtures,'CHASE_DRIVE');
  const chase=dump.trimEnd().split('\n').map(JSON.parse).filter(row=>row.type==='CHASE_DRIVE');
  assert.deepEqual(chase.map(row=>row.stage),[203,203,203]);
  assert.deepEqual(chase.map(row=>row.drive_enabled),[true,false,true]);
  assert.equal(chase[1].tick-chase[0].tick,500);
  assert.equal(chase[0].target_forward_cm_s,50);
  assert.equal(chase[0].target_turn_deg_s,-75.5);
  assert(chase[0].wheels.every((wheel,i)=>wheel.motor===i+1&&wheel.target_cm_s>0));
  assert.deepEqual(chase[0].wheels.map(w=>w.measured_cm_s),[18.8,-9.4,0,0]);
  assert.deepEqual(chase[0].wheels.map(w=>w.pwm_percent),[8,10,20,40]);
  assert(chase[1].wheels.every(w=>w.pwm_percent===0&&w.target_cm_s===0));
  assert.equal(chase[2].target_turn_deg_s,25);
  console.log('PASS: KEY3 203 decodes drive, commands, four wheel targets, measured speeds and PWM into JSONL');
}
{
  const events=taggedRun(fixtures,'BLOCK_A').trimEnd().split('\n').map(JSON.parse);
  assert(events.some(e=>e.first_delivery&&e.from===203&&e.stage===204&&e.reason===147&&e.target_kind===2));
  expectGripWait(events,2,204,206);
}
for(const [label,option] of [['BLOCK_B',1],['BLOCK_D',3]]){
  const output=taggedRun(fixtures,label);
  const events=output.trimEnd().split('\n').map(JSON.parse);
  const decision=events.find(e=>e.type==='BLOCK_OPTIONS'&&e.option===option);
  assert(decision&&decision.seconds[option]>0&&decision.weights[option]>0,label);
  assert.equal(decision.rejection_reasons,undefined,label);
  assert.equal(decision.seconds[2],0,label);
  assert.equal(decision.weights[2],0,label);
  assert(!events.some(e=>e.type==='SWING'),label);
  if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-'+label+'.jsonl'),output,'utf8');
}
for(const label of ['SWING_TIE','SWING_RIGHT']){
  const output=taggedRun(fixtures,label);
  const events=output.trimEnd().split('\n').map(JSON.parse);
  const entry=events.find(e=>e.first_delivery&&e.stage===112&&e.reason===116);
  const right=label==='SWING_RIGHT';
  assert.equal(entry.from,203);
  const proof=events.find(e=>e.type==='LOWER_DIAG'&&e.stage===112&&e.reason===116);
  assert(proof?.frames.some(f=>f.objects.some(o=>o.kind===4&&o.in_roi)));
  assert(!events.some(e=>e.type==='BLOCK_OPTIONS'||e.type==='MOUTH_REVERSE'));
  const phases=events.filter(e=>e.type==='SWING');
  assert.deepEqual(phases.map(e=>e.reason),[116,117,124,172,173]);
  assert(phases.every(e=>e.stage===112&&e.block_kind===4&&e.direction===(right?'右':'左')));
  assert.equal(phases[0].left_count>phases[0].right_count,right);
  assert(Math.abs(phases[1].relative_deg-(right?135:-135))<=2);
  assert(Math.abs(phases[2].relative_deg)<=2);
  assert.equal(phases[4].relative_ms-phases[3].relative_ms,1000);
  assert(Math.abs(phases[4].relative_deg-(right?135:-128))<=2);
  assert(events.some(e=>e.first_delivery&&e.from===112&&
    e.stage===(right?202:201)&&e.reason===(right?174:175)));
  if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-'+label+'.jsonl'),output,'utf8');
}
for(const [label,kind] of [['SWING_NEW_GREEN',1],['SWING_NEW_ORANGE',3]]){
  const rows=taggedRun(fixtures,label).trimEnd().split('\n').map(JSON.parse);
  const choice=rows.find(row=>row.from===112&&row.stage===202&&row.reason===176);
  assert.equal(choice?.target_kind,kind);
  assert.equal(choice.reason_name,'摆转回正后按当前画面重新选物');
  assert(rows.some(row=>row.type==='DECISION'&&row.reason===176&&row.new_kind===kind));
  assert(!rows.some(row=>row.type==='SWING'&&row.reason===172));
}
console.log('PASS: ABD route decisions and direct blue-in-claw swing decode through the desktop JSONL exporter');
{
  const output=taggedRun(fixtures,'BLOCK_D_SEARCH');
  const events=output.trimEnd().split('\n').map(JSON.parse);
  const d=events.find(r=>r.type==='BLOCK_OPTIONS'&&r.option===3);
  assert(d);
  assert.deepEqual(d.weights,[0,0,0,0]);
  assert.equal(d.option_name,'D 换观察位');
  assert.deepEqual(d.rejection_reasons[0],['类别不计分']);
  assert(d.rejection_reasons[1].includes('蓝块挡路'));
  assert.deepEqual(d.rejection_reasons[2],[]);
  assert(d.rejection_reasons[3].includes('无其他合格候选'));
  const sites=events.filter(r=>r.first_delivery && r.stage===210&&r.reason===122);
  assert.equal(sites.length,2);
  assert(Math.hypot(sites[0].x-d.x,sites[0].y-d.y)>16);
  assert(Math.hypot(sites[1].x-sites[0].x,sites[1].y-sites[0].y)>16);
  assert(events.some(r=>r.type==='PLAN'&&r.stage===210&&r.next_kind===2));
  assert(events.some(r=>r.first_delivery&&r.stage===203&&r.target_kind===2&&r.tick>=sites[1].tick));
  for(const label of ['FIELD_A_32323','FIELD_A_NO_UPPER','BLOCK_RIGHT_CONTINUOUS']){
    const record=taggedRun(fixtures,label);
    const rows=record.trimEnd().split('\n').map(JSON.parse);
    const decision=rows.find(r=>r.type==='BLOCK_OPTIONS');
    if(label==='BLOCK_RIGHT_CONTINUOUS') {
      assert.equal(decision.option,1);
      assert.equal(decision.block_kind,4);
      assert.equal(rows.filter(r=>r.type==='BLOCK_OPTIONS'&&r.option===1).length,2);
    }else{
      assert(rows.some(r=>r.first_delivery&&r.from===203&&r.stage===204&&r.target_kind===1&&r.reason===147));
    }
    if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-'+label+'.jsonl'),record,'utf8');
  }
  if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-BLOCK_D_SEARCH.jsonl'),output,'utf8');
  for(const label of ['TARGET_FRAME_GREEN','TARGET_FRAME_ORANGE']){
    const samples=taggedRun(fixtures,label);
    const options=samples.trimEnd().split('\n').map(JSON.parse).filter(r=>r.type==='BLOCK_OPTIONS');
    assert.equal(options.length,1,label); // The same-kind neighbour does not trigger the comparison.
    assert.notEqual(options[0].block_kind,options[0].target_kind,label);
    if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-'+label+'.jsonl'),samples,'utf8');
  }
  if(process.env.KEY3_PRE_FRAME_WIRE){
    const old=taggedRun(fs.readFileSync(process.env.KEY3_PRE_FRAME_WIRE,'utf8'),'BLOCK_ZERO_REASONS');
    const legacy=old.trimEnd().split('\n').map(JSON.parse).find(r=>r.type==='BLOCK_OPTIONS'&&r.option===4);
    assert(legacy && legacy.rejection_masks===undefined && legacy.rejection_reasons===undefined);
    console.log('PASS: previous all-zero BLOCK_OPTIONS record decodes without invented rejection reasons');
  }
  console.log('PASS: D exports search movement; the legal mouth load takes over with or without an upper frame');
}
for(const [label,reason] of [['ORANGE_RECHECK_OK',130],['ORANGE_RECHECK_EMPTY',131],['ORANGE_RECHECK_TIMEOUT',146]]){
  const events=taggedRun(fixtures,label).trimEnd().split('\n').map(JSON.parse);
  const backup=events.find(r=>r.type==='LOWER_DIAG'&&r.reason===128);
  assert(backup?.frames.some(frame=>frame.vote_name==='橙块在爪区外，待复验'));
  assert.equal(events.some(r=>r.first_delivery&&r.stage===111&&r.reason===129),reason!==130);
  assert(events.some(r=>r.first_delivery&&r.stage===(reason===130?206:203)&&r.reason===reason));
}
{
  const events=taggedRun(fixtures,'DENSE_ROUTE').trimEnd().split('\n').map(JSON.parse);
  const choices=events.filter(r=>r.type==='BLOCK_OPTIONS');
  assert.equal(choices.length,1);
  assert.equal(choices[0].option,1);
  assert.equal(choices[0].weights[0],0);
  assert.equal(choices[0].at_mouth,false);
  assert(!events.some(r=>r.first_delivery&&r.trip===2&&r.target_kind===3));
}
console.log('PASS: orange ROI ambiguity and closed reverse decode; a viable crowded route keeps its detour');
{
  const rows=taggedRun(fixtures,'ROUTE_RECHECK_TIMEOUT').trimEnd().split('\n').map(JSON.parse);
  const waiting=rows.find(r=>r.first_delivery&&r.stage===203&&r.reason===133);
  const timeout=rows.find(r=>r.first_delivery&&r.from===203&&r.stage===201&&r.reason===136);
  const next=rows.find(r=>r.first_delivery&&r.from===201&&r.stage===202&&r.tick>timeout?.tick);
  assert(waiting&&timeout&&next&&waiting.target_kind===3&&next.target_kind===1);
  assert.equal(timeout.relative_ms-waiting.relative_ms,400);
  assert.match(timeout.reason_name,/路线复核超时/);
  console.log('PASS: KEY3 203 recheck timeout and 201 reselection export to JSONL');
}
{
  const rows=taggedRun(fixtures,'MAP_TARGET_APPROACH').trimEnd().split('\n').map(JSON.parse);
  assert(rows.some(r=>r.first_delivery&&r.stage===202&&r.reason===1&&r.target_kind===3));
  assert(!rows.some(r=>r.first_delivery&&(r.stage===205||r.stage===210)));
  assert(!rows.some(r=>r.type==='BLOCK_OPTIONS'));
  console.log('PASS: map-target replay exports a continued orange approach without route abandonment');
}
if(process.argv[3])fs.writeFileSync(process.argv[3],jsonl,'utf8');
console.log('PASS: KEY3 binary -> version-4 JSONL, pitch trigger and 15 cm plan, KEY4 interrupts reversing');

{
  const startup=taggedRun(fixtures,'STARTUP').trimEnd().split('\n').map(JSON.parse);
  const phases=startup.filter(r=>r.first_delivery&&r.type!=='END');
  assert.deepEqual(phases.slice(0,4).map(r=>[r.stage,r.reason,r.stage_name]),[
    [116,162,'开局驶向打散点'],
    [117,163,'原地转一圈打散'],
    [118,164,'开局直退 20 cm'],
    [100,165,'首送初始化'],
  ]);
  assert(phases.some(r=>r.from===100&&r.stage===201&&r.trip===1));
  assert.equal(V.taskName({step:118}),'开局直退 20 cm');
  const pile=taggedRun(fixtures,'STARTUP_PILE').trimEnd().split('\n').map(JSON.parse);
  const lock=pile.find(row=>row.type==='FIRST'&&row.stage===116&&row.reason===169);
  assert.equal(lock?.reason_name,'连续两帧确认物块堆，锁定堆心驶入');
  assert(pile.some(row=>row.type==='PLAN'&&row.stage===116&&row.tick>=lock.tick&&
    row.goal.x===132&&row.goal.y===170));
  assert(pile.some(row=>row.type==='FIRST'&&row.from===116&&row.stage===117&&row.reason===170));
  console.log('PASS: KEY3 opening pile lock and fallback decode from firmware');
}
{
  const rows=taggedRun(fixtures,'PILE_CLEAR').trimEnd().split('\n').map(JSON.parse);
  assert.deepEqual(rows.filter(r=>r.first_delivery&&r.stage===114&&r.type==='FIRST').map(r=>r.reason),[151,152,153]);
  assert(rows.some(r=>r.type==='REPLAY_MOTION'&&r.stage===114&&r.target_turn===270&&r.target_forward===0));
  const resumed=rows.find(r=>r.first_delivery&&r.from===114&&r.stage===201);
  assert(resumed&&rows.some(r=>r.first_delivery&&r.from===202&&r.stage===203&&r.tick>=resumed.tick));
  console.log('PASS: KEY3 pile approach, full spin and return to pursuit decode from firmware');
}

for(const [label,stage,reason] of [['ADVANCE_CARGO',204,47],['ADVANCE_UNLOCKED',204,47],['ADVANCE_WRONG',201,156],['ADVANCE_EMPTY',201,157]]){
  const rows=taggedRun(fixtures,label).trimEnd().split('\n').map(JSON.parse);
  assert(rows.some(r=>r.first_delivery&&r.reason===155));
  assert(rows.some(r=>r.first_delivery&&r.stage===stage&&r.reason===reason));
  if(label==='ADVANCE_WRONG')assert(rows.some(r=>r.first_delivery&&r.stage===111&&r.reason===156));
  if(label==='ADVANCE_EMPTY')assert(rows.some(r=>r.type==='DECISION'&&r.trip===2&&r.stage===201&&r.new_kind===1));
}

function taggedRun(input,label){
  const sessions=new V.Key2Runs();
  let selected;
  for(const {packet:p} of fixtureFrames(input,label)){
    if(p.type===12)selected=sessions.meta(p.data);
    if(p.type===13)sessions.chunk(p.data);
  }
  assert(selected && sessions.summary(selected).complete);
  return V.key2Jsonl(sessions,selected);
}
{
  const dump=taggedRun(fixtures,'MOUTH_REVERSE_30');
  const steps=dump.trimEnd().split('\n').map(JSON.parse);
  const segments=steps.filter(row=>row.type==='MOUTH_REVERSE');
  assert.deepEqual(segments.map(row=>[row.segment,row.phase]),[
    [1,'enter'],[1,'segment_start'],[1,'segment_stop'],[1,'recheck'],
    [2,'segment_start'],[2,'segment_stop'],[2,'recheck']]);
  assert(segments.every(row=>row.stage===111&&row.reason===65&&row.target_name==='橙块'));
  assert.equal(segments[0].roi_count,2);
  assert.deepEqual(segments[0].roi_kinds,['绿块','橙块']);
  const stops=segments.filter(row=>row.phase==='segment_stop');
  assert(stops.every(row=>Math.abs(row.distance_cm-15)<.01&&row.frame_id===null));
  const checks=segments.filter(row=>row.phase==='recheck');
  assert.deepEqual(checks.map(row=>row.mouth_result),['occupied','empty']);
  assert.deepEqual(checks.map(row=>row.roi_kinds),[['绿块','橙块'],[]]);
  assert(checks.every((row,i)=>row.tick>stops[i].tick&&Number.isInteger(row.frame_id)));
  assert(checks[1].frame_id>checks[0].frame_id);
  assert(steps.some(row=>row.from===111&&row.stage===203&&row.reason===68&&
    row.target_kind===3&&row.tick>=checks[1].tick));
  assert(!steps.some(row=>row.reason===48));
  if(process.env.KEY3_MOUTH_REVERSE_JSONL)fs.writeFileSync(process.env.KEY3_MOUTH_REVERSE_JSONL,dump,'utf8');
  console.log('PASS: KEY3 export records the mixed load, both 15 cm legs and each post-stop frame');

  const interrupted=taggedRun(fixtures,'MOUTH_REVERSE_KEY4').trimEnd().split('\n').map(JSON.parse);
  const abort=interrupted.find(row=>row.type==='MOUTH_REVERSE'&&row.phase==='interrupted');
  assert(abort&&abort.segment===1&&Math.abs(abort.distance_cm-5)<.01);
  assert(interrupted.some(row=>row.type==='END'&&row.stage===111&&row.reason===22));
  console.log('PASS: KEY4 records the partial wrong-mouth leg');
}
{
  const dump=taggedRun(fixtures,'LEGAL_MIXED_CARGO');
  const steps=dump.trimEnd().split('\n').map(JSON.parse);
  expectGripWait(steps,2,204,206);
  const proof=steps.find(r=>r.type==='LOWER_DIAG'&&r.trip===2&&r.stage===204&&r.reason===134);
  assert(proof?.frames.some(f=>f.vote===1&&f.objects.filter(o=>o.in_roi).map(o=>o.kind).join(',')==='1,2'));
  const release=steps.find(r=>r.from===207&&r.stage===208&&r.trip===2);
  assert(release&&release.target_kind===2&&release.zone_kind===(release.team===1?8:6)&&release.released_count===2);
  assert(!steps.some(r=>r.trip===2&&r.stage===111));
  assert(steps.some(r=>r.stage===206&&r.trip===2&&r.reason_name==='载荷核验通过'));
  if(process.env.KEY3_LEGAL_CARGO_JSONL)fs.writeFileSync(process.env.KEY3_LEGAL_CARGO_JSONL,dump,'utf8');
  console.log('PASS: one green and one black vote as one legal load and deliver to the original material bay');
}
for(const label of ['CLEAR_SWING_EMPTY','CLEAR_SWING_REVERSE','CLEAR_SWING_TIMEOUT']){
  const dump=taggedRun(fixtures,label);
  const steps=dump.trimEnd().split('\n').map(JSON.parse);
  const legs=steps.filter(r=>r.type==='MOUTH_REVERSE'&&r.phase==='segment_start');
  const checks=steps.filter(r=>r.type==='MOUTH_REVERSE'&&r.phase==='recheck');
  const reversed=label==='CLEAR_SWING_REVERSE';
  assert.deepEqual(legs.map(r=>r.segment),reversed?[1,2,1]:[1,2]);
  assert.deepEqual(checks.map(r=>r.roi_kinds),reversed?[['绿块','橙块'],['绿块','橙块'],[]]:[['绿块','橙块'],['绿块','橙块']]);
  const start=steps.find(r=>r.first_delivery&&r.from===111&&r.stage===112);
  assert(start&&start.tick===checks[1].tick);
  assert.equal(steps.some(r=>r.first_delivery&&r.from===112&&r.stage===111&&r.reason===159),reversed);
  const swings=steps.filter(r=>r.type==='SWING');
  assert.deepEqual(swings.map(r=>r.reason),label==='CLEAR_SWING_TIMEOUT'?[116,117]:[116,117,124]);
  assert(Math.abs(Math.abs(swings[1].relative_deg)-135)<2);
  if(label==='CLEAR_SWING_TIMEOUT'){
    assert(steps.some(r=>r.stage===112&&r.first_delivery&&r.reason===127));
    assert(steps.at(-2).stage===112 && steps.at(-2).reason===22);
  }else if(reversed){
    assert.match(legs.at(-1).reason_name,/摆转后爪内载荷不合规/);
    assert(steps.some(r=>r.from===112&&r.stage===202&&r.reason===174));
  }else{
    assert(steps.some(r=>r.stage===112&&r.first_delivery&&r.reason===123));
    const clear=steps.find(r=>r.type==='LOWER_DIAG'&&r.stage===112&&r.reason===126);
    assert(clear?.latest.status==='empty'&&clear.tick>swings[2].tick);
    assert(steps.some(r=>r.from===112&&r.stage===202&&r.reason===174&&r.tick===clear.tick));
  }
  if(process.env.KEY3_CLEAR_SWING_EXPORT)fs.writeFileSync(process.env.KEY3_CLEAR_SWING_EXPORT+'-'+label+'.jsonl',dump,'utf8');
  console.log('PASS: KEY3 '+label+' exports the clearance swing and its resulting recovery');
}
{
  const rows=taggedRun(fixtures,'SWING_RECEIVE_BLACK').trimEnd().split('\n').map(JSON.parse);
  assert(rows.some(r=>r.first_delivery&&r.from===112&&r.stage===204&&r.reason===147&&r.target_kind===2));
  assert(rows.some(r=>r.first_delivery&&r.from===204&&r.stage===206&&r.reason===178&&r.target_kind===2));
  console.log('PASS: KEY3 post-swing black cargo exports direct grip verification and material-bay return');
}
{
  const steps=taggedRun(fixtures,'ROI_205').trimEnd().split('\n').map(JSON.parse);
  assert(steps.some(r=>r.from===205&&r.stage===204&&r.reason===47));
  expectGripWait(steps,2,204,206);
  console.log('PASS: 205 orange in ROI exports a new closing and a fresh recheck before return');
}
{
  const rows=taggedRun(fixtures,'PICKUP_RECHECK').trimEnd().split('\n').map(JSON.parse);
  assert(rows.some(r=>r.from===111&&r.stage===203&&r.reason===55));
  assert(rows.some(r=>r.from===203&&r.stage===205&&r.reason===55));
  assert(!rows.some(r=>r.stage===203&&r.reason>=59&&r.reason<=61));
  assert(rows.some(r=>r.from===205&&r.stage===201));
  console.log('PASS: pickup recheck exports a stationary wait followed by weighted selection');
}
{
  const rows=taggedRun(fixtures,'PICKUP_RETRY').trimEnd().split('\n').map(JSON.parse);
  const reverse=rows.find(row=>row.stage===111&&row.reason===54);
  const retry=rows.find(row=>row.from===111&&row.stage===203&&row.reason===55);
  assert.equal(reverse.stage_name,'后退 15 cm 恢复');
  assert.match(reverse.reason_name,/未入爪，后退 15 cm/);
  assert.match(retry.reason_name,/已后退 15 cm/);
  assert(rows.some(row=>row.type==='PLAN'&&row.stage===111&&row.next_kind===2&&row.next.y===142));
  assert(rows.some(row=>row.seq>retry.seq&&row.stage===203&&row.reason===2));
  console.log('PASS: pickup recovery exports the retreat and reacquisition steps');
}
{
  const dump=taggedRun(fixtures,'LOWER_DIAG_TEST');
  const steps=dump.trimEnd().split('\n').map(JSON.parse);
  const snapshots=steps.filter(r=>r.type==='LOWER_DIAG');
  assert.equal(snapshots.length,2);
  assert.deepEqual(snapshots.map(r=>r.frames.length),[1,3]);
  const stop=snapshots.at(-1);
  assert.equal(stop.stage,203);
  assert.equal(stop.reason,112);
  assert.equal(stop.target_name,'橙块');
  assert.equal(stop.match_count,0);
  assert.equal(stop.empty_count,0);
  assert.equal(stop.latest.status,'ok');
  for(const frame of stop.frames){
    assert.equal(frame.mouth_kind,1);
    assert.equal(frame.vote,0);
    assert.equal(frame.objects.length,12);
    assert.deepEqual(frame.objects[0],{kind:1,kind_name:'绿块',in_roi:true,in_safety_zone:false,
      x_cm:-3,y_cm:7,distance_valid:false});
    assert.equal(frame.objects[1].kind_name,'橙块');
    assert.equal(frame.objects[1].in_roi,false);
    assert.equal(frame.objects[1].x_cm,null);
  }
  assert.equal(steps.findLast(r=>r.type==='END').tick,stop.tick);
  if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-LOWER-DIAG.jsonl'),dump,'utf8');
  console.log('PASS: lower details export the three frames and identify the green ROI blocker during orange pursuit');
}
if(process.env.KEY3_LEGACY_WIRE){
  const old=taggedRun(fs.readFileSync(process.env.KEY3_LEGACY_WIRE,'utf8'),'FIRST').trimEnd().split('\n').map(JSON.parse);
  assert.equal(old[0].format,'key3-first-delivery-run');
  assert.equal(old[0].version,1);
  assert.equal(old.at(-2).reason,28);
  console.log('PASS: old KEY3 binary records still export as version-1 JSONL');
}
if(process.env.KEY3_V2_WIRE){
  const old=taggedRun(fs.readFileSync(process.env.KEY3_V2_WIRE,'utf8'),'SECOND').trimEnd().split('\n').map(JSON.parse);
  assert.equal(old[0].version,2);
  assert.equal(old.findLast(r=>r.type==='END').delivered,2);
  assert(old.some(r=>r.type==='DELIVERY'&&r.upper_votes===2));
  console.log('PASS: version-2 KEY3 still decodes the original delivery evidence');
}
if(process.env.KEY3_V3_WIRE){
  const old=taggedRun(fs.readFileSync(process.env.KEY3_V3_WIRE,'utf8'),'SECOND').trimEnd().split('\n').map(JSON.parse);
  assert.equal(old[0].version,3);
  assert.equal(old.findLast(r=>r.type==='END').released_count,2);
  assert.equal(old.at(-1).final_result,'两趟动作完成');
  console.log('PASS: version-3 KEY3 still decodes the original two trips');
}
for(const label of ['FIRST_DROP_WAIT','FIRST_DROP_SEEN','LATER_DROP_WAIT','DOCK_WITH_VISION','DOCK_WITHOUT_VISION']){
  const dump=taggedRun(fixtures,label);
  const rows=dump.trimEnd().split('\n').map(JSON.parse);
  if(label.includes('_DROP_')){
    const trip=label==='LATER_DROP_WAIT'?2:1;
    const chase=203;
    const seen=label==='FIRST_DROP_SEEN';
    const next=seen?chase:205;
    assert(rows.some(r=>r.trip===trip&&r.from===chase+3&&r.stage===111&&r.reason===41));
    const begin=rows.find(r=>r.trip===trip&&r.from===111&&r.stage===chase&&r.reason===44);
    assert(begin);
    const end=rows.find(r=>r.seq>begin.seq&&r.from===chase&&r.stage===next&&r.reason===(seen?2:55));
    assert(end);
    assert(seen?end.tick-begin.tick<500:end.tick-begin.tick===500);
    assert(!rows.some(r=>r.stage===chase&&[59,60,61].includes(r.reason)));
    if(!seen) assert(rows.some(r=>r.seq>end.seq&&r.from===205&&r.stage===201));
  }else{
    const approach=label==='DOCK_WITH_VISION'?82:81;
    assert(rows.some(r=>r.type==='NAV'&&r.stage===approach&&Math.hypot(r.target_forward,r.target_right)>0));
    assert(rows.some(r=>r.type==='STEP'&&r.from===approach&&r.to===86));
    assert(rows.some(r=>r.from===206&&r.stage===207&&r.reason===148));
    assert(!rows.some(r=>r.type==='STEP'&&[83,84,85].includes(r.to)));
  }
  if(process.env.KEY3_DROP_DOCK_EXPORT)fs.writeFileSync(process.env.KEY3_DROP_DOCK_EXPORT+'-'+label+'.jsonl',dump,'utf8');
  console.log('PASS: KEY3 '+label+' firmware state and motion decoded');
}
for(const label of ['REVERSE_REPLAY_BLUE','REVERSE_REPLAY_GREEN']){
  const dump=taggedRun(fixtures,label);
  const rows=dump.trimEnd().split('\n').map(JSON.parse);
  const begin=rows.find(r=>r.from===204&&r.stage===111&&r.reason===63);
  const reverse=rows.find(r=>r.stage===111&&r.reason===54);
  const end=rows.find(r=>r.from===111&&r.stage===203&&r.reason===55);
  assert(begin?.relative_ms===18561&&reverse?.tick===begin.tick&&end?.tick>reverse.tick);
  assert(rows.some(r=>r.type==='PLAN'&&r.stage===111&&r.next_kind===2&&
    r.tick>=begin.tick&&r.tick<end.tick&&r.tick-begin.tick<=250));
  assert(!rows.some(r=>r.stage===111&&r.reason===9));
  const yaw=begin.yaw*Math.PI/180;
  const distance=-(end.x-begin.x)*Math.sin(yaw)-(end.y-begin.y)*Math.cos(yaw);
  assert(distance>=15&&distance<15.1);
  assert.equal(rows.findLast(r=>r.type==='END')?.reason,22);
  if(process.env.KEY3_REVERSE_REPLAY_EXPORT){
    rows[0].replay={source_log:'KEY3-权重循环-2026-12-05T09-23-24-751Z-1.jsonl',source_relative_ms:18561,
      rear_kind:label.endsWith('BLUE')?'blue':'green',right_cm:-4.7880182,forward_cm:-13.8189697,
      reverse_cm:distance,control_test:'host_pose_injection'};
    fs.writeFileSync(process.env.KEY3_REVERSE_REPLAY_EXPORT+'-'+label+'.jsonl',
      rows.map(r=>JSON.stringify(r)).join('\n')+'\n','utf8');
  }
  console.log('PASS: KEY3 '+label+' starts the reverse at 18.561 s, exports the plan and completes 15 cm');
}
for(const label of ['RECOVER_FOUND','RECOVER_EMPTY','BLACK_RECOVER_FOUND','BLACK_RECOVER_EMPTY']){
  const dump=taggedRun(fixtures,label);
  const steps=dump.trimEnd().split('\n').map(JSON.parse);
  const found=label.endsWith('_FOUND'),stage=206;
  const cargo=label.startsWith('BLACK_')?2:found?1:3;
  assert(steps.some(r=>r.from===stage&&r.stage===111&&r.reason===41&&r.cargo===cargo));
  assert(steps.some(r=>r.stage===111&&r.reason===42&&r.cargo===cargo));
  assert(steps.some(r=>r.from===111&&r.stage===(found?206:203)&&r.reason===(found?43:44)&&
    r.cargo===(found?cargo:0)));
  if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-'+label+'.jsonl'),dump,'utf8');
  console.log('PASS: KEY3 '+label+' logs reverse, new-frame recheck, and outcome');
}
for(const label of ['BLACK','SECOND']){
  const dump=taggedRun(fixtures,label);
  const steps=dump.trimEnd().split('\n').map(JSON.parse);
  const switchBay=label==='SECOND';
  const last=steps.findLast(r=>r.type==='END');
  assert.equal(last.stage,210);
  assert.equal(last.trip,4);
  assert.equal(last.released_count,3);
  const secondRelease=steps.find(r=>r.stage===208&&r.trip===2&&r.released_count===2);
  assert.equal(secondRelease.target_kind,switchBay?3:2);
  assert.equal(secondRelease.zone_kind,(last.team===1?8:6)-(switchBay?1:0));
  assert(steps.some(r=>r.from===209&&r.stage===201&&r.trip===2));
  assert(steps.some(r=>r.from===209&&r.stage===201&&r.trip===3));
  assert(steps.some(r=>r.from===209&&r.stage===201&&r.trip===4));
  expectGripWait(steps,2,204,206);
  expectGripWait(steps,3,204,206);
  assert(steps.some(r=>r.from===207&&r.stage===208&&r.released_count===1&&r.cargo===0));
  assert(steps.some(r=>r.from===207&&r.stage===208&&r.released_count===2&&r.cargo===0));
  assert(steps.some(r=>r.from===208&&r.stage===209&&r.trip===1&&r.reason===150));
  assert(steps.some(r=>r.from===208&&r.stage===209&&r.trip===2&&r.reason===150));
  assert(!steps.some(r=>r.type==='DELIVERY'));
  assert(steps.some(r=>r.stage===210&&r.reason===122));
  assert.match(steps.at(-1).final_result,/本趟超时 · 已松爪 3 次/);
  const decisions=steps.filter(r=>r.type==='DECISION');
  const third=decisions.find(r=>r.stage===201&&r.trip===3);
  assert(third&&third.new_kind===3&&third.new_weight>0);
  assert(Math.abs(third.new_p*third.new_value*third.q/third.new_s-third.new_weight)<1e-6);
  if(switchBay){
    const d=decisions.find(r=>r.trip===2&&r.old_kind===1&&r.new_kind===3&&r.reason===30);
    assert(d&&d.new_weight/d.old_weight>=1.20&&d.old_zone!==d.new_zone);
  }
  if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-'+label+'.jsonl'),dump,'utf8');
  console.log('PASS: KEY3 '+label+' same-session JSONL with three releases, new trip decisions and scan stop');
}

async function browser(frames,targetStage,fast=false,emptyFirstWindows=0){
  const {chromium}=require('playwright');
  const app=await chromium.launch({channel:'msedge',headless:true});
  try{
    const page=await app.newPage({acceptDownloads:true});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.addInitScript(({frames,targetStage,fast,emptyFirstWindows})=>{
      let tick=1000,seq=0,state=0,controller,timer;
      let dropped=false;
      let emptyWindows=0;
      window.logRequestsForTest=[];
      window.logAcksForTest=[];
      window.singleReadRequestsForTest=[];
      window.emptyWindowsForTest=()=>emptyWindows;
      const little=(n,len)=>Array.from({length:len},(_,i)=>(n>>>(8*i))&255);
      const u16=n=>little(n,2),u32=n=>little(n,4);
      function emit(type,payload){
        const raw=[1,type,...u16(seq++),...u16(payload.length),...u32(tick),...payload];
        let crc=65535;
        for(const byte of raw){
          crc^=byte<<8;
          for(let i=0;i<8;i++)crc=((crc&32768)?(crc<<1)^0x1021:crc<<1)&65535;
        }
        const encoded=[0];let slot=0,length=1;
        for(const byte of raw.concat(u16(crc))){
          if(byte)encoded.push(byte);
          if(byte===0||++length===255){encoded[slot]=length;slot=encoded.push(0)-1;length=1;}
        }
        encoded[slot]=length;encoded.push(0);controller.enqueue(Uint8Array.from(encoded));
      }
      function live(){
        tick+=100;
        emit(1,[state,0,0,0,...u16(state===204?155:50),7,...u32(1650),...u32(680),...u32(18000),...u32(4),...u16(18000)]);
      }
      let resetFlags=0x06000000;
      function info(){
        emit(5,[...u32(1),...u32(2850),...u32(695),...u32(0),...Array(12).fill(0),...u16(fast?0x5ef:0x1ef),...u32(resetFlags)]);
      }
      window.resetForTest=()=>{
        tick=0;seq=0;state=0;resetFlags=0x10000000;
        live();info();
      };
      const fake={async open(options){
        window.serialOptionsForTest=options;
        this.readable=new ReadableStream({start(c){controller=c;}});
        this.writable=new WritableStream({write(bytes){
          const text=new TextDecoder().decode(bytes).trim();
          if(text==='GET'){
            info();
            emit(9,[0,0]);
          }else if(text.startsWith('KRUN?')&&state){
            emit(12,frames[0].body);
          }else if(text.startsWith('KREADW,')){
            const request=Number(text.split(',').at(-1));
            window.logRequestsForTest.push(request);
            if(request===0&&emptyWindows<emptyFirstWindows){
              emptyWindows++;
              const meta=frames[0].packet.data;
              emit(13,[...u32(meta.boot_id),...u32(meta.session_id),...u32(request),...u32(request),0]);
              return;
            }
            const batch=frames.filter(p=>p.type===13&&p.start>=request).slice(0,8);
            batch.forEach((p,i)=>{
              if(i===1&&!dropped){dropped=true;window.logMissingForTest=p.start;seq++;return;}
              const body=p.body.slice();
              if(i+1<batch.length)body[16]|=0x80;
              emit(13,body);
            });
          }else if(text.startsWith('KACK,')){
            window.logAcksForTest.push(Number(text.split(',').at(-1)));
          }else if(text.startsWith('KREAD,')){
            const request=Number(text.split(',').at(-1));
            window.singleReadRequestsForTest.push(request);
            const p=frames.find(p=>p.type===13&&p.start===request);
            if(p)emit(13,p.body);
          }else if(/^C1,\d+,K,3\*/.test(text)){
            state=targetStage;
            emit(8,[...u32(Number(text.split(',')[1])),0,100]);
            live();emit(12,frames[0].body);
          }
        }});
        live();timer=setInterval(live,100);
      },async close(){clearInterval(timer);}};
      const serial=Object.assign(new EventTarget(),{getPorts:async()=>[],requestPort:async()=>fake});
      Object.defineProperty(navigator,'serial',{value:serial});
    },{frames,targetStage,fast,emptyFirstWindows});

    await page.goto(pathToFileURL(html).href);
    await page.locator('#connect').click();
    await page.getByText(/主控复位标志：欠压 BOR.*外部引脚 NRST.*0x06000000/).waitFor();
    const download=page.waitForEvent('download');
    await page.locator('#remote-key3').click();
    const file=await download;
    const output=fs.readFileSync(await file.path(),'utf8');
    assert.match(file.suggestedFilename(),/^KEY3-权重循环-/);
    if(fast){
      const result=await page.evaluate(()=>({starts:window.logRequestsForTest,missing:window.logMissingForTest,
        singleReads:window.singleReadRequestsForTest,emptyWindows:window.emptyWindowsForTest()}));
      assert.equal(result.starts[0],0);
      if(emptyFirstWindows){
        assert.equal(result.starts.filter(start=>start===0).length,emptyFirstWindows);
        assert.equal(result.emptyWindows,emptyFirstWindows);
        assert(result.singleReads.includes(0),'a stalled window should fall back to a single-chunk read');
      }else assert(Number.isInteger(result.missing)&&result.starts.includes(result.missing));
      const serial=await page.evaluate(()=>window.serialOptionsForTest);
      assert.equal(serial.baudRate,256000);
      assert.equal(serial.bufferSize,16384);
      const expected=frames[0].packet.data.next_seq;
      await page.waitForFunction(n=>window.logAcksForTest.includes(n),expected);
      console.log('PASS: Edge requests UART5 windows, repairs a dropped middle packet, and ACKs after IndexedDB save');
    }
    if(targetStage===202)assert.match(output,/"upper_observation":\{"status":"fault"/);
    else if(targetStage===203)assert.match(output,/"type":"CHASE_DRIVE"/);
    else if(targetStage===111)assert.match(output,/近距离丢目标且未入爪，后退 15 cm/);
    else assert.match(output,/抬头超过俯仰门限，车位按前进 30 cm 记账，开始直退/);
    assert.match(await page.locator('#task-state').textContent(),new RegExp('任务号 '+targetStage));
    if(targetStage===208){
      assert.equal(await page.locator('#task-heading').textContent(),'KEY3 首趟送绿');
      assert.match(await page.locator('#task-reason').textContent(),/第 1 趟 · 已松爪 1 次.*KEY4/);
      await page.locator('#task-plan').waitFor({state:'visible'});
      const lastPlan=rows.findLast(row=>row.type==='PLAN'&&row.next_kind&&row.stage===208);
      assert(lastPlan);
      assert((await page.locator('#task-plan').textContent()).includes(`下一路径点 (${lastPlan.next.x}, ${lastPlan.next.y}) cm`));
      assert.equal(await page.locator('#key3-plan-marker').count(),1);
      assert.equal(await page.locator('#key3-lower-diag').isVisible(),true);
      assert.match(await page.locator('#key3-lower-diag-text').textContent(),/绿块/);
    }else if(targetStage===202){
      const status=page.locator('#key3-upper-status');
      await status.waitFor({state:'visible'});
      assert.match(await status.textContent(),/上摄 #\d+ · 故障 · 帧龄 161 ms · 可用 0.*视觉链路在线/);
    }else if(targetStage===203){
      await page.locator('#key3-chase-drive summary').click();
      assert.match(await page.locator('#key3-chase-drive-text').textContent(),/任务 203 · 驱动开启/);
      assert.match(await page.locator('#key3-chase-drive-text').textContent(),/前进 50.0 cm\/s · 转向 25.0 °\/s/);
      assert.match(await page.locator('#key3-chase-drive-text').textContent(),/M4 .*PWM/);
    }else if(targetStage===210){
      assert.match(await page.locator('#task-reason').textContent(),/第 4 趟 · 已松爪 3 次.*本趟超时/);
    }else if(targetStage===204){
      assert.match(await page.locator('#held-object').textContent(),/已发夹紧指令，等待闭合/);
      assert.match(await page.locator('#grip-angle').textContent(),/155°/);
    }else if(targetStage===112){
      assert.match(await page.locator('#task-state').textContent(),/张爪原地摆转/);
      assert.match(await page.locator('#task-reason').textContent(),/左 \d+ \/ 右 \d+，向右摆/);
      assert.doesNotMatch(await page.locator('#task-decision').textContent(),/C 张爪摆转/);
    }else{
      assert.match(await page.locator('#task-state').textContent(),/后退 15 cm 恢复/);
    }
    await page.evaluate(()=>window.resetForTest());
    await page.getByText(/主控复位标志：软件复位.*0x10000000/).waitFor();
    assert.deepEqual(errors,[]);
    console.log('PASS: Edge mock KEY3 '+targetStage+', live trip count, export and reset flags');
  }finally{await app.close();}
}
if(process.argv.includes('--browser')){
  (async()=>{
    await browser(rawFrames,208);
    await browser(rawFrames,208,true);
    await browser(rawFrames,208,true,3);
    await browser(fixtureFrames(fixtures,'SECOND'),210);
    await browser(fixtureFrames(fixtures,'PICKUP_RETRY'),111);
    await browser(fixtureFrames(fixtures,'SECOND'),204);
    await browser(fixtureFrames(fixtures,'SWING_RIGHT'),112);
    await browser(fixtureFrames(fixtures,'CHASE_DRIVE'),203);
    await browser(fixtureFrames(fixtures,'UPPER_WAIT'),202);

  })().catch(e=>{console.error(e);process.exitCode=1;});
}

