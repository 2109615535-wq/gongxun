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
assert.equal(rows[0].retreat_cm,35);
assert.equal(rows[0].retreat_speed_cm_s,50);
assert.equal(rows[1].stage,100);
const end=rows.at(-2);
assert.equal(end.stage,108);
assert.equal(end.reason,22);
assert.equal(end.outcome,4);
assert.equal(end.released_count,1);
assert(!rows.some(row=>row.type==='DELIVERY'));
function expectGripWait(steps,trip,gripStage,returnStage){
  const closed=steps.find(r=>r.first_delivery&&r.trip===trip&&r.stage===gripStage&&r.reason===47);
  const recheck=steps.find(r=>r.first_delivery&&r.trip===trip&&r.stage===gripStage&&r.reason===62);
  const returning=steps.find(r=>r.trip===trip&&r.from===gripStage&&r.stage===returnStage);
  assert(closed&&recheck&&returning&&closed.cargo===0&&recheck.cargo===0&&returning.cargo>0);
  assert.equal(recheck.relative_ms-closed.relative_ms,300);
  assert(returning.relative_ms>recheck.relative_ms);
}
expectGripWait(rows,1,104,106);
assert(rows.some(r=>r.type==='LOWER_DIAG'&&r.reason===10&&r.latest.blue_latched&&
  r.frames.some(f=>!f.in_window&&f.objects.some(o=>o.kind===4&&o.in_roi))));
const plans=rows.filter(row=>row.type==='PLAN');
assert(plans.some(row=>row.stage===103&&row.next_kind===1));
assert(plans.some(row=>row.stage===106&&row.next_kind===3&&
  row.next.x===(end.team===1?165:135)&&row.next.y===(end.team===1?68:232)));
assert(plans.some(row=>row.stage===107&&row.next_kind===4&&row.next.y===(end.team===1?32:268)));
assert(plans.some(row=>row.stage===108&&row.next_kind===2&&row.next.y===(end.team===1?73:227)));
const release=rows.find(r=>r.from===107&&r.stage===108);
assert(Math.abs(release.y-(end.team===1?38:262))<.01);
assert(plans.every((row,i)=>i===0||row.tick-plans[i-1].tick>=250));
assert(rows.some(row=>row.stage===107&&row.reason===27&&row.substage===86));
assert.match(rows.at(-1).final_result,/KEY4/);
assert(!rows.some(row=>row.stage===201));
assert.match(String.fromCharCode(...Buffer.from(V.command(9,'K',[3]))),/^C1,9,K,3\*/);
assert.equal(V.taskName({step:106}),'回物资区对正');
if(process.argv[3])fs.writeFileSync(process.argv[3],jsonl,'utf8');
console.log('PASS: KEY3 binary -> version-4 JSONL, release action and 35 cm plan, KEY4 interrupts reversing');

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
  assert(segments.every(row=>row.stage===111&&row.reason===64&&row.target_name==='橙块'));
  assert.equal(segments[0].roi_count,1);
  assert.deepEqual(segments[0].roi_kinds,['绿块']);
  const stops=segments.filter(row=>row.phase==='segment_stop');
  assert(stops.every(row=>Math.abs(row.distance_cm-15)<.01&&row.frame_id===null));
  const checks=segments.filter(row=>row.phase==='recheck');
  assert.deepEqual(checks.map(row=>row.mouth_result),['occupied','empty']);
  assert.deepEqual(checks.map(row=>row.roi_kinds),[['绿块'],[]]);
  assert(checks.every((row,i)=>row.tick>stops[i].tick&&Number.isInteger(row.frame_id)));
  assert(checks[1].frame_id>checks[0].frame_id);
  assert(steps.some(row=>row.from===111&&row.stage===203&&row.reason===68&&
    row.target_kind===3&&row.tick>=checks[1].tick));
  assert(!steps.some(row=>row.reason===48));
  if(process.env.KEY3_MOUTH_REVERSE_JSONL)fs.writeFileSync(process.env.KEY3_MOUTH_REVERSE_JSONL,dump,'utf8');
  console.log('PASS: KEY3 export records wrong green, both 15 cm legs and each post-stop frame');

  const interrupted=taggedRun(fixtures,'MOUTH_REVERSE_KEY4').trimEnd().split('\n').map(JSON.parse);
  const abort=interrupted.find(row=>row.type==='MOUTH_REVERSE'&&row.phase==='interrupted');
  assert(abort&&abort.segment===1&&Math.abs(abort.distance_cm-5)<.01);
  assert(interrupted.some(row=>row.type==='END'&&row.stage===111&&row.reason===22));
  console.log('PASS: KEY4 records the partial wrong-mouth leg');
}
{
  const steps=taggedRun(fixtures,'ROI_205').trimEnd().split('\n').map(JSON.parse);
  assert(steps.some(r=>r.from===205&&r.stage===204&&r.reason===47));
  expectGripWait(steps,2,204,206);
  console.log('PASS: 205 orange in ROI exports a new closing and a fresh recheck before return');
}
{
  const rows=taggedRun(fixtures,'PICKUP_SWEEP').trimEnd().split('\n').map(JSON.parse);
  const turns=rows.filter(r=>r.stage===203&&r.reason>=59&&r.reason<=61);
  assert.deepEqual(turns.map(r=>r.reason_name),[
    '退后找原目标，左转 45°','退后找原目标，右转 90°','退后找原目标，左转 45°回正']);
  assert(rows.some(r=>r.from===205&&r.stage===201));
  console.log('PASS: pickup sweep exports each turn and fallback to weighted selection');
}
{
  const rows=taggedRun(fixtures,'PICKUP_RETRY').trimEnd().split('\n').map(JSON.parse);
  const reverse=rows.find(row=>row.from===103&&row.stage===111&&row.reason===54);
  const retry=rows.find(row=>row.from===111&&row.stage===103&&row.reason===55);
  assert.equal(reverse.stage_name,'后退 15 cm 恢复');
  assert.match(reverse.reason_name,/未入爪，后退 15 cm/);
  assert.match(retry.reason_name,/已后退 15 cm/);
  assert(rows.some(row=>row.type==='PLAN'&&row.stage===111&&row.next_kind===2&&row.next.y===142));
  assert(rows.some(row=>row.seq>retry.seq&&row.stage===103&&row.reason===2));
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
  assert.equal(stop.reason,11);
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
for(const label of ['MOUTH_RESUME','MOUTH_RESELECT']){
  const dump=taggedRun(fixtures,label);
  const steps=dump.trimEnd().split('\n').map(JSON.parse);
  assert(steps.some(r=>r.type==='LOWER_DIAG'&&r.stage===203&&r.reason===48));
  assert(steps.some(r=>r.type==='PLAN'&&r.stage===203&&r.next_kind===2&&r.next.x===138&&r.next.y===150));
  const recheck=steps.find(r=>r.first_delivery&&r.stage===203&&r.reason===49);
  assert(recheck);
  if(label==='MOUTH_RESUME'){
    assert(steps.some(r=>r.first_delivery&&r.seq>recheck.seq&&r.stage===203&&r.reason===2&&r.target_kind===3));
  }else{
    assert(steps.some(r=>r.first_delivery&&r.seq>recheck.seq&&r.stage===201&&r.reason===50));
    assert(steps.some(r=>r.type==='DECISION'&&r.stage===201&&r.new_kind===1));
  }
  if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-'+label+'.jsonl'),dump,'utf8');
  console.log('PASS: KEY3 '+label+' records the lateral move and its outcome');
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
for(const label of ['RECOVER_FOUND','RECOVER_EMPTY']){
  const dump=taggedRun(fixtures,label);
  const steps=dump.trimEnd().split('\n').map(JSON.parse);
  const found=label==='RECOVER_FOUND',stage=found?106:206;
  assert(steps.some(r=>r.from===stage&&r.stage===111&&r.reason===41&&r.cargo));
  assert(steps.some(r=>r.stage===111&&r.reason===42&&r.cargo));
  assert(steps.some(r=>r.from===111&&r.stage===(found?106:203)&&r.reason===(found?43:44)&&
    r.cargo===(found?1:0)));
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
  assert(steps.some(r=>r.from===109&&r.stage===201&&r.trip===2));
  assert(steps.some(r=>r.from===209&&r.stage===201&&r.trip===3));
  assert(steps.some(r=>r.from===209&&r.stage===201&&r.trip===4));
  expectGripWait(steps,2,204,206);
  expectGripWait(steps,3,204,206);
  assert(steps.some(r=>r.from===107&&r.stage===108&&r.released_count===1&&r.cargo===0));
  assert(steps.some(r=>r.from===207&&r.stage===208&&r.released_count===2&&r.cargo===0));
  assert(steps.some(r=>r.from===108&&r.stage===109&&r.reason===38));
  assert(steps.some(r=>r.from===208&&r.stage===209&&r.reason===38));
  assert(!steps.some(r=>r.type==='DELIVERY'));
  assert.match(steps.at(-1).final_result,/搜索结束，未找到可达目标 · 已松爪 3 次/);
  const decisions=steps.filter(r=>r.type==='DECISION');
  const third=decisions.find(r=>r.stage===201&&r.trip===3);
  assert(third&&third.new_kind===3&&third.new_weight>0);
  assert(Math.abs(third.new_p*third.new_value*third.q/third.new_s-third.new_weight)<1e-6);
  if(switchBay){
    const d=decisions.find(r=>r.trip===2&&r.old_kind===1&&r.new_kind===3&&r.reason===30);
    assert(d&&d.new_weight/d.old_weight>=1.20&&d.old_zone!==d.new_zone);
    assert(Math.abs(d.new_p*d.new_value*d.q/d.new_s-d.new_weight)<1e-6);
  }
  if(process.argv[3])fs.writeFileSync(process.argv[3].replace(/\.jsonl$/,'-'+label+'.jsonl'),dump,'utf8');
  console.log('PASS: KEY3 '+label+' same-session JSONL with three releases, new trip decisions and scan stop');
}

async function browser(frames,targetStage){
  const {chromium}=require('playwright');
  const app=await chromium.launch({channel:'msedge',headless:true});
  try{
    const page=await app.newPage({acceptDownloads:true});
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.addInitScript(({frames,targetStage})=>{
      let tick=1000,seq=0,state=0,controller,timer;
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
        emit(1,[state,0,0,0,...u16(state===204?130:50),7,...u32(1650),...u32(680),...u32(18000),...u32(4),...u16(18000)]);
      }
      let resetFlags=0x06000000;
      function info(){
        emit(5,[...u32(1),...u32(2850),...u32(695),...u32(0),...Array(12).fill(0),...u16(0x1ef),...u32(resetFlags)]);
      }
      window.resetForTest=()=>{
        tick=0;seq=0;state=0;resetFlags=0x10000000;
        live();info();
      };
      const fake={async open(){
        this.readable=new ReadableStream({start(c){controller=c;}});
        this.writable=new WritableStream({write(bytes){
          const text=new TextDecoder().decode(bytes).trim();
          if(text==='GET'){
            info();
            emit(9,[0,0]);
          }else if(text.startsWith('KRUN?')&&state){
            emit(12,frames[0].body);
          }else if(text.startsWith('KREAD,')){
            const request=Number(text.split(',').at(-1));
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
      Object.defineProperty(navigator,'serial',{value:{requestPort:async()=>fake}});
    },{frames,targetStage});

    await page.goto(pathToFileURL(html).href);
    await page.locator('#connect').click();
    await page.getByText(/主控复位标志：欠压 BOR.*外部引脚 NRST.*0x06000000/).waitFor();
    const download=page.waitForEvent('download');
    await page.locator('#remote-key3').click();
    const file=await download;
    const output=fs.readFileSync(await file.path(),'utf8');
    assert.match(file.suggestedFilename(),/^KEY3-权重循环-/);
    if(targetStage===111)assert.match(output,/近距离丢目标且未入爪，后退 15 cm/);
    else assert.match(output,/已松爪，按 50 cm\/s 直退 35 cm/);
    assert.match(await page.locator('#task-state').textContent(),new RegExp('任务号 '+targetStage));
    if(targetStage===108){
      assert.match(await page.locator('#task-reason').textContent(),/第 1 趟 · 已松爪 1 次.*KEY4/);
      await page.locator('#task-plan').waitFor({state:'visible'});
      assert.match(await page.locator('#task-plan').textContent(),/下一路径点 \(165, 73\) cm/);
      assert.equal(await page.locator('#key3-plan-marker').count(),1);
      assert.equal(await page.locator('#key3-lower-diag').isVisible(),true);
      assert.match(await page.locator('#key3-lower-diag-text').textContent(),/蓝块夹爪区内/);
    }else if(targetStage===210){
      assert.match(await page.locator('#task-reason').textContent(),/第 4 趟 · 已松爪 3 次.*搜索结束/);
    }else if(targetStage===204){
      assert.match(await page.locator('#held-object').textContent(),/已发夹紧指令，等待闭合/);
      assert.match(await page.locator('#grip-angle').textContent(),/130°/);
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
    await browser(rawFrames,108);
    await browser(fixtureFrames(fixtures,'SECOND'),210);
    await browser(fixtureFrames(fixtures,'PICKUP_RETRY'),111);
    await browser(fixtureFrames(fixtures,'SECOND'),204);
  })().catch(e=>{console.error(e);process.exitCode=1;});
}

