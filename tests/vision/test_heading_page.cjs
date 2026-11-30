const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const {pathToFileURL} = require('node:url');
const {chromium} = require('playwright');

const html = path.resolve(process.argv[4] || path.join(__dirname,'../../tools/vision_xy.html'));
const source = fs.readFileSync(html,'utf8').match(/<script>([\s\S]*?)<\/script>/)[1];
const stub = {exports:{}};
vm.runInNewContext(source,{module:stub});
const V = stub.exports;
const wire = fs.readFileSync(process.argv[2],'utf8').match(/^WIRE HEADING_META ([\da-f]+)$/mi);
assert(wire,'Expected firmware wire fixture');
const bytes = Buffer.from(wire[1],'hex');
const packets = [];
for(let start=0,end=bytes.indexOf(0);end>=0;start=end+1,end=bytes.indexOf(0,start)){
  packets.push(V.decodeBinary(bytes.subarray(start,end)));
}
const template = packets.find(p=>p.type===14).data;
const fixture = packets.find(p=>p.type===15).data.records;
assert.deepEqual(JSON.parse(JSON.stringify(fixture[1].wheel_counts)),[-27,40,67,-44]);
assert.equal(fixture[1].imu_yaw_deg,2);
assert.equal(fixture[2].flags,8);
assert.equal(fixture[5].imu_yaw_deg,null);
assert.equal(fixture[6].flags,4);

async function main(){
  const browser = await chromium.launch({channel:'msedge',headless:true});
  try{
    const page = await browser.newPage({acceptDownloads:true});
    const errors = [];
    page.on('pageerror',error=>errors.push(error.message));
    await page.addInitScript(({template,fixture})=>{
      let timer, stream, connected=false, active=0, trial=0, tick=10000, seq=0, step=0, start=0, end=0;
      const reads=window.headingReads=[],commands=window.headingCommands=[];
      const little=(n,len)=>Array.from({length:len},(_,i)=>(n>>>(8*i))&255);
      const u16=n=>little(n,2),u32=n=>little(n,4);
      const f32=n=>{const b=new DataView(new ArrayBuffer(4));b.setFloat32(0,n,true);return [...new Uint8Array(b.buffer)];};
      function emit(type,payload){
        if(!connected)return;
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
        encoded[slot]=length;encoded.push(0);stream.enqueue(Uint8Array.from(encoded));
      }
      function emitMeta(){
        emit(14,[...u32(trial),...u32(start),...u32(end),...u32(active===2?3:0),
          ...u32(active===2?template.missing_samples:0),...u16(active===2?fixture.length:0),...u16(template.capacity),
          active,template.sample_period_ms,...u32(template.counts_per_rev),
          ...['wheel_diameter_cm','wheel_x_cm','wheel_y_cm','lateral_scale','forward_scale'].flatMap(key=>f32(template[key]))]);
      }
      function emitLive(){
        tick+=100;
        emit(1,[step,0,0,0,...u16(50),7,...u32(2780),...u32(920),...u32(100),...u32(4),...u16(100)]);
      }
      const fake={async open(){
        connected=true;this.readable=new ReadableStream({start(c){stream=c;}});
        this.writable=new WritableStream({write(data){
          const text=new TextDecoder().decode(data).trim();
          if(text==='GET'){
            emit(5,[...u32(17),...u32(2850),...u32(695),...u32(0),...Array(12).fill(0),...u16(0xef)]);
            emit(9,[0,0]);return;
          }
          if(text==='HRUN?'){emitMeta();return;}
          if(text.startsWith('HREAD,')){
            const [,session,index]=text.split(',').map(Number);reads.push(index);
            if(reads.length===1)return; // The page must retry the same index.
            const records=fixture.slice(index,index+3);
            emit(15,[...u32(session),...u16(index),records.length,...records.flatMap(r=>[
              ...u32((start+r.tick-fixture[0].tick)>>>0),...r.wheel_counts.flatMap(u16),
              ...u16(Math.round((r.imu_yaw_deg??0)*100)),...u16(r.flags)])]);
            return;
          }
          if(!text.startsWith('C1,'))return;
          const [,id,kind,arg]=text.split('*')[0].split(',');
          commands.push(kind+' '+arg);
          if(kind==='G')step=50;
          if(kind==='K'&&arg==='4')step=0;
          if(kind==='H'){
            if(arg==='1'){trial=Number(id);active=1;start=tick;end=0;}
            else {active=2;end=tick+1000;}
            emitMeta();
          }
          emit(8,[...u32(Number(id)),0,step]);
        }});
        emitLive();timer=setInterval(emitLive,100);
      },async close(){clearInterval(timer);connected=false;}};
      Object.defineProperty(navigator,'serial',{value:{requestPort:async()=>fake}});
    },{template,fixture:JSON.parse(JSON.stringify(fixture))});

    await page.goto(pathToFileURL(html).href);
    await page.locator('#connect').click();
    await page.locator('#heading-start').click();
    await page.locator('#heading-state').filter({hasText:'记录中'}).waitFor();
    await page.evaluate(()=>document.getElementById('field-hit').dispatchEvent(new MouseEvent('click',{
      bubbles:true,clientX:document.getElementById('field-hit').getBoundingClientRect().left+100,
      clientY:document.getElementById('field-hit').getBoundingClientRect().top+100})));
    await page.locator('#task-state').filter({hasText:'任务号 50'}).waitFor();
    await page.locator('#remote-key4').click();
    const pending=page.waitForEvent('download');
    await page.locator('#heading-stop').click();
    const download=await pending;
    const file=JSON.parse(fs.readFileSync(await download.path(),'utf8'));
    assert.equal(file.format,'heading-trial-v1');
    assert.deepEqual(file.relative_origin,{x_cm:0,y_cm:0,yaw_deg:0});
    assert.equal(file.records.length,7);
    assert.equal(file.dropped_records,3);
    assert.equal(file.encoder_delta_lost,1);
    assert.deepEqual(file.records[1].wheel_counts,[-27,40,67,-44]);
    assert.deepEqual(await page.evaluate(()=>headingReads),[0,0,3,6]);
    assert.match((await page.evaluate(()=>headingCommands)).join(','),/^H 1,G \d+,K 4,H 0$/);
    assert.deepEqual(errors,[]);
    if(process.argv[3])fs.writeFileSync(process.argv[3],JSON.stringify(file));
    console.log('PASS: real encoder/IMU binary fixture, Edge start, click-to-drive, KEY4 and sealed export with dropped-chunk retry and gap/overflow diagnostics');
  }finally{await browser.close();}
}
main().catch(error=>{console.error(error);process.exitCode=1;});

