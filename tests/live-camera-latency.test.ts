import {afterEach,beforeEach,expect,it,vi} from 'vitest';
import {LiveClient} from '../src/live-client';
import {DEFAULT_LIVE_CONFIG,PHONE_MAGIC} from '../src/live-source';
const width=424,height=240;
const pending:((value:unknown)=>void)[]=[];
function packet(t:number){
  const header={type:'camera',t,color:{width,height,fx:300,fy:300,cx:212,cy:120},depth:{width,height},jpegBytes:1,depthBytes:width*height*4,confidenceBytes:0};
  const json=new TextEncoder().encode(JSON.stringify(header)),out=new Uint8Array(8+json.length+1+header.depthBytes),view=new DataView(out.buffer);
  view.setUint32(0,PHONE_MAGIC,true);view.setUint32(4,json.length,true);out.set(json,8);
  const depth=new Float32Array(width*height).fill(2);out.set(new Uint8Array(depth.buffer),8+json.length+1);return out.buffer;
}
function receive(client:LiveClient,t:number){(client as unknown as {onMessage:(b:ArrayBuffer)=>void}).onMessage(packet(t));}
async function finish(){expect(pending.length).toBe(1);pending.shift()!({width,height,close:vi.fn()});for(let i=0;i<8;i++)await Promise.resolve();}
beforeEach(()=>{
  pending.length=0;
  vi.stubGlobal('WebSocket',class {static OPEN=1;});
  vi.stubGlobal('createImageBitmap',vi.fn(()=>new Promise(resolve=>pending.push(resolve))));
  vi.stubGlobal('OffscreenCanvas',class {
    constructor(readonly width:number,readonly height:number){}
    getContext(){return {drawImage:vi.fn(),getImageData:()=>({data:new Uint8ClampedArray(width*height*4).fill(128)})};}
  });
});
afterEach(()=>vi.unstubAllGlobals());
it('keeps previewing fresh images while SLAM is stalled, without a growing decode or estimator queue',async()=>{
  const client=new LiveClient('ws://localhost/runner',{...DEFAULT_LIVE_CONFIG,resolution:'424x240',mode:'raw',frameIntervalSeconds:.1},'d435-camera');
  const previews=vi.fn();client.onPreview=previews;const initialized=client.arm();
  receive(client,100);receive(client,100.1);receive(client,100.2);
  expect(createImageBitmap).toHaveBeenCalledTimes(1);
  await finish();await initialized;await finish();
  expect(previews).toHaveBeenCalledTimes(2);expect(client.feed.length).toBe(1);
  for(let i=3;i<=20;i++){receive(client,100+i*.1);await finish();}
  expect(previews).toHaveBeenCalledTimes(20);expect(client.feed.length).toBe(1);expect(client.feed.dropped).toBeGreaterThan(10);
  const record=await client.feed.next();expect(record!.frame.time).toBeCloseTo(2);expect(record!.frame.dt).toBeCloseTo(2);
  expect(record!.frame.imu).toBeUndefined();expect(client.imu.size).toBe(0);
  client.close();
});
it('ignores a decode from an older capture after rearming',async()=>{
  const client=new LiveClient('ws://localhost/runner',{...DEFAULT_LIVE_CONFIG,resolution:'424x240',mode:'raw'},'d435-camera');
  const preview=vi.fn();client.onPreview=preview;void client.arm();receive(client,100);
  const initialized=client.arm();receive(client,200);await finish();expect(preview).not.toHaveBeenCalled();
  await finish();await initialized;expect(preview).toHaveBeenCalledOnce();expect(client.feed.initial!.time).toBe(0);
  client.close();
});
