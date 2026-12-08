import {expect,it} from 'vitest';
import {DEFAULT_LIVE_CONFIG,FrameSelector,frameSpacing,LiveFeed,recordFor,ImuBuffer,LiveFrameBuilder,type PhoneCamera} from '../src/live-source';
import {slamInitialFrameFromSensor,slamIntervalFrameFromSensor} from '../src/modelica-slam-frame';
import {phoneConfig} from '../src/live-client';
import {packFrame,unpackFrame,validateSensorFrame} from '../src/packet';
import type {InitialSensorFrame} from '../src/types';

it('accepts camera time without IMU history and sends no inertial samples to native SLAM',()=>{
  const rgb=new Uint8Array(424*240*3);
  const camera=(t:number):PhoneCamera=>({
    header:{type:'camera',t,color:{width:424,height:240,fx:300,fy:300,cx:212,cy:120},
      depth:{width:424,height:240},jpegBytes:0,depthBytes:424*240*4,confidenceBytes:0},
    jpeg:new Uint8Array(),depth:new Float32Array(424*240).fill(2),confidence:new Uint8Array(),
  });
  const history=new ImuBuffer();
  const builder=new LiveFrameBuilder(history,{...DEFAULT_LIVE_CONFIG,resolution:'424x240'},true);
  const initial=builder.build(camera(10),rgb) as InitialSensorFrame;
  expect(initial.imu).toBeUndefined();
  expect(slamInitialFrameFromSensor(initial).imu).toBeUndefined();
  const captured=builder.build(camera(10.3),rgb);
  expect(captured.imu).toBeUndefined();
  expect(captured.imuIntervals).toEqual([]);
  expect(unpackFrame(packFrame(captured)).imu).toBeUndefined();
  expect(()=>validateSensorFrame({...captured,imu:{accel:[0,0,0],gyro:[0,0,0]}})).toThrow('must not carry IMU');
  const next=slamIntervalFrameFromSensor(captured);
  expect(history.size).toBe(0);
  expect(next.cameraOnly).toBe(true);
  expect(next.intervals).toEqual([]);
  expect(next.cameraIntervals!.every(interval=>!('imu' in interval))).toBe(true);
  expect(next.cameraIntervals!.reduce((sum,interval)=>sum+interval.dt,0)).toBeCloseTo(.3);
  expect(next.cameraIntervals!.at(-1)!.time).toBeCloseTo(.3);
  const afterGap=slamIntervalFrameFromSensor(builder.build(camera(12.3),rgb));
  expect(afterGap.intervals).toEqual([]);expect(afterGap.cameraIntervals).toHaveLength(4);
  expect(afterGap.cameraIntervals!.every(tick=>tick.dt<=.5&&!('imu' in tick))).toBe(true);
  expect(afterGap.cameraIntervals!.reduce((sum,tick)=>sum+tick.dt,0)).toBeCloseTo(2);
  expect(afterGap.cameraIntervals!.at(-1)!.time).toBeCloseTo(2.3);
});

it('admits 5 fps immediately at 15 fps camera input without waiting for a later image',()=>{
  const spacing=frameSpacing(.2,true),selector=new FrameSelector<{t:number}>(spacing.minGap,spacing.maxGap,true);
  const kept:number[]=[];
  for(let i=0;i<=30;i++){const next=selector.offer({t:i/15});if(next)kept.push(next.t);}
  expect(kept).toHaveLength(11);
  expect(kept[1]).toBeCloseTo(.2);
  expect(selector.offer({t:1})).toBeUndefined();
  expect(()=>selector.offer({t:3.5})).toThrow('Camera gap');
});
it('supports a 10 fps camera target while retaining the measured-IMU interval limit',()=>{
  const config={...DEFAULT_LIVE_CONFIG,frameIntervalSeconds:.1};
  expect(phoneConfig(config,350,'d435-camera').frameIntervalSeconds).toBe(.1);
  expect(phoneConfig(config,350,'d435').frameIntervalSeconds).toBe(.2);
  const spacing=frameSpacing(.1,true),selector=new FrameSelector<{t:number}>(spacing.minGap,spacing.maxGap,true);
  const kept:number[]=[];
  for(let i=0;i<=30;i++){const next=selector.offer({t:i/30});if(next)kept.push(next.t);}
  expect(kept).toHaveLength(11);
});

it('bounds camera backlog to one image while preserving elapsed acquisition time without IMU',async()=>{
  const feed=new LiveFeed(true);
  const record=(time:number)=>recordFor({sequence:Math.round(time*10),time,dt:.1,capture:{cameraOnly:true},imuIntervals:[],rgb:new Uint8Array(12),depth:new Uint16Array(4),calibration:{width:4,height:1,fx:3,fy:3,cx:2,cy:.5,near:.2,far:5,forward:0,up:0,baseline:.05,rgbFx:3,rgbFy:3},imageLayout:{color:{width:4,height:1,strideBytes:12,bytes:12,format:'RGB8'},depth:{width:4,height:1,strideBytes:8,bytes:8,format:'Z16',unitsMeters:.001,isBigEndian:false},rowOrder:'top-down',aligned:false,clockDomain:'simulation'}});
  for(const time of [.1,.2,.3])feed.push(record(time));
  expect(feed.length).toBe(1);expect(feed.dropped).toBe(2);expect(feed.queuedBytes).toBe(20);
  const first=(await feed.next())!.frame;expect(first.time).toBe(.3);expect(first.dt).toBeCloseTo(.3);expect(first.imu).toBeUndefined();
  feed.push(record(.4));feed.push(record(2));
  const next=(await feed.next())!.frame;expect(next.time).toBe(2);expect(next.dt).toBeCloseTo(1.7);
  expect(next.imuIntervals).toEqual([]);expect(feed.length).toBe(0);expect(feed.queuedBytes).toBe(0);
  expect(()=>feed.push(recordFor({...next,imu:{accel:[0,0,0],gyro:[0,0,0]},capture:{}}))).toThrow('camera-only');
});
