import {readFileSync,existsSync} from 'node:fs';
import {gunzipSync} from 'node:zlib';
import {join} from 'node:path';
import {expect,it} from 'vitest';
import type {SlamNativeProgram} from '../src/slam-native-program';
import {ModelicaSlamSession} from '../src/modelica-slam-session';
import type {SlamInitialFrame,SlamIntervalFrame} from '../src/modelica-slam-frame';
import type {SlamNativeManifest} from '../src/slam-native-program';

const directory=process.env.SLAM_VISUAL_ASSETS??'public/vendor/slam-visual';
it.skipIf(!existsSync(join(directory,'manifest.json')))('native visual registration estimates known translation and holds pose through a blank frame',async()=>{
  const manifest=JSON.parse(readFileSync(join(directory,'manifest.json'),'utf8')) as SlamNativeManifest;
  const width=424,height=240,fx=300,z=2;
  const imageLayout={color:{width,height,strideBytes:width*3,bytes:width*height*3,format:'RGB8' as const},
    depth:{width,height,strideBytes:width*2,bytes:width*height*2,format:'Z16' as const,unitsMeters:.001,isBigEndian:false as const},
    rowOrder:'top-down' as const,aligned:false as const,clockDomain:'simulation' as const};
  const rgb=(shift:number)=>{
    const out=new Uint8Array(width*height*3);
    for(let y=0;y<height;y++)for(let x=0;x<width;x++){
      const a=Math.floor((x+shift)/7),b=Math.floor(y/7);
      let hash=Math.imul(a+1000,374761393)^Math.imul(b+1000,668265263);
      hash=Math.imul(hash^(hash>>>13),1274126177);
      const v=30+((hash>>>0)%190);
      out.fill(v,(y*width+x)*3,(y*width+x)*3+3);
    }
    return out;
  };
  const common={imageLayout,rgbCalibration:[fx,fx,width/2,height/2],depthCalibration:[fx,fx,width/2,height/2],
    depthUnits:.001,opticalToBody:[0,0,1,-1,0,0,0,-1,0],cameraOriginBody:[0,0,0],
    disparityNoise:.08,noiseReferenceFx:fx,baseline:.05};
  const initial:SlamInitialFrame={...common,imageEpoch:0,frameTime:0,rgb:rgb(0),depth:new Uint16Array(width*height).fill(2000)};
  const session=await ModelicaSlamSession.create(manifest,async(name,encoding)=>{
    const bytes=readFileSync(join(directory,name));
    return encoding==='gzip'?gunzipSync(bytes):bytes;
  },initial);
  const kernel=(session as unknown as {step:SlamNativeProgram}).step;
  for(const name of ['accel','gyro','gravity']){
    if(kernel.hasInput(name))kernel.real(name).fill(Number.NaN);
  }
  const frame=(time:number,shift:number):SlamIntervalFrame=>({...initial,imageEpoch:Math.round(time*10),
    frameTime:time,rgb:rgb(shift),cameraOnly:true,intervals:[],cameraIntervals:[{time,dt:.1}]});
  const result=session.advance(frame(.1,7));
  expect(result.estimate.tracking?.accepted).toBe(true);
  expect(result.estimate.y).toBeCloseTo(-7*z/fx,2);
  expect(result.estimate.x).toBeCloseTo(0,2);
  expect(result.estimate.z).toBeCloseTo(0,2);
  const second=session.advance(frame(.2,14));
  expect(second.estimate.tracking?.accepted).toBe(true);
  expect(second.estimate.y).toBeCloseTo(-14*z/fx,2);
  const blank=frame(.3,14);
  blank.rgb.fill(0);blank.depth=new Uint16Array(width*height);
  const lost=session.advance(blank);
  expect(lost.status.observationAccepted).toBe(0);
  for(const key of ['x','y','z'] as const)expect(lost.estimate[key]).toBeCloseTo(second.estimate[key],8);
  const recovered=session.advance(frame(.4,7));
  expect(recovered.estimate.tracking?.accepted).toBe(true);
  expect(recovered.estimate.y).toBeCloseTo(-7*z/fx,2);
  expect(recovered.estimate.diagnostics?.inputMode).toBe('camera-only');
  expect(recovered.estimate.diagnostics?.accelBiasNorm).toBeUndefined();
  expect(recovered.estimate.diagnostics?.gyroBiasNorm).toBeUndefined();
  let loops=0,last=recovered;
  for(let i=1;i<=80;i++){
    const phase=i%24,shift=7+(phase<=12?phase:24-phase)*7;
    const next=frame(.4+i*.3,shift);
    next.cameraIntervals=[{time:next.frameTime,dt:.3}];
    last=session.advance(next);
    loops=Math.max(loops,Number(last.estimate.diagnostics?.loops??0));
    expect(last.estimate.tracking?.accepted).toBe(true);
    expect(last.estimate.y).toBeCloseTo(-shift*z/fx,2);
  }
  expect(loops).toBeGreaterThan(0);
  // Small yaw, rendered by intersecting calibrated rays with the same textured plane.
  await session.reset(initial);
  const angle=.025,c=Math.cos(angle),s=Math.sin(angle),rotated=frame(.1,0);
  const original=rgb(0);rotated.depth=new Uint16Array(width*height);
  for(let y=0;y<height;y++)for(let x=0;x<width;x++){
    const dx=(x-width/2)/fx,dy=(y-height/2)/fx;
    const distance=z/(c-s*dx),worldX=(c*dx+s)*distance,worldY=dy*distance;
    const u=Math.round(width/2+fx*worldX/z),v=Math.round(height/2+fx*worldY/z);
    if(u<0||u>=width||v<0||v>=height){rotated.rgb.fill(0,(y*width+x)*3,(y*width+x)*3+3);continue;}
    rotated.rgb.set(original.subarray((v*width+u)*3,(v*width+u)*3+3),(y*width+x)*3);
    rotated.depth[y*width+x]=Math.round(distance*1000);
  }
  const turned=session.advance(rotated);
  expect(turned.estimate.tracking?.accepted).toBe(true);
  expect(turned.estimate.quaternion[0]).toBeCloseTo(Math.cos(angle/2),2);
  expect(turned.estimate.quaternion[3]).toBeCloseTo(-Math.sin(angle/2),2);
  for(const key of ['x','y','z'] as const)expect(Math.abs(turned.estimate[key])).toBeLessThan(.025);
  // A live camera may supersede queued images. Elapsed time is transported
  // without synthetic motion or inertial measurements; only the final tick sees the image.
  for(const name of ['accel','gyro','gravity'])if(kernel.hasInput(name))kernel.real(name).fill(Number.NaN);
  const fresh={...rotated,imageEpoch:100,frameTime:2.1,cameraIntervals:[{time:.6,dt:.5},{time:1.1,dt:.5},{time:1.6,dt:.5},{time:2.1,dt:.5}]};
  const afterGap=session.advance(fresh);
  expect(afterGap.stepMs).toHaveLength(4);
  expect(afterGap.status.accepted).toBe(true);
  for(const key of ['x','y','z'] as const)expect(afterGap.estimate[key]).toBeCloseTo(turned.estimate[key],7);
},120000);
