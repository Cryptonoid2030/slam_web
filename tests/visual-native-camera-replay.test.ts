import {existsSync,readFileSync,writeFileSync} from 'node:fs';
import {join} from 'node:path';
import {gunzipSync} from 'node:zlib';
import {expect,it} from 'vitest';
import {ModelicaSlamSession} from '../src/modelica-slam-session';
import type {SlamNativeManifest,SlamNativeProgram} from '../src/slam-native-program';
import type {SlamInitialFrame} from '../src/modelica-slam-frame';
const replay=process.env.SLAM_CAMERA_REPLAY;
it.skipIf(!replay||!existsSync(join(replay,'frames.json')))('tracks a real D435 RGB-D sequence without inertial inputs',async()=>{
  const directory=process.env.SLAM_VISUAL_ASSETS??'public/vendor/slam-visual';
  const manifest=JSON.parse(readFileSync(join(directory,'manifest.json'),'utf8')) as SlamNativeManifest;
  const frames=JSON.parse(readFileSync(join(replay!,'frames.json'),'utf8')) as {time:number;rgb:string;depth:string;units:number;fx:number;fy:number;cx:number;cy:number}[];
  const width=424,height=240;
  const camera=(index:number):SlamInitialFrame=>{
    const f=frames[index],bytes=readFileSync(join(replay!,f.depth)),depth=Uint16Array.from(new Uint16Array(bytes.buffer,bytes.byteOffset,bytes.length/2));
    return {imageEpoch:index,frameTime:f.time-frames[0].time,rgb:Uint8Array.from(readFileSync(join(replay!,f.rgb))),depth,
      imageLayout:{color:{width,height,strideBytes:width*3,bytes:width*height*3,format:'RGB8'},depth:{width,height,strideBytes:width*2,bytes:width*height*2,format:'Z16',unitsMeters:f.units,isBigEndian:false},rowOrder:'top-down',aligned:false,clockDomain:'simulation'},
      rgbCalibration:[f.fx,f.fy,f.cx,f.cy],depthCalibration:[f.fx,f.fy,f.cx,f.cy],depthUnits:f.units,
      opticalToBody:[0,0,1,-1,0,0,0,-1,0],cameraOriginBody:[0,0,0],disparityNoise:.1,noiseReferenceFx:f.fx,baseline:.05};
  };
  const session=await ModelicaSlamSession.create(manifest,async(name,encoding)=>{const b=readFileSync(join(directory,name));return encoding==='gzip'?gunzipSync(b):b;},camera(0));
  const kernel=(session as unknown as {step:SlamNativeProgram}).step;
  for(const name of ['accel','gyro','gravity'])if(kernel.hasInput(name))kernel.real(name).fill(Number.NaN);
  const rows:unknown[]=[];let accepted=0,held=0,recovered=0;let previous=session.initialEstimate;
  const repeats=Number(process.env.SLAM_CAMERA_REPEATS??1);
  const length=(frames.length-1)*repeats;
  for(let i=1;i<=length;i++){
    const phase=i%(2*(frames.length-1)),index=phase<=frames.length-1?phase:2*(frames.length-1)-phase;
    const c=camera(index),dt=repeats>1?.1:frames[index].time-frames[index-1].time;
    if(repeats>1){c.imageEpoch=i;c.frameTime=i*.1;}
    const result=session.advance({...c,cameraOnly:true,intervals:[],cameraIntervals:[{time:c.frameTime,dt}]});
    accepted+=Number(result.estimate.tracking?.accepted??false);
    if(repeats>1){
      expect(Number(kernel.stateRun('estimator.localization.predictionTime')?.view[0])).toBeCloseTo(c.frameTime,10);
      if(result.status.publicationReason===7){
        held++;
        expect(result.status.observationAccepted).toBe(0);
        expect(result.status.captureAccepted).toBe(0);
        for(const key of ['x','y','z','quaternion','points'] as const)
          expect(result.estimate[key]).toEqual(previous[key]);
        expect(result.estimate.poseGraph?.keyframes).toEqual(previous.poseGraph?.keyframes);
        const edges=(value:typeof previous)=>value.poseGraph?.edges.map(({from,to,kind,id})=>({from,to,kind,id}));
        expect(edges(result.estimate)).toEqual(edges(previous));
      }else if(held&&result.estimate.tracking?.accepted)recovered++;
    }
    previous=result.estimate;
    rows.push({frame:i,stepMs:result.stepMs.reduce((a,b)=>a+b,0),tracking:result.estimate.tracking?.accepted,matches:result.estimate.diagnostics?.matchCount,
      features:result.estimate.features?.length,keyframes:result.estimate.diagnostics?.keyframes,
      referenceEnabled:Array.from(kernel.stateRun('estimator.localization.estimator.referenceEnabled')?.view??[],Number).filter(v=>v===1).length,
      position:[result.estimate.x,result.estimate.y,result.estimate.z],status:result.status.publicationReason,accepted:result.status.accepted,
      refusal:result.estimate.diagnostics?.frameRejectionDiagnostic,
      proposedCovariance:result.status.publicationReason===7?Array.from(kernel.output('visualCovarianceDiagnostic')??[]):undefined,
      nativeClock:Number(kernel.stateRun('estimator.localization.predictionTime')?.view[0]),
      diagnostics:result.status.accepted?undefined:result.status});
    if(repeats>1&&result.status.accepted!==true){console.log('FIRST TRANSACTION REJECTION',JSON.stringify(rows.slice(-3)));expect(result.status.accepted).toBe(true);}
  }
  const report={sourceSha256:manifest.sourceSha256,frames:length+1,verifiedUpdates:accepted,heldTransactions:held,recoveredUpdates:recovered,rows};
  console.log('D435 replay',JSON.stringify(report));
  if(process.env.SLAM_CAMERA_REPORT)writeFileSync(process.env.SLAM_CAMERA_REPORT,JSON.stringify(report,null,2));
  expect(accepted).toBeGreaterThan(0);
  if(repeats>1){
    expect(rows.filter(row=>[105,152].includes(Number((row as {refusal?:number}).refusal)))).toHaveLength(0);
    if(held>0)expect(recovered).toBeGreaterThan(0);
  }
},240000);
