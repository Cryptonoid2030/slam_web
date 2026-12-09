import {it,expect} from 'vitest';
import {readFileSync} from 'node:fs';
import init,* as rumoca from '@cognipilot/rumoca';
import {LandmarkFrontend,LandmarkSlamSession,LANDMARK_SLAM_INITIAL_INPUTS,LANDMARK_SLAM_SOURCES,isLandmarkSlamModel,landmarkModelSource,landmarkSettings} from '../src/landmark-slam';
import type {Calibration,Pose} from '../src/types';

const calibration={width:424,height:240,fx:210}as Calibration;
const yawQuaternion=(yaw:number)=>[Math.cos(yaw/2),0,0,Math.sin(yaw/2)];
// The spawn pose is offset and rotated, so the map frame must differ from world.
const origin:Pose={x:10,y:5,z:1.5,quaternion:yawQuaternion(.3)};

async function run(model:'EKF_SLAM'|'FastSLAM'){
  await init({module_or_path:readFileSync('public/vendor/rumoca/rumoca_bind_wasm_bg.wasm')});
  const source=LANDMARK_SLAM_SOURCES[`models/LandmarkSLAM/${model}.mo`],settings=landmarkSettings(source);
  const solver=rumoca.WasmSimulationSession.withInteractiveOptions(source,model,.005,'rk-like',1e-10,1e-8,LANDMARK_SLAM_INITIAL_INPUTS);
  const session=new LandmarkSlamSession(solver,settings,model),frontend=new LandmarkFrontend(settings,7);
  const v=.8,w=.15,dt=1/30;
  let last;
  try{
    for(let i=1;i<=300;i++){
      const t=i*dt,heading=w*t;
      // Map-frame unicycle truth, expressed in world coordinates.
      const mx=v/w*Math.sin(heading),my=v/w*(1-Math.cos(heading)),c=Math.cos(.3),s=Math.sin(.3);
      const yaw=.3+heading;
      const truth={x:origin.x+c*mx-s*my,y:origin.y+s*mx+c*my,z:origin.z+.2,quaternion:yawQuaternion(yaw),
        velocity:[v*Math.cos(yaw),v*Math.sin(yaw),0]};
      const imuIntervals=[{time:t,dt,imu:{accel:[0,0,9.81],gyro:[0,0,w]}}];
      const landmarkObservations=frontend.observe(truth,origin,{imuIntervals},calibration);
      last={estimate:session.step({time:t,dt,landmarkObservations}),truth:{x:mx,y:my,heading},landmarks:landmarkObservations};
    }
    return {...last!,session};
  }finally{session.free();}
}

it.each(['EKF_SLAM','FastSLAM'] as const)('%s tracks a curved flight and maps simulated D435 landmarks',async model=>{
  const {estimate,truth,landmarks}=await run(model);
  expect(Math.hypot(estimate.x-truth.x,estimate.y-truth.y)).toBeLessThan(.3);
  const theta=2*Math.atan2(estimate.quaternion[3],estimate.quaternion[0]);
  expect(Math.abs(Math.atan2(Math.sin(theta-truth.heading),Math.cos(theta-truth.heading)))).toBeLessThan(.05);
  expect(estimate.z).toBeCloseTo(.2,9);
  expect(estimate.points.length).toBeGreaterThan(3);
  expect(estimate.diagnostics!.meanLandmarkError as number).toBeLessThan(.3);
  expect(landmarks.truth.length).toBe(estimate.points.length);
},120_000);

it('selects and configures landmark models by name',()=>{
  expect(isLandmarkSlamModel('EKF_SLAM')).toBe(true);
  expect(isLandmarkSlamModel('FastSLAM')).toBe(true);
  expect(isLandmarkSlamModel('SLAM.Examples.InertialOnly')).toBe(false);
  const source=LANDMARK_SLAM_SOURCES['models/LandmarkSLAM/EKF_SLAM.mo'];
  expect(landmarkSettings(source)).toEqual({samplePeriod:.05,capacity:20});
  expect(landmarkSettings(source,{N_LM:8,dt:.1})).toEqual({samplePeriod:.1,capacity:8});
  expect(landmarkModelSource('model Other end Other;',LANDMARK_SLAM_SOURCES,'FastSLAM')).toBe(LANDMARK_SLAM_SOURCES['models/LandmarkSLAM/FastSLAM.mo']);
});

it('assigns at most N_LM landmark IDs and repeats after reset',()=>{
  const frontend=new LandmarkFrontend({samplePeriod:.05,capacity:3},1);
  const truth={x:0,y:0,z:1.5,quaternion:[1,0,0,0],velocity:[1,0,0]};
  const first=frontend.observe(truth,{x:0,y:0,z:1.5,quaternion:[1,0,0,0]},{imu:{accel:[0,0,9.81],gyro:[0,0,0]}},calibration);
  expect(first.truth.length).toBeLessThanOrEqual(3);
  expect(first.observations.every(o=>o.id>=1&&o.id<=3)).toBe(true);
  frontend.reset();
  expect(frontend.observe(truth,{x:0,y:0,z:1.5,quaternion:[1,0,0,0]},{imu:{accel:[0,0,9.81],gyro:[0,0,0]}},calibration)).toEqual(first);
});
