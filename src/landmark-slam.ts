import ekfSource from '../models/LandmarkSLAM/EKF_SLAM.mo?raw';
import fastSource from '../models/LandmarkSLAM/FastSLAM.mo?raw';
import type {Calibration,Estimate,Pose,SensorFrame,Truth} from './types';

/** Planar known-ID landmark SLAM estimators selectable as run models. */
export const LANDMARK_SLAM_SOURCES:Readonly<Record<string,string>>=Object.freeze({
  'models/LandmarkSLAM/EKF_SLAM.mo':ekfSource,
  'models/LandmarkSLAM/FastSLAM.mo':fastSource,
});
export const LANDMARK_SLAM_LABELS:Readonly<Record<string,string>>=Object.freeze({
  EKF_SLAM:'Landmark SLAM · EKF',
  FastSLAM:'Landmark SLAM · FastSLAM 1.0',
});
export const LANDMARK_SLAM_INPUTS=['v_cmd','w_cmd','obs_id','obs_range','obs_bearing'] as const;
export const LANDMARK_SLAM_INITIAL_INPUTS=JSON.stringify(LANDMARK_SLAM_INPUTS.map(name=>[name,0]));
export function isLandmarkSlamModel(name:string|undefined):boolean {
  return !!name&&Object.hasOwn(LANDMARK_SLAM_LABELS,name.split('.').at(-1)!);
}

export interface LandmarkObservation {id:number;range:number;bearing:number}
/** Host-side measurements for one camera frame, in the map frame at the initial body pose. */
export interface LandmarkFrame {
  v:number;w:number;altitude:number;
  observations:LandmarkObservation[];
  /** Map-frame truth positions of every assigned landmark slot, for display only. */
  truth:{id:number;x:number;y:number}[];
}
export interface LandmarkSettings {samplePeriod:number;capacity:number}

/** The source text that declares the selected model, for its parameter defaults. */
export function landmarkModelSource(main:string,companions:Readonly<Record<string,string>>={},model:string):string {
  const name=model.split('.').at(-1)!,pattern=new RegExp(`\\bmodel\\s+${name}\\b`);
  return [main,...Object.values(companions)].find(source=>pattern.test(source))??'';
}

/** Read a numeric parameter default from source, then apply a saved override. */
export function landmarkSettings(source:string,parameters:Record<string,unknown>={}):LandmarkSettings {
  const read=(name:string,fallback:number)=>{
    const saved=parameters[name];
    if(typeof saved==='number'&&Number.isFinite(saved))return saved;
    const match=source.match(new RegExp(`parameter\\s+(?:Real|Integer)\\s+${name}\\s*=\\s*([-+0-9.eE]+)`));
    const value=match?Number(match[1]):NaN;return Number.isFinite(value)?value:fallback;
  };
  const samplePeriod=read('dt',.05),capacity=Math.round(read('N_LM',20));
  if(!(samplePeriod>0&&samplePeriod<=1))throw new Error('Landmark SLAM dt must be in (0, 1] seconds');
  if(!(capacity>=1&&capacity<=500))throw new Error('Landmark SLAM N_LM must be between 1 and 500');
  return {samplePeriod,capacity};
}

function mulberry(seed:number){
  let a=seed>>>0;
  return ()=>{a=(a+0x6d2b79f5)>>>0;let t=a;t=Math.imul(t^(t>>>15),t|1);t^=t+Math.imul(t^(t>>>7),t|61);return ((t^(t>>>14))>>>0)/4294967296;};
}
const yawOf=([w,x,y,z]:number[])=>Math.atan2(2*(w*z+x*y),w*w+x*x-y*y-z*z);
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a));

/**
 * Simulated D435 landmark front-end. Point landmarks lie on a jittered grid in
 * the map frame. A landmark is observed when it is inside the camera's
 * horizontal field of view and depth range; it receives a known ID on first
 * sight, up to the estimator's capacity. Range and bearing carry Gaussian
 * noise. Odometry is the body-forward speed with noise and the measured yaw rate.
 */
export class LandmarkFrontend {
  private slots=new Map<string,{id:number;x:number;y:number}>();
  private random:()=>number;
  constructor(private readonly settings:LandmarkSettings,private readonly seed:number,
    private readonly options={spacing:2.5,minRange:.3,maxRange:8,rangeStd:.05,bearingStd:.02,speedStd:.03}){
    this.random=mulberry(seed);
  }
  reset(){this.slots.clear();this.random=mulberry(this.seed);}
  private gaussian(){
    const u=Math.max(this.random(),1e-12),v=this.random();
    return Math.sqrt(-2*Math.log(u))*Math.cos(2*Math.PI*v);
  }
  private landmark(i:number,j:number){
    // Hash jitter: the same cell always holds the same landmark.
    const r=mulberry((i*73856093)^(j*19349663)^this.seed);
    const s=this.options.spacing;
    return {x:(i+.2+.6*r())*s,y:(j+.2+.6*r())*s};
  }
  observe(truth:Pick<Truth,'x'|'y'|'z'|'quaternion'|'velocity'>,origin:Pose,frame:Pick<SensorFrame,'imu'|'imuIntervals'>,calibration:Calibration):LandmarkFrame {
    const yaw0=yawOf(origin.quaternion),c0=Math.cos(yaw0),s0=Math.sin(yaw0);
    const dxw=truth.x-origin.x,dyw=truth.y-origin.y;
    const x=c0*dxw+s0*dyw,y=-s0*dxw+c0*dyw,heading=wrap(yawOf(truth.quaternion)-yaw0);
    const yawWorld=yawOf(truth.quaternion);
    const forward=truth.velocity[0]*Math.cos(yawWorld)+truth.velocity[1]*Math.sin(yawWorld);
    const gyro=frame.imuIntervals?.length?frame.imuIntervals.reduce((sum,item)=>sum+item.imu.gyro[2]*item.dt,0)/
      Math.max(frame.imuIntervals.reduce((sum,item)=>sum+item.dt,0),1e-9):frame.imu?.gyro[2]??0;
    const halfFov=Math.atan2(calibration.width/2,calibration.fx);
    const {spacing,minRange,maxRange,rangeStd,bearingStd,speedStd}=this.options;
    const observations:LandmarkObservation[]=[];
    const reach=Math.ceil(maxRange/spacing)+1,ci=Math.floor(x/spacing),cj=Math.floor(y/spacing);
    for(let i=ci-reach;i<=ci+reach;i++)for(let j=cj-reach;j<=cj+reach;j++){
      const lm=this.landmark(i,j),range=Math.hypot(lm.x-x,lm.y-y),bearing=wrap(Math.atan2(lm.y-y,lm.x-x)-heading);
      if(range<minRange||range>maxRange||Math.abs(bearing)>halfFov)continue;
      const key=`${i},${j}`;let slot=this.slots.get(key);
      if(!slot){
        if(this.slots.size>=this.settings.capacity)continue;
        slot={id:this.slots.size+1,...lm};this.slots.set(key,slot);
      }
      observations.push({id:slot.id,range:Math.max(range+rangeStd*this.gaussian(),0),bearing:wrap(bearing+bearingStd*this.gaussian())});
    }
    observations.sort((a,b)=>a.range-b.range);
    return {v:forward+speedStd*this.gaussian(),w:gyro,altitude:truth.z-origin.z,observations,
      truth:Array.from(this.slots.values(),({id,x,y})=>({id,x,y}))};
  }
}

/** The subset of a Rumoca interactive session this adapter needs. */
export interface LandmarkSolverSession {
  input_names():string;get(name:string):number|undefined;set_inputs(values:string):void;
  advance_to(time:number):void;time():number;reset():void;reset_at?(time:number):void;free():void;
}
type Frame=Pick<SensorFrame,'time'|'dt'>&{landmarkObservations?:LandmarkFrame};

/** Feeds odometry and one landmark observation per model sample, round-robin. */
export class LandmarkSlamSession {
  private started=false;private turn=0;private observed=new Set<number>();
  constructor(private readonly solver:LandmarkSolverSession,private readonly settings:LandmarkSettings,private readonly model:string){
    try{
      const names=JSON.parse(solver.input_names());
      if(!Array.isArray(names)||!LANDMARK_SLAM_INPUTS.every(name=>names.includes(name)))
        throw new Error(`Landmark SLAM source must declare inputs ${LANDMARK_SLAM_INPUTS.join(', ')}`);
      this.estimate();
    }catch(error){solver.free();throw error;}
  }
  reset(time=0){
    if(time===0)this.solver.reset();
    else if(this.solver.reset_at)this.solver.reset_at(time);
    else throw new Error('Nonzero-time reset requires Rumoca reset_at support');
    this.started=false;this.turn=0;this.observed.clear();
    return this.estimate();
  }
  step(frame:Frame){
    if(!frame||!Number.isFinite(frame.time)||!Number.isFinite(frame.dt)||frame.dt<=0||frame.dt>.2)
      throw new Error('Landmark SLAM requires a finite timestamp and 0 < dt ≤ 0.2 seconds');
    const start=frame.time-frame.dt;
    if(!this.started&&Math.abs(start)>1e-6&&Math.abs(start-this.solver.time())>1e-6)this.reset(start);
    if(Math.abs(start-this.solver.time())>1e-6)throw new Error('Discontinuous landmark SLAM frame');
    const data=frame.landmarkObservations,period=this.settings.samplePeriod,observations=data?.observations??[];
    const set=(observation?:LandmarkObservation)=>this.solver.set_inputs(JSON.stringify([
      ['v_cmd',data?.v??0],['w_cmd',data?.w??0],
      ['obs_id',observation?.id??0],['obs_range',observation?.range??0],['obs_bearing',observation?.bearing??0]]));
    // Each sample instant in (start, time] receives the next visible landmark.
    for(let k=Math.floor(start/period+1e-9)+1;k*period<=frame.time+1e-9;k++){
      const observation=observations.length?observations[this.turn++%observations.length]:undefined;
      if(observation)this.observed.add(observation.id);
      set(observation);this.solver.advance_to(Math.min(k*period,frame.time));
    }
    set();
    if(this.solver.time()<frame.time-1e-9)this.solver.advance_to(frame.time);
    this.started=true;return this.estimate(data);
  }
  estimate(data?:LandmarkFrame):Estimate{
    const read=(name:string)=>{
      const value=this.solver.get(name);
      if(typeof value!=='number'||!Number.isFinite(value))throw new Error(`${this.model} must expose finite ${name}`);
      return value;
    };
    const x=read('x_est'),y=read('y_est'),theta=read('theta_est');
    const ids=Array.from(this.observed).sort((a,b)=>a-b);
    const points=ids.map(id=>[read(`lm_x[${id}]`),read(`lm_y[${id}]`),0]);
    let landmarkError=0;
    if(data)for(const id of ids){const t=data.truth.find(item=>item.id===id);if(t)landmarkError+=Math.hypot(points[ids.indexOf(id)][0]-t.x,points[ids.indexOf(id)][1]-t.y);}
    return {x,y,z:data?.altitude??0,quaternion:[Math.cos(theta/2),0,0,Math.sin(theta/2)],points,
      confidence:ids.length?Math.min(1,.2+ids.length/this.settings.capacity):.1,
      diagnostics:{model:this.model,backend:'Rumoca Solve IR session',landmarks:ids.length,visible:data?.observations.length??0,
        meanLandmarkError:ids.length?landmarkError/ids.length:0,frontEnd:'simulated D435 range-bearing, known IDs',altitude:'held from altimeter truth'}};
  }
  free(){this.solver.free();}
}
