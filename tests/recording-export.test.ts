import {it,expect} from 'vitest';
import {recordingBlob} from '../src/recording-export';
import type {RunRecord} from '../src/types';
it('exports replay-compatible typed image data and yields during a recording',async()=>{
 const records=Array.from({length:9},(_,sequence)=>({frame:{sequence,rgb:new Uint8Array([0,127,255]),depth:new Uint16Array([0,65535]),time:sequence*.1},estimate:{x:sequence,points:[[1,2,3]],diagnostics:{inputMode:'camera-only'}},command:{}})) as unknown as RunRecord[];
 let yields=0;const blob=await recordingBlob({format:'slam-lab-dataset',version:2},records,async()=>{yields++;});
 const result=JSON.parse(await blob.text());expect(yields).toBe(2);expect(result.version).toBe(2);expect(result.records).toHaveLength(9);
 expect(result.records[8].frame.rgb).toEqual([0,127,255]);expect(result.records[8].frame.depth).toEqual([0,65535]);expect(result.records[8].estimate.x).toBe(8);expect(result.records[8].estimate.points).toEqual([]);
 expect(records[8].estimate.points).toEqual([[1,2,3]]);expect(result.records[8].frame.imu).toBeUndefined();
});
