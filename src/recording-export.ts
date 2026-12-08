import type {RunRecord} from './types';

/** Encode each camera frame separately so a full recording never becomes one
 * giant JavaScript string or a second set of expanded image arrays. */
export async function recordingBlob(header:Record<string,unknown>,records:readonly RunRecord[],yieldControl=()=>new Promise<void>(resolve=>setTimeout(resolve,0))):Promise<Blob>{
  const prefix=JSON.stringify(header);
  const parts:BlobPart[]=[prefix.slice(0,-1)+',"records":['];
  for(let i=0;i<records.length;i++){
    const r=records[i];
    const json=JSON.stringify({...r,estimate:{...r.estimate,points:[]}},(_key,value)=>
      ArrayBuffer.isView(value)?Array.from(value as unknown as ArrayLike<number>):value);
    parts.push(new Blob([i?',':'',json]));
    if(i%4===3)await yieldControl();
  }
  parts.push(']}');
  return new Blob(parts,{type:'application/json'});
}
