export const ROOM_CELL_METERS=0.08;
const MAX_CELLS=60000;
const MAX_DISTANCE=20;
type Cell=[number,number,number];
export type RoomScan={cells:Cell[];cameraHeight:number};

export class RoomCapture {
  private cells=new Map<string,Cell>();
  add(points:readonly number[][]){
    for(const [x,y,z] of points){
      if(this.cells.size>=MAX_CELLS)break;
      if(![x,y,z].every(value=>Number.isFinite(value)&&Math.abs(value)<MAX_DISTANCE))continue;
      const cell:Cell=[Math.round(x/ROOM_CELL_METERS),Math.round(y/ROOM_CELL_METERS),Math.round(z/ROOM_CELL_METERS)];
      this.cells.set(cell.join(','),cell);
    }
  }
  get size(){return this.cells.size;}
  finish(cameraHeight:number):RoomScan{
    if(this.size<100)throw new Error('Collect at least 100 room samples before saving.');
    if(!Number.isFinite(cameraHeight)||cameraHeight<0.2||cameraHeight>3)throw new Error('Enter the initial camera height between 0.2 and 3 m.');
    return {cells:[...this.cells.values()],cameraHeight};
  }
}

async function openRoomDatabase():Promise<IDBDatabase>{
  return new Promise((resolve,reject)=>{
    const request=indexedDB.open('slam-lab-room',1);
    request.onupgradeneeded=()=>request.result.createObjectStore('scans');
    request.onsuccess=()=>resolve(request.result);
    request.onerror=()=>reject(request.error);
  });
}

export async function saveRoomScan(scan:RoomScan):Promise<void>{
  const db=await openRoomDatabase();
  try{
    await new Promise<void>((resolve,reject)=>{
      const tx=db.transaction('scans','readwrite');
      tx.oncomplete=()=>resolve();
      tx.onabort=()=>reject(tx.error);
      tx.objectStore('scans').put(scan,'current');
    });
  }finally{db.close();}
}

export async function loadRoomScan():Promise<RoomScan|undefined>{
  const db=await openRoomDatabase();
  try{
    return await new Promise((resolve,reject)=>{
      const request=db.transaction('scans','readonly').objectStore('scans').get('current');
      request.onsuccess=()=>resolve(request.result);
      request.onerror=()=>reject(request.error);
    });
  }finally{db.close();}
}
