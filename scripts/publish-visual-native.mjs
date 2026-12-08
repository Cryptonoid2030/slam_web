import {mkdir,readFile,writeFile,copyFile} from 'node:fs/promises';
import {resolve,join} from 'node:path';
import {createHash} from 'node:crypto';
import {publishedAssets,readExport} from './slam-native-manifest.mjs';

const [exportsPath,sourcePath,destinationPath]=process.argv.slice(2);
if(!exportsPath||!sourcePath||!destinationPath)throw Error('Supply export directory, visual.mo and destination');
const destination=resolve(destinationPath);
const pinnedRoot=resolve('public/vendor/slam');
const pinned=JSON.parse(await readFile(join(pinnedRoot,'manifest.json'),'utf8'));
const initializer={...pinned.profiles['424x240'].models.initialize,inputMode:'rgbd-only'};
const step=await readExport('D435VisualStep',resolve(exportsPath));
const source=await readFile(sourcePath);
const sourceSha256=createHash('sha256').update(source).digest('hex');
const {manifest,blobs}=publishedAssets({step},{sourceSha256,exportedFrom:'Rumoca native_step visual RGB-D'});
if(manifest.models.step.state.previous_hash!==initializer.state.next_hash)
  throw Error('Visual step does not share the initializer state schema');
manifest.models.initialize=initializer;
manifest.models.step.inputMode='rgbd-only';
await mkdir(destination,{recursive:true});
for(const [name,asset] of blobs)await writeFile(join(destination,name),asset.bytes);
for(const file of Object.values(initializer.files))await copyFile(join(pinnedRoot,file.file),join(destination,file.file));
manifest.profiles={'424x240':{sourceSha256,models:manifest.models}};
await writeFile(join(destination,'manifest.json'),JSON.stringify(manifest,null,2)+'\n');
console.log('Published native RGB-D-only variant: '+sourceSha256);
