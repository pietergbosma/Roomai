import init, { TsdfVolume, OccupancyMap } from './wasm/roomai_geometry.js';
let volume=null,occupancy=null,frames=0,busy=false;
const VOXEL=.02,TRUNC=.06,COARSE_TRIANGLE_LIMIT=30000;
const meshColorCache=new Map();
function colorizeMesh(xyz,rgb,width,height,K,c2w,depth,depthWidth,depthHeight){
 const started=performance.now(),out=new Float32Array(xyz.length/3*6),total=xyz.length/3;
 const canSample=!!(rgb&&width>0&&height>0&&K&&c2w&&depth&&depthWidth>0&&depthHeight>0);
 const r00=c2w?.[0]??1,r01=c2w?.[1]??0,r02=c2w?.[2]??0;
 const r10=c2w?.[4]??0,r11=c2w?.[5]??1,r12=c2w?.[6]??0;
 const r20=c2w?.[8]??0,r21=c2w?.[9]??0,r22=c2w?.[10]??1;
 const tx=c2w?.[3]??0,ty=c2w?.[7]??0,tz=c2w?.[11]??0;
 let projected=0,depthMatched=0,sampled=0,cacheHits=0,coloredVertices=0,noDepth=0,nearMiss=0,midMiss=0,farMiss=0,meshInFront=0,meshBehind=0,matchedErrorSum=0;
 for(let i=0;i<total;i++){
  const x=xyz[i*3],y=xyz[i*3+1],z=xyz[i*3+2],key=Math.round(x/.02)+','+Math.round(y/.02)+','+Math.round(z/.02);
  let color=meshColorCache.get(key)||[.58,.60,.62];
  if(meshColorCache.has(key))cacheHits++;
  if(canSample){
   const dx=x-tx,dy=y-ty,dz=z-tz;
   const cx=r00*dx+r10*dy+r20*dz,cy=r01*dx+r11*dy+r21*dz,cz=r02*dx+r12*dy+r22*dz;
   if(cz>.12){
    const u=Math.round(K[0]*cx/cz+K[2]),v=Math.round(K[4]*cy/cz+K[5]);
    if(u>=0&&u<width&&v>=0&&v<height){
     projected++;
     const du0=Math.floor((u+.5)*depthWidth/width),dv0=Math.floor((v+.5)*depthHeight/height);
     let bestDiff=Infinity,bestSignedDiff=0;
     for(let oy=-1;oy<=1;oy++)for(let ox=-1;ox<=1;ox++){
      const du=du0+ox,dv=dv0+oy;
      if(du<0||du>=depthWidth||dv<0||dv>=depthHeight)continue;
      const observed=depth[dv*depthWidth+du];
      if(Number.isFinite(observed)){const signed=observed-cz,diff=Math.abs(signed);if(diff<bestDiff){bestDiff=diff;bestSignedDiff=signed;}}
     }
     if(bestDiff<=Math.max(.04,cz*.02)){
      depthMatched++;matchedErrorSum+=bestDiff;
      const idx=((height-1-v)*width+u)*4;
      if(idx>=0&&idx+2<rgb.length){
       const fresh=[rgb[idx]/255,rgb[idx+1]/255,rgb[idx+2]/255];
       color=meshColorCache.has(key)?color.map((old,j)=>old*.72+fresh[j]*.28):fresh;
       meshColorCache.set(key,color);sampled++;
      }
     }else if(!Number.isFinite(bestDiff))noDepth++;
     else if(bestSignedDiff>0){meshInFront++;if(bestDiff<=.08)nearMiss++;else if(bestDiff<=.15)midMiss++;else farMiss++;}
     else {meshBehind++;if(bestDiff<=.08)nearMiss++;else if(bestDiff<=.15)midMiss++;else farMiss++;}
    }
   }
  }
  if(meshColorCache.has(key))coloredVertices++;
  out[i*6]=x;out[i*6+1]=y;out[i*6+2]=z;out[i*6+3]=color[0];out[i*6+4]=color[1];out[i*6+5]=color[2];
 }
 if(meshColorCache.size>500000){const keep=new Map();let n=0;for(const entry of meshColorCache){keep.set(...entry);if(++n>=360000)break;}meshColorCache.clear();for(const entry of keep)meshColorCache.set(...entry);}
 return {vertices:out,ms:performance.now()-started,stats:{total,projected,depthMatched,sampled,cacheHits,grayFallback:Math.max(0,total-coloredVertices),noDepth,nearMiss,midMiss,farMiss,meshInFront,meshBehind,meanMatchedError:depthMatched?matchedErrorSum/depthMatched:null,canSample}};
}

const BLOCK_SIZE=.32,TOTAL_TRIANGLE_LIMIT=720000,MAX_EXTRACTED_TRIANGLES=240000,STALE_COMPLETE_PASSES=3,OCCUPANCY_STRIDE=3;
let meshBlocks=new Map(),triangleTotal=0,availableTriangles=0,extractionBlocksSeen=new Set();
let lastTsdfPruneStats=[0,0,0,0],lastTsdfPruneFrame=0;
let lastFreeSpaceDiagnostics={freeSpaceChecked:0,freeSpaceProtected:0,freeVertexEvidence:0,freeSpaceAllThree:0,freeSpaceRemoved:0,pruneFrame:0};
async function ensure(){if(volume&&occupancy)return;await init();if(!volume)volume=new TsdfVolume(VOXEL,TRUNC);if(!occupancy)occupancy=new OccupancyMap(.02);}
function triangleInfo(a,b,c){
 const cx=(a[0]+b[0]+c[0])/3,cy=(a[1]+b[1]+c[1])/3,cz=(a[2]+b[2]+c[2])/3;
 const ab=[b[0]-a[0],b[1]-a[1],b[2]-a[2]],ac=[c[0]-a[0],c[1]-a[1],c[2]-a[2]];
 let nx=ab[1]*ac[2]-ab[2]*ac[1],ny=ab[2]*ac[0]-ab[0]*ac[2],nz=ab[0]*ac[1]-ab[1]*ac[0];
 const len=Math.hypot(nx,ny,nz)||1;nx/=len;ny/=len;nz/=len;
 const block=[Math.floor(cx/BLOCK_SIZE),Math.floor(cy/BLOCK_SIZE),Math.floor(cz/BLOCK_SIZE)].join(',');
 const key=Math.round(cx/.02)+','+Math.round(cy/.02)+','+Math.round(cz/.02)+':'+Math.round(nx*3)+','+Math.round(ny*3)+','+Math.round(nz*3);
 return {block,key,triangle:[...a,...b,...c]};
}
function hashKey(s){let h=2166136261;for(let i=0;i<s.length;i++){h^=s.charCodeAt(i);h=Math.imul(h,16777619);}return h>>>0;}
function mergeIntoBlocks(mesh,m,depth,occupancy,checkFreeSpace){
 let added=0,geometryUpdated=0,refreshed=0,skippedCapacity=0,reusedSlots=0,processed=0;const selectedBlocks=new Set();
 const pending=new Map(),aggregate={total:0,projected:0,depthMatched:0,sampled:0,cacheHits:0,grayFallback:0,noDepth:0,nearMiss:0,midMiss:0,farMiss:0,meshInFront:0,meshBehind:0,matchedErrorSum:0};
 let colorizeMs=0;
 const rgb=m.rgb?new Uint8Array(m.rgb):null;
 for(let i=0;i+8<mesh.length;i+=9){
  processed++;
  const info=triangleInfo([mesh[i],mesh[i+1],mesh[i+2]],[mesh[i+3],mesh[i+4],mesh[i+5]],[mesh[i+6],mesh[i+7],mesh[i+8]]);
  selectedBlocks.add(info.block);extractionBlocksSeen.add(info.block);
  let block=meshBlocks.get(info.block);
  if(!block){
   if(triangleTotal>=TOTAL_TRIANGLE_LIMIT){skippedCapacity++;continue;}
   block={triangles:new Map(),nextSlot:0,capacity:64,fullUpload:true,freeSlots:[]};meshBlocks.set(info.block,block);
  }
  let record=block.triangles.get(info.key),isNew=!record,geometryChanged=false,refresh=false;
  if(isNew){
   if(triangleTotal>=TOTAL_TRIANGLE_LIMIT){skippedCapacity++;continue;}
   const reusedSlot=block.freeSlots.length>0;
   const slot=reusedSlot?block.freeSlots.pop():block.nextSlot++;
   if(reusedSlot)reusedSlots++;
   if(slot>=block.capacity){while(slot>=block.capacity)block.capacity*=2;block.fullUpload=true;}
   record={slot,triangle:info.triangle,vertices:null,lastSeenFrame:frames};block.triangles.set(info.key,record);triangleTotal++;added++;geometryChanged=true;
  }else{
   record.lastSeenFrame=frames;
   let maxDelta=0;for(let j=0;j<9;j++)maxDelta=Math.max(maxDelta,Math.abs(record.triangle[j]-info.triangle[j]));
   if(maxDelta>.004){record.triangle=info.triangle;geometryChanged=true;geometryUpdated++;}
   else if(rgb&&((hashKey(info.key)+frames)%8===0)){refresh=true;refreshed++;}
  }
  if(!geometryChanged&&!refresh)continue;
  const colored=colorizeMesh(new Float32Array(record.triangle),rgb,m.rgbWidth||0,m.rgbHeight||0,m.rgbK,m.rgbC2w,depth,m.width,m.height);
  colorizeMs+=colored.ms;record.vertices=colored.vertices;
  for(const k of Object.keys(aggregate)){if(k!=='matchedErrorSum')aggregate[k]+=colored.stats[k]||0;}
  if(colored.stats.meanMatchedError!==null)aggregate.matchedErrorSum+=colored.stats.meanMatchedError*colored.stats.depthMatched;
  if(!pending.has(info.block))pending.set(info.block,new Map());
  pending.get(info.block).set(record.slot,record.vertices);
 }
 const completeExtraction=mesh.length/9<MAX_EXTRACTED_TRIANGLES;
 let removed=0;
 if(completeExtraction){
  for(const [id,block] of meshBlocks){
   for(const [key,record] of block.triangles){
    if(frames-record.lastSeenFrame<STALE_COMPLETE_PASSES)continue;
    block.triangles.delete(key);block.freeSlots.push(record.slot);triangleTotal--;removed++;
    if(!pending.has(id))pending.set(id,new Map());
    pending.get(id).set(record.slot,new Float32Array(18));
   }
  }
 }
 // A capped TSDF extraction cannot prove absence. Independently remove only old
 // render triangles whose three vertices all have repeated free-space evidence.
 let freeSpaceRemoved=0,freeSpaceChecked=0,freeSpaceProtected=0,freeVertexEvidence=0,freeSpaceAllThree=0;
 if(checkFreeSpace){
  for(const [id,block] of meshBlocks){
   for(const [key,record] of block.triangles){
    freeSpaceChecked++;
    if(record.lastSeenFrame===frames){freeSpaceProtected++;continue;}
    const t=record.triangle;
    const f0=occupancy.is_confirmed_free_nearby(t[0],t[1],t[2],6),f1=occupancy.is_confirmed_free_nearby(t[3],t[4],t[5],6),f2=occupancy.is_confirmed_free_nearby(t[6],t[7],t[8],6);
    const fc=occupancy.is_confirmed_free_nearby((t[0]+t[3]+t[6])/3,(t[1]+t[4]+t[7])/3,(t[2]+t[5]+t[8])/3,6);
    freeVertexEvidence+=(f0?1:0)+(f1?1:0)+(f2?1:0);
    if(f0&&f1&&f2&&fc){freeSpaceAllThree++;
     block.triangles.delete(key);block.freeSlots.push(record.slot);triangleTotal--;removed++;freeSpaceRemoved++;
     if(!pending.has(id))pending.set(id,new Map());
     pending.get(id).set(record.slot,new Float32Array(18));
    }
   }
  }
 }
 const coloredBlocks=[],transfer=[];
 for(const [id,updates] of pending){
  const block=meshBlocks.get(id);
  if(block.fullUpload){
   const full=new Float32Array(block.nextSlot*18);
   for(const rec of block.triangles.values())if(rec.vertices)full.set(rec.vertices,rec.slot*18);
   coloredBlocks.push({id,capacityTriangles:block.capacity,usedTriangles:block.nextSlot,fullData:full.buffer,ranges:[]});
   transfer.push(full.buffer);block.fullUpload=false;
  }else{
   const slots=Array.from(updates.keys()).sort((a,b)=>a-b),ranges=[];
   for(let p=0;p<slots.length;){
    const start=slots[p],run=[updates.get(start)];let q=p+1,last=start;
    while(q<slots.length&&slots[q]===last+1){run.push(updates.get(slots[q]));last=slots[q];q++;}
    const data=new Float32Array(run.length*18);run.forEach((v,j)=>data.set(v,j*18));
    ranges.push({startSlot:start,data:data.buffer,triangles:run.length});transfer.push(data.buffer);p=q;
   }
   coloredBlocks.push({id,capacityTriangles:block.capacity,usedTriangles:block.nextSlot,fullData:null,ranges});
  }
 }
 const colorStats={...aggregate,meanMatchedError:aggregate.depthMatched?aggregate.matchedErrorSum/aggregate.depthMatched:null};
 const transferredBytes=transfer.reduce((n,b)=>n+b.byteLength,0);
 let freeSlotsTotal=0,selectedBlockFreeSlots=0;for(const [id,b] of meshBlocks){freeSlotsTotal+=b.freeSlots.length;if(selectedBlocks.has(id))selectedBlockFreeSlots+=b.freeSlots.length;}
 return {coloredBlocks,transfer,added,reusedSlots,freeSlotsTotal,selectedBlockFreeSlots,geometryUpdated,refreshed,removed,freeSpaceRemoved,freeSpaceChecked,freeSpaceProtected,freeVertexEvidence,freeSpaceAllThree,completeExtraction,processed,blocks:meshBlocks.size,selectedSpatialBlocks:selectedBlocks.size,cumulativeSpatialBlocks:extractionBlocksSeen.size,skippedCapacity,cacheFull:triangleTotal>=TOTAL_TRIANGLE_LIMIT,colorizeMs,colorStats,transferredBytes};
}
self.onmessage=async e=>{const m=e.data||{};try{
 if(m.type==='init'){await ensure();self.postMessage({type:'ready'});return;}
 if(m.type==='clear'){await ensure();volume.clear();occupancy.clear();frames=0;meshBlocks.clear();triangleTotal=0;availableTriangles=0;extractionBlocksSeen.clear();meshColorCache.clear();lastTsdfPruneStats=[0,0,0,0];lastTsdfPruneFrame=0;lastFreeSpaceDiagnostics={freeSpaceChecked:0,freeSpaceProtected:0,freeVertexEvidence:0,freeSpaceAllThree:0,freeSpaceRemoved:0,pruneFrame:0};self.postMessage({type:'cleared'});return;}
 if(m.type!=='integrate')return;
 await ensure();if(busy)return;busy=true;
 const depth=new Float32Array(m.depth),pose=Float32Array.from(m.c2w);
 const updates=volume.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,m.stride||1);
 const occupancyUpdates=occupancy.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,OCCUPANCY_STRIDE);
 const occupancyStats=occupancy.stats();
 frames++;
 const prunePass=frames%10===0;
 const pruneStats=prunePass?volume.prune_free_space_diagnostics(occupancy,6):lastTsdfPruneStats;
 if(prunePass){lastTsdfPruneStats=Array.from(pruneStats);lastTsdfPruneFrame=frames;}
 const [tsdfPruneChecked,tsdfPruneFreeEvidence,tsdfPruneOccupiedVeto,prunedVoxels]=lastTsdfPruneStats;
 if(frames===1||frames%10===0)availableTriangles=volume.surface_mesh_available_triangles();
 // A large odd stride rotates the candidate start on every frame, spreading a capped extraction over the full TSDF.
 const extracted=volume.surface_mesh_spatial_rotating(MAX_EXTRACTED_TRIANGLES,frames*7919);
 const merged=mergeIntoBlocks(extracted,m,depth,occupancy,prunePass);
 let coarseVertices=null,coarseColorizeMs=0,coarseCoverageMs=0,coarseFilterMs=0,coarseColorStats=null,coarseUpdate=false,coarseSpatialBlocks=0,coarseBounds=null,coarseReplacedTriangles=0;
 if(frames===1||frames%10===0){
  coarseUpdate=true;
  const coarse=volume.surface_mesh_coarse(COARSE_TRIANGLE_LIMIT,frames*3571);
  if(coarse.length){
   // Index persistent fine triangles by 8 cm cells. Only stable fine coverage may replace coarse geometry.
   const coverageStarted=performance.now(),coverage=new Map(),cellSize=.08;
   for(const block of meshBlocks.values())for(const rec of block.triangles.values()){
    const t=rec.triangle,x=(t[0]+t[3]+t[6])/3,y=(t[1]+t[4]+t[7])/3,z=(t[2]+t[5]+t[8])/3;
    const abx=t[3]-t[0],aby=t[4]-t[1],abz=t[5]-t[2],acx=t[6]-t[0],acy=t[7]-t[1],acz=t[8]-t[2];
    let nx=aby*acz-abz*acy,ny=abz*acx-abx*acz,nz=abx*acy-aby*acx;const nl=Math.hypot(nx,ny,nz)||1;nx/=nl;ny/=nl;nz/=nl;
    const key=Math.floor(x/cellSize)+','+Math.floor(y/cellSize)+','+Math.floor(z/cellSize);
    let a=coverage.get(key);if(!a){a={count:0,x:0,y:0,z:0,nx:0,ny:0,nz:0};coverage.set(key,a);}
    a.count++;a.x+=x;a.y+=y;a.z+=z;a.nx+=nx;a.ny+=ny;a.nz+=nz;
   }
   coarseCoverageMs=performance.now()-coverageStarted;
   const filterStarted=performance.now(),kept=[];
   for(let i=0;i+8<coarse.length;i+=9){
    const ax=coarse[i],ay=coarse[i+1],az=coarse[i+2],bx=coarse[i+3],by=coarse[i+4],bz=coarse[i+5],cx=coarse[i+6],cy=coarse[i+7],cz=coarse[i+8];
    const mx=(ax+bx+cx)/3,my=(ay+by+cy)/3,mz=(az+bz+cz)/3;
    const abx=bx-ax,aby=by-ay,abz=bz-az,acx=cx-ax,acy=cy-ay,acz=cz-az;
    let nx=aby*acz-abz*acy,ny=abz*acx-abx*acz,nz=abx*acy-aby*acx;const nl=Math.hypot(nx,ny,nz)||1;nx/=nl;ny/=nl;nz/=nl;
    let covered=false;const gx=Math.floor(mx/cellSize),gy=Math.floor(my/cellSize),gz=Math.floor(mz/cellSize);
    for(let dz=-1;dz<=1&&!covered;dz++)for(let dy=-1;dy<=1&&!covered;dy++)for(let dx=-1;dx<=1&&!covered;dx++){
     const a=coverage.get((gx+dx)+','+(gy+dy)+','+(gz+dz));if(!a||a.count<4)continue;
     if(Math.hypot(a.x/a.count-mx,a.y/a.count-my,a.z/a.count-mz)>.075)continue;
     const fn=Math.hypot(a.nx,a.ny,a.nz)||1,dot=Math.abs((nx*a.nx+ny*a.ny+nz*a.nz)/fn);
     if(dot>=.65)covered=true;
    }
    if(covered)coarseReplacedTriangles++;else kept.push(ax,ay,az,bx,by,bz,cx,cy,cz);
   }
   coarseFilterMs=performance.now()-filterStarted;
   if(kept.length){
    const colored=colorizeMesh(new Float32Array(kept),m.rgb?new Uint8Array(m.rgb):null,m.rgbWidth||0,m.rgbHeight||0,m.rgbK,m.rgbC2w,depth,m.width,m.height);
    coarseVertices=colored.vertices;coarseColorizeMs=colored.ms;coarseColorStats=colored.stats;
    const blocks=new Set();let minX=Infinity,minY=Infinity,minZ=Infinity,maxX=-Infinity,maxY=-Infinity,maxZ=-Infinity;
    for(let i=0;i+17<coarseVertices.length;i+=18){
     const x=(coarseVertices[i]+coarseVertices[i+6]+coarseVertices[i+12])/3,y=(coarseVertices[i+1]+coarseVertices[i+7]+coarseVertices[i+13])/3,z=(coarseVertices[i+2]+coarseVertices[i+8]+coarseVertices[i+14])/3;
     blocks.add(Math.floor(x/BLOCK_SIZE)+','+Math.floor(y/BLOCK_SIZE)+','+Math.floor(z/BLOCK_SIZE));
     minX=Math.min(minX,x);minY=Math.min(minY,y);minZ=Math.min(minZ,z);maxX=Math.max(maxX,x);maxY=Math.max(maxY,y);maxZ=Math.max(maxZ,z);
    }
    coarseSpatialBlocks=blocks.size;coarseBounds={min:[minX,minY,minZ],max:[maxX,maxY,maxZ]};
   }
  }
  if(!coarseVertices)coarseVertices=new Float32Array(0);
 }
 if(prunePass)lastFreeSpaceDiagnostics={freeSpaceChecked:merged.freeSpaceChecked,freeSpaceProtected:merged.freeSpaceProtected,freeVertexEvidence:merged.freeVertexEvidence,freeSpaceAllThree:merged.freeSpaceAllThree,freeSpaceRemoved:merged.freeSpaceRemoved,pruneFrame:frames};
 const {coloredBlocks,transfer}=merged;
 const changedTriangles=coloredBlocks.reduce((sum,b)=>sum+(b.fullData?b.usedTriangles:b.ranges.reduce((n,r)=>n+r.triangles,0)),0);
 self.postMessage({type:'integrated',frames,updates,voxels:volume.voxel_count(),prunedVoxels,tsdfPruneChecked:lastTsdfPruneStats[0],tsdfPruneFreeEvidence:lastTsdfPruneStats[1],tsdfPruneOccupiedVeto:lastTsdfPruneStats[2],tsdfPruneFrame:lastTsdfPruneFrame,
  coloredBlocks,coarseMesh:coarseVertices?coarseVertices.buffer:null,coarseUpdate,coarseTriangles:coarseVertices?coarseVertices.length/18:0,coarseReplacedTriangles,coarseSpatialBlocks,coarseBounds,coarseColorizeMs,coarseCoverageMs,coarseFilterMs,coarseColorStats,colorizeMs:merged.colorizeMs+coarseColorizeMs,colorStats:merged.colorStats,triangles:triangleTotal,extractedTriangles:extracted.length/9,
  added:merged.added,updated:merged.geometryUpdated,refreshed:merged.refreshed,removed:merged.removed,freeSpaceRemoved:lastFreeSpaceDiagnostics.freeSpaceRemoved,freeSpaceChecked:lastFreeSpaceDiagnostics.freeSpaceChecked,freeSpaceProtected:lastFreeSpaceDiagnostics.freeSpaceProtected,freeVertexEvidence:lastFreeSpaceDiagnostics.freeVertexEvidence,freeSpaceAllThree:lastFreeSpaceDiagnostics.freeSpaceAllThree,freeSpacePruneFrame:lastFreeSpaceDiagnostics.pruneFrame,completeExtraction:merged.completeExtraction,processedTriangles:merged.processed,blocks:merged.blocks,changedBlocks:coloredBlocks.length,changedTriangles,transferredBytes:merged.transferredBytes,
  skippedCapacity:merged.skippedCapacity,reusedSlots:merged.reusedSlots,cacheFull:merged.cacheFull,selectedSpatialBlocks:merged.selectedSpatialBlocks,cumulativeSpatialBlocks:merged.cumulativeSpatialBlocks,extractionRotation:frames*7919,availableTriangles,occupancyUpdates,occupancyStats},coarseVertices?[...transfer,coarseVertices.buffer]:transfer);
 busy=false;
 }catch(err){busy=false;self.postMessage({type:'error',message:err?.message||String(err)});}};