import init, { TsdfVolume, OccupancyMap } from './wasm/roomai_geometry.js';
let volume=null,occupancy=null,frames=0,busy=false;
const VOXEL=.02,TRUNC=.06;
const meshColorCache=new Map();
function colorizeMesh(xyz,rgb,width,height,K,c2w,depth,depthWidth,depthHeight){
 const started=performance.now(),out=new Float32Array(xyz.length/3*6),total=xyz.length/3;
 const canSample=!!(rgb&&width>0&&height>0&&K&&c2w&&depth&&depthWidth>0&&depthHeight>0);
 const r00=c2w?.[0]??1,r01=c2w?.[1]??0,r02=c2w?.[2]??0;
 const r10=c2w?.[4]??0,r11=c2w?.[5]??1,r12=c2w?.[6]??0;
 const r20=c2w?.[8]??0,r21=c2w?.[9]??0,r22=c2w?.[10]??1;
 const tx=c2w?.[3]??0,ty=c2w?.[7]??0,tz=c2w?.[11]??0;
 let projected=0,depthMatched=0,sampled=0,cacheHits=0,coloredVertices=0,noDepth=0,nearMiss=0,midMiss=0,farMiss=0,matchedErrorSum=0;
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
     let bestDiff=Infinity;
     for(let oy=-1;oy<=1;oy++)for(let ox=-1;ox<=1;ox++){
      const du=du0+ox,dv=dv0+oy;
      if(du<0||du>=depthWidth||dv<0||dv>=depthHeight)continue;
      const observed=depth[dv*depthWidth+du];
      if(Number.isFinite(observed)){const diff=Math.abs(observed-cz);if(diff<bestDiff)bestDiff=diff;}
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
     else if(bestDiff<=.08)nearMiss++;
     else if(bestDiff<=.15)midMiss++;
     else farMiss++;
    }
   }
  }
  if(meshColorCache.has(key))coloredVertices++;
  out[i*6]=x;out[i*6+1]=y;out[i*6+2]=z;out[i*6+3]=color[0];out[i*6+4]=color[1];out[i*6+5]=color[2];
 }
 if(meshColorCache.size>500000){const keep=new Map();let n=0;for(const entry of meshColorCache){keep.set(...entry);if(++n>=360000)break;}meshColorCache.clear();for(const entry of keep)meshColorCache.set(...entry);}
 return {vertices:out,ms:performance.now()-started,stats:{total,projected,depthMatched,sampled,cacheHits,grayFallback:Math.max(0,total-coloredVertices),noDepth,nearMiss,midMiss,farMiss,meanMatchedError:depthMatched?matchedErrorSum/depthMatched:null,canSample}};
}

const BLOCK_SIZE=.32,TOTAL_TRIANGLE_LIMIT=720000,OCCUPANCY_STRIDE=6;
let meshBlocks=new Map(),triangleTotal=0,availableTriangles=0;
async function ensure(){if(volume&&occupancy)return;await init();if(!volume)volume=new TsdfVolume(VOXEL,TRUNC);if(!occupancy)occupancy=new OccupancyMap(.05);}
function triangleInfo(a,b,c){
 const cx=(a[0]+b[0]+c[0])/3,cy=(a[1]+b[1]+c[1])/3,cz=(a[2]+b[2]+c[2])/3;
 const ab=[b[0]-a[0],b[1]-a[1],b[2]-a[2]],ac=[c[0]-a[0],c[1]-a[1],c[2]-a[2]];
 let nx=ab[1]*ac[2]-ab[2]*ac[1],ny=ab[2]*ac[0]-ab[0]*ac[2],nz=ab[0]*ac[1]-ab[1]*ac[0];
 const len=Math.hypot(nx,ny,nz)||1;nx/=len;ny/=len;nz/=len;
 const block=[Math.floor(cx/BLOCK_SIZE),Math.floor(cy/BLOCK_SIZE),Math.floor(cz/BLOCK_SIZE)].join(',');
 const key=Math.round(cx/.02)+','+Math.round(cy/.02)+','+Math.round(cz/.02)+':'+Math.round(nx*3)+','+Math.round(ny*3)+','+Math.round(nz*3);
 return {block,key,triangle:[...a,...b,...c]};
}
function mergeIntoBlocks(mesh){
 let added=0,updated=0,skippedCapacity=0;const changed=new Set();
 for(let i=0;i+8<mesh.length;i+=9){
  const info=triangleInfo([mesh[i],mesh[i+1],mesh[i+2]],[mesh[i+3],mesh[i+4],mesh[i+5]],[mesh[i+6],mesh[i+7],mesh[i+8]]);
  let block=meshBlocks.get(info.block);
  if(!block){if(triangleTotal>=TOTAL_TRIANGLE_LIMIT){skippedCapacity++;continue;}block=new Map();meshBlocks.set(info.block,block);}
  if(block.has(info.key)){block.set(info.key,info.triangle);updated++;changed.add(info.block);}
  else if(triangleTotal<TOTAL_TRIANGLE_LIMIT){block.set(info.key,info.triangle);triangleTotal++;added++;changed.add(info.block);}
  else skippedCapacity++;
 }
 const deltas=[];
 for(const id of changed){const block=meshBlocks.get(id),packed=new Float32Array(block.size*9);let offset=0;for(const tri of block.values()){packed.set(tri,offset);offset+=9;}deltas.push({id,xyz:packed.buffer,triangles:block.size});}
 return {deltas,added,updated,blocks:meshBlocks.size,fullBlocks:0,skippedCapacity,cacheFull:triangleTotal>=TOTAL_TRIANGLE_LIMIT};
}
self.onmessage=async e=>{const m=e.data||{};try{
 if(m.type==='init'){await ensure();self.postMessage({type:'ready'});return;}
 if(m.type==='clear'){await ensure();volume.clear();occupancy.clear();frames=0;meshBlocks.clear();triangleTotal=0;availableTriangles=0;meshColorCache.clear();self.postMessage({type:'cleared'});return;}
 if(m.type!=='integrate')return;
 await ensure();if(busy)return;busy=true;
 const depth=new Float32Array(m.depth),pose=Float32Array.from(m.c2w);
 const updates=volume.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,m.stride||1);
 const occupancyUpdates=occupancy.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,OCCUPANCY_STRIDE);
 const occupancyStats=occupancy.stats();
 frames++;
 if(frames===1||frames%10===0)availableTriangles=volume.surface_mesh_available_triangles();
 const extracted=volume.surface_mesh_spatial(240000);
 const merged=mergeIntoBlocks(extracted),coloredBlocks=[],transfer=[];
 const aggregate={total:0,projected:0,depthMatched:0,sampled:0,cacheHits:0,grayFallback:0,noDepth:0,nearMiss:0,midMiss:0,farMiss:0,matchedErrorSum:0};
 let colorizeMs=0;
 for(const delta of merged.deltas){
  const colored=colorizeMesh(new Float32Array(delta.xyz),m.rgb?new Uint8Array(m.rgb):null,m.rgbWidth||0,m.rgbHeight||0,m.rgbK,m.rgbC2w,depth,m.width,m.height);
  colorizeMs+=colored.ms;Object.keys(aggregate).forEach(k=>{if(k!=='matchedErrorSum')aggregate[k]+=colored.stats[k]||0;});
  if(colored.stats.meanMatchedError!==null)aggregate.matchedErrorSum+=colored.stats.meanMatchedError*colored.stats.depthMatched;
  coloredBlocks.push({id:delta.id,vertices:colored.vertices.buffer,triangles:delta.triangles});transfer.push(colored.vertices.buffer);
 }
 const colorStats={...aggregate,meanMatchedError:aggregate.depthMatched?aggregate.matchedErrorSum/aggregate.depthMatched:null};
 const changedTriangles=coloredBlocks.reduce((sum,b)=>sum+b.triangles,0),transferredBytes=coloredBlocks.reduce((sum,b)=>sum+b.vertices.byteLength,0);
 self.postMessage({type:'integrated',frames,updates,voxels:volume.voxel_count(),
  coloredBlocks,colorizeMs,colorStats,triangles:triangleTotal,extractedTriangles:extracted.length/9,
  added:merged.added,updated:merged.updated,blocks:merged.blocks,changedBlocks:coloredBlocks.length,changedTriangles,transferredBytes,fullBlocks:merged.fullBlocks,
  skippedCapacity:merged.skippedCapacity,cacheFull:merged.cacheFull,availableTriangles,occupancyUpdates,occupancyStats},transfer);
 busy=false;
 }catch(err){busy=false;self.postMessage({type:'error',message:err?.message||String(err)});}};
