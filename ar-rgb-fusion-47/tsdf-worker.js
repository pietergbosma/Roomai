import init, { TsdfVolume, OccupancyMap } from './wasm/roomai_geometry.js';
let volume=null,occupancy=null,frames=0,busy=false;
const VOXEL=.02,TRUNC=.06;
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
 let added=0,updated=0,skippedCapacity=0;
 for(let i=0;i+8<mesh.length;i+=9){
  const info=triangleInfo([mesh[i],mesh[i+1],mesh[i+2]],[mesh[i+3],mesh[i+4],mesh[i+5]],[mesh[i+6],mesh[i+7],mesh[i+8]]);
  let block=meshBlocks.get(info.block);
  if(!block){if(triangleTotal>=TOTAL_TRIANGLE_LIMIT){skippedCapacity++;continue;}block=new Map();meshBlocks.set(info.block,block);}
  if(block.has(info.key)){block.set(info.key,info.triangle);updated++;}
  else if(triangleTotal<TOTAL_TRIANGLE_LIMIT){block.set(info.key,info.triangle);triangleTotal++;added++;}
  else skippedCapacity++;
 }
 const fullBlocks=0;
 const packed=new Float32Array(triangleTotal*9);let offset=0;
 for(const block of meshBlocks.values())for(const tri of block.values()){packed.set(tri,offset);offset+=9;}
 return {packed,added,updated,blocks:meshBlocks.size,fullBlocks,skippedCapacity,cacheFull:triangleTotal>=TOTAL_TRIANGLE_LIMIT};
}
self.onmessage=async e=>{const m=e.data||{};try{
 if(m.type==='init'){await ensure();self.postMessage({type:'ready'});return;}
 if(m.type==='clear'){await ensure();volume.clear();occupancy.clear();frames=0;meshBlocks.clear();triangleTotal=0;availableTriangles=0;self.postMessage({type:'cleared'});return;}
 if(m.type!=='integrate')return;
 await ensure();if(busy)return;busy=true;
 const depth=new Float32Array(m.depth),pose=Float32Array.from(m.c2w);
 const updates=volume.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,m.stride||1);
 const occupancyUpdates=occupancy.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,OCCUPANCY_STRIDE);
 const occupancyStats=occupancy.stats();
 frames++;
 if(frames===1||frames%10===0)availableTriangles=volume.surface_mesh_available_triangles();
 const extracted=volume.surface_mesh_spatial(240000);
 const merged=mergeIntoBlocks(extracted);
 self.postMessage({type:'integrated',frames,updates,voxels:volume.voxel_count(),
  mesh:merged.packed.buffer,triangles:triangleTotal,extractedTriangles:extracted.length/9,
  added:merged.added,updated:merged.updated,blocks:merged.blocks,fullBlocks:merged.fullBlocks,
  skippedCapacity:merged.skippedCapacity,cacheFull:merged.cacheFull,availableTriangles,occupancyUpdates,occupancyStats,
  rgb:m.rgb,rgbWidth:m.rgbWidth,rgbHeight:m.rgbHeight,rgbK:m.rgbK,rgbC2w:m.rgbC2w,
  depth:m.depth,depthWidth:m.width,depthHeight:m.height},
  [merged.packed.buffer,m.depth,...(m.rgb?[m.rgb]:[])]);
 busy=false;
 }catch(err){busy=false;self.postMessage({type:'error',message:err?.message||String(err)});}};
