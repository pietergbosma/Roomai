import init, { TsdfVolume } from './wasm/roomai_geometry.js';
let volume=null,frames=0,busy=false;
const VOXEL=.02,TRUNC=.06;
const CACHE_LIMIT=480000;
let persistentTriangles=new Map();
async function ensure(){if(volume)return;await init();volume=new TsdfVolume(VOXEL,TRUNC);}
function triangleKey(a,b,c){
 const cx=(a[0]+b[0]+c[0])/3,cy=(a[1]+b[1]+c[1])/3,cz=(a[2]+b[2]+c[2])/3;
 const ab=[b[0]-a[0],b[1]-a[1],b[2]-a[2]],ac=[c[0]-a[0],c[1]-a[1],c[2]-a[2]];
 let nx=ab[1]*ac[2]-ab[2]*ac[1],ny=ab[2]*ac[0]-ab[0]*ac[2],nz=ab[0]*ac[1]-ab[1]*ac[0];
 const len=Math.hypot(nx,ny,nz)||1;nx/=len;ny/=len;nz/=len;
 // A 2cm centroid grid plus a coarse normal signature gives a stable identity
 // for the same local TSDF facet while allowing its vertices to be refreshed.
 return Math.round(cx/.02)+','+Math.round(cy/.02)+','+Math.round(cz/.02)+':'+Math.round(nx*3)+','+Math.round(ny*3)+','+Math.round(nz*3);
}
function mergePersistentMesh(mesh){
 let added=0,updated=0;
 for(let i=0;i+8<mesh.length;i+=9){
  const a=[mesh[i],mesh[i+1],mesh[i+2]],b=[mesh[i+3],mesh[i+4],mesh[i+5]],c=[mesh[i+6],mesh[i+7],mesh[i+8]];
  const key=triangleKey(a,b,c),tri=[...a,...b,...c];
  if(persistentTriangles.has(key)){persistentTriangles.set(key,tri);updated++;}
  else if(persistentTriangles.size<CACHE_LIMIT){persistentTriangles.set(key,tri);added++;}
 }
 const packed=new Float32Array(persistentTriangles.size*9);let offset=0;
 for(const tri of persistentTriangles.values()){packed.set(tri,offset);offset+=9;}
 return {packed,added,updated,cacheFull:persistentTriangles.size>=CACHE_LIMIT};
}
self.onmessage=async e=>{const m=e.data||{};try{
 if(m.type==='init'){await ensure();self.postMessage({type:'ready'});return;}
 if(m.type==='clear'){await ensure();volume.clear();frames=0;persistentTriangles.clear();self.postMessage({type:'cleared'});return;}
 if(m.type!=='integrate')return;
 await ensure();if(busy)return;busy=true;
 const depth=new Float32Array(m.depth),pose=Float32Array.from(m.c2w);
 const updates=volume.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,m.stride||1);
 frames++;
 const availableTriangles=volume.surface_mesh_available_triangles();
 const extracted=volume.surface_mesh_spatial(240000);
 const merged=mergePersistentMesh(extracted);
 self.postMessage({type:'integrated',frames,updates,voxels:volume.voxel_count(),
  mesh:merged.packed.buffer,triangles:persistentTriangles.size,extractedTriangles:extracted.length/9,
  added:merged.added,updated:merged.updated,cacheFull:merged.cacheFull,availableTriangles,
  rgb:m.rgb,rgbWidth:m.rgbWidth,rgbHeight:m.rgbHeight,rgbK:m.rgbK,rgbC2w:m.rgbC2w,
  depth:m.depth,depthWidth:m.width,depthHeight:m.height},
  [merged.packed.buffer,m.depth,...(m.rgb?[m.rgb]:[])]);
 busy=false;
 }catch(err){busy=false;self.postMessage({type:'error',message:err?.message||String(err)});}};
