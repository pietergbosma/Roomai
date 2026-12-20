import init, { TsdfVolume } from './wasm/roomai_geometry.js';
let volume=null,frames=0,busy=false;
const VOXEL=.02,TRUNC=.06,MAX_POINTS=45000;
async function ensure(){if(volume)return;await init();volume=new TsdfVolume(VOXEL,TRUNC);}
self.onmessage=async e=>{const m=e.data||{};try{
 if(m.type==='init'){await ensure();self.postMessage({type:'ready'});return;}
 if(m.type==='clear'){await ensure();volume.clear();frames=0;self.postMessage({type:'cleared'});return;}
 if(m.type!=='integrate')return;
 await ensure();if(busy)return;busy=true;
 const depth=new Float32Array(m.depth),pose=Float32Array.from(m.c2w);
 const updates=volume.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,m.stride||1);
 frames++;const surface=volume.surface_points(MAX_POINTS);
 const mesh=volume.surface_mesh(30000);
 self.postMessage({type:'integrated',frames,updates,voxels:volume.voxel_count(),surface:surface.buffer,mesh:mesh.buffer,triangles:mesh.length/9},[surface.buffer,mesh.buffer]);
 busy=false;
 }catch(err){busy=false;self.postMessage({type:'error',message:err?.message||String(err)});}};
