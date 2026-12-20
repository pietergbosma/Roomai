import init,{TsdfVolume} from './wasm/roomai_geometry.js';
let volume=null,busy=false;
self.onmessage=async e=>{
 const m=e.data||{};
 try{
  if(m.type==='init'){
   if(!volume){await init();volume=new TsdfVolume(.025,.075);}
   self.postMessage({type:'ready'});return;
  }
  if(m.type==='clear'){
   if(volume)volume.clear();busy=false;self.postMessage({type:'cleared'});return;
  }
  if(m.type==='integrate'){
   if(!volume){await init();volume=new TsdfVolume(.025,.075);}
   if(busy)return;busy=true;
   const depth=new Float32Array(m.depth);
   const updates=volume.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,new Float32Array(m.c2w),m.stride);
   const frames=volume.frame_count();
   const result={type:'integrated',updates,voxels:volume.voxel_count(),frames};
   if(frames===1||frames%5===0){const surface=volume.surface_points(12000);result.surface=surface.buffer;busy=false;self.postMessage(result,[surface.buffer]);}
   else{busy=false;self.postMessage(result);}
  }
 }catch(err){busy=false;self.postMessage({type:'error',message:err?.message||String(err)});}
};