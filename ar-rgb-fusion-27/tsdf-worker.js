import init,{TsdfVolume,OccupancyMap} from './wasm/roomai_geometry.js';
let volume=null,occupancy=null;
self.onmessage=async e=>{
 const m=e.data||{};
 try{
  if(m.type==='init'){
   if(!volume){await init();volume=new TsdfVolume(.025,.075);occupancy=new OccupancyMap(.05);}
   self.postMessage({type:'ready'});return;
  }
  if(m.type==='clear'){
   if(volume)volume.clear();if(occupancy)occupancy.clear();
   self.postMessage({type:'cleared'});return;
  }
  if(m.type==='integrate'){
   if(!volume){await init();volume=new TsdfVolume(.025,.075);occupancy=new OccupancyMap(.05);}
   const depth=new Float32Array(m.depth),pose=new Float32Array(m.c2w);
   const stride=Math.max(1,m.stride||1);
   const updates=volume.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,stride);
   const occ=occupancy.integrate_depth_frame(depth,m.width,m.height,m.fx,m.fy,m.cx,m.cy,pose,stride);
   const frames=volume.frame_count();
   const result={type:'integrated',updates,voxels:volume.voxel_count(),frames,
     occupancy:occupancy.stats(),occupancyUpdates:occ};
   if(frames===1||frames%5===0){const surface=volume.surface_points(12000);result.surface=surface.buffer;self.postMessage(result,[surface.buffer]);}
   else self.postMessage(result);
  }
 }catch(err){self.postMessage({type:'error',message:err?.message||String(err)});}
};