// RoomAI v35: persistent mesh with depth-confirmed stale surface cleanup.
const meshMap=new Map();let frames=0;
const MAX_TRIANGLES=80000;
const FREE_CONFIRMATIONS=3;
function projectWorld(p,viewInv,projection,w,h){const c=mul(viewInv,[p[0],p[1],p[2],1]);if(c[2]>=-1e-5)return null;const q=mul(projection,c);if(Math.abs(q[3])<1e-8)return null;const nx=q[0]/q[3],ny=q[1]/q[3];if(nx< -1||nx>1||ny< -1||ny>1)return null;return {x:Math.min(w-1,Math.max(0,Math.floor((nx*.5+.5)*w))),y:Math.min(h-1,Math.max(0,Math.floor((1-(ny*.5+.5))*h))),depth:-c[2]};}
function cleanupVisibleSurface(z,w,h,projection,cameraWorld){const viewInv=inv(cameraWorld);if(!viewInv)return 0;let removed=0;for(const [key,t] of meshMap){const p=[(t.v[0]+t.v[6]+t.v[12])/3,(t.v[1]+t.v[7]+t.v[13])/3,(t.v[2]+t.v[8]+t.v[14])/3];const q=projectWorld(p,viewInv,projection,w,h);if(!q)continue;const measured=z[q.y*w+q.x];if(!Number.isFinite(measured))continue;if(measured>q.depth+.12){t.freeHits=(t.freeHits||0)+1;if(t.freeHits>=FREE_CONFIRMATIONS){meshMap.delete(key);removed++;}}else if(measured<q.depth-.12){t.freeHits=0;}else{t.freeHits=0;}}return removed;}
function mul(m,v){return [m[0]*v[0]+m[4]*v[1]+m[8]*v[2]+m[12]*v[3],m[1]*v[0]+m[5]*v[1]+m[9]*v[2]+m[13]*v[3],m[2]*v[0]+m[6]*v[1]+m[10]*v[2]+m[14]*v[3],m[3]*v[0]+m[7]*v[1]+m[11]*v[2]+m[15]*v[3]];}
function inv(m){const a=Array.from({length:4},(_,r)=>[m[r],m[4+r],m[8+r],m[12+r],+(r===0),+(r===1),+(r===2),+(r===3)]);for(let c=0;c<4;c++){let p=c;for(let r=c+1;r<4;r++)if(Math.abs(a[r][c])>Math.abs(a[p][c]))p=r;if(Math.abs(a[p][c])<1e-10)return null;[a[c],a[p]]=[a[p],a[c]];const d=a[c][c];for(let j=0;j<8;j++)a[c][j]/=d;for(let r=0;r<4;r++)if(r!==c){const f=a[r][c];for(let j=0;j<8;j++)a[r][j]-=f*a[c][j];}}const o=new Float32Array(16);for(let r=0;r<4;r++)for(let c=0;c<4;c++)o[c*4+r]=a[r][c+4];return o;}
function reconstruct(u,v,d,ip,cw){const q=mul(ip,[2*u-1,1-2*v,-1,1]);if(!Number.isFinite(q[3])||Math.abs(q[3])<1e-8)return null;const z=q[2]/q[3];if(z>=-1e-8)return null;const k=d/-z,w=mul(cw,[q[0]/q[3]*k,q[1]/q[3]*k,-d,1]);return w.every(Number.isFinite)?[w[0],w[1],w[2]]:null;}
function fuse(m){
 const z=new Float32Array(m.depth),rgb=new Uint8Array(m.rgb),ip=inv(m.projection);
 if(!ip)return {data:new ArrayBuffer(0),mesh:new ArrayBuffer(0),triangles:0,observedTriangles:0,provisional:0,retained:meshMap.size,added:0,merged:0,refined:0};
 const w=m.width,h=m.height,grid=new Array(w*h);
 // Reconstruct every valid native depth sample. This allows near-field surfaces to retain sensor detail.
 for(let y=0;y<h;y++)for(let x=0;x<w;x++){
  const d=z[y*w+x];if(!Number.isFinite(d)||d<.2||d>8)continue;
  const u=(x+.5)/w,v=(y+.5)/h,p=reconstruct(u,v,d,ip,m.cameraWorld);if(!p)continue;
  const ix=Math.min(m.rgbWidth-1,Math.floor(u*m.rgbWidth)),iy=Math.min(m.rgbHeight-1,Math.floor((1-v)*m.rgbHeight)),ri=(iy*m.rgbWidth+ix)*4;
  grid[y*w+x]={d,p,r:m.hasRgb?rgb[ri]/255:.78,g:m.hasRgb?rgb[ri+1]/255:.82,b:m.hasRgb?rgb[ri+2]/255:.88};
 }
 const removed=cleanupVisibleSurface(z,w,h,m.projection,m.cameraWorld);
 const seen=new Set();let added=0,merged=0,refined=0;
 const tri=(a,b,c)=>{
  const ab=[b.p[0]-a.p[0],b.p[1]-a.p[1],b.p[2]-a.p[2]],ac=[c.p[0]-a.p[0],c.p[1]-a.p[1],c.p[2]-a.p[2]];
  let nx=ab[1]*ac[2]-ab[2]*ac[1],ny=ab[2]*ac[0]-ab[0]*ac[2],nz=ab[0]*ac[1]-ab[1]*ac[0],nl=Math.hypot(nx,ny,nz);if(nl<1e-8)return;nx/=nl;ny/=nl;nz/=nl;
  const cx=(a.p[0]+b.p[0]+c.p[0])/3,cy=(a.p[1]+b.p[1]+c.p[1])/3,cz=(a.p[2]+b.p[2]+c.p[2])/3;
  const edge=Math.max(Math.hypot(...ab),Math.hypot(...ac),Math.hypot(b.p[0]-c.p[0],b.p[1]-c.p[1],b.p[2]-c.p[2]));
  const key=Math.floor(cx/.01)+','+Math.floor(cy/.01)+','+Math.floor(cz/.01)+':'+Math.round(nx*3)+','+Math.round(ny*3)+','+Math.round(nz*3);
  const v=[a.p[0],a.p[1],a.p[2],a.r,a.g,a.b,b.p[0],b.p[1],b.p[2],b.r,b.g,b.b,c.p[0],c.p[1],c.p[2],c.r,c.g,c.b],old=meshMap.get(key);seen.add(key);
  if(old){
   if(edge<old.edge*.78){old.v=v;old.edge=edge;old.hits=Math.max(2,old.hits+1);old.lastSeen=frames;refined++;return;}
   if(edge>old.edge*1.28){old.lastSeen=frames;return;}
   const alpha=old.hits<5?.30:.16;for(let j=0;j<18;j++)old.v[j]=old.v[j]*(1-alpha)+v[j]*alpha;
   old.edge=Math.min(old.edge,edge);old.hits=Math.min(1000,old.hits+1);old.lastSeen=frames;merged++;
  }else if(meshMap.size<MAX_TRIANGLES){meshMap.set(key,{v,edge,hits:1,lastSeen:frames});added++;}
 };
 // Adaptive local cell size: 1 native pixel nearby, 2 at medium range, 4 farther away.
 // Depth discontinuities are rejected before triangulation.
 for(let y=0;y<h-1;y++)for(let x=0;x<w-1;x++){
  const a=grid[y*w+x];if(!a)continue;
  const step=a.d<1.5?1:a.d<4?2:3;
  if(x%step!==0||y%step!==0||x+step>=w||y+step>=h)continue;
  const b=grid[y*w+x+step],c=grid[(y+step)*w+x],d=grid[(y+step)*w+x+step];
  if(!b||!c||!d)continue;const lo=Math.min(a.d,b.d,c.d,d.d),hi=Math.max(a.d,b.d,c.d,d.d);
  if(hi-lo>Math.max(.025,lo*.012))continue;
  const maxEdge=Math.max(.045,lo*.035);
  const edgeLen=(p,q)=>Math.hypot(p.p[0]-q.p[0],p.p[1]-q.p[1],p.p[2]-q.p[2]);
  if(edgeLen(a,b)>maxEdge||edgeLen(a,c)>maxEdge||edgeLen(b,d)>maxEdge||edgeLen(c,d)>maxEdge||edgeLen(b,c)>maxEdge||edgeLen(a,d)>maxEdge)continue;
  tri(a,b,c);tri(b,d,c);
 }
 frames++;let stable=0;for(const t of meshMap.values())if(t.hits>=2)stable++;
 const mesh=new Float32Array(stable*18);let i=0;for(const t of meshMap.values())if(t.hits>=2){mesh.set(t.v,i);i+=18;}
 return {data:new ArrayBuffer(0),mesh:mesh.buffer,triangles:stable,observedTriangles:seen.size,provisional:meshMap.size-stable,added,merged,refined,removed,retained:meshMap.size,capacity:MAX_TRIANGLES};
}
self.onmessage=e=>{const m=e.data||{};try{if(m.type==='init'){self.postMessage({type:'ready'});return;}if(m.type==='clear'){meshMap.clear();frames=0;self.postMessage({type:'cleared'});return;}if(m.type==='fuse'){const r=fuse(m),data=r.data,mesh=r.mesh;delete r.data;delete r.mesh;self.postMessage({type:'fused',...r,data,mesh,frames},[data,mesh]);}}catch(err){self.postMessage({type:'error',message:err?.message||String(err)});}};
