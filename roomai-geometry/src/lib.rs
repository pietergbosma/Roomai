use std::collections::{BTreeMap, HashMap};
use wasm_bindgen::prelude::*;

#[derive(Clone, Copy, Default)]
struct Voxel { tsdf: f32, weight: f32, observations: u16, last_frame: u32 }

#[wasm_bindgen]
pub struct TsdfVolume {
    voxel_size: f32,
    truncation: f32,
    voxels: HashMap<(i32, i32, i32), Voxel>,
    frames: u32,
}

#[wasm_bindgen]
impl TsdfVolume {
    #[wasm_bindgen(constructor)]
    pub fn new(voxel_size: f32, truncation: f32) -> Result<TsdfVolume, JsValue> {
        if !voxel_size.is_finite() || !truncation.is_finite() || voxel_size <= 0.0 || truncation < voxel_size {
            return Err(JsValue::from_str("voxel_size moet > 0 zijn en truncation >= voxel_size"));
        }
        Ok(Self { voxel_size, truncation, voxels: HashMap::new(), frames: 0 })
    }

    // depth is row-major meters; invalid values are NaN or <= 0.
    // c2w is a row-major 4x4 OpenCV-camera-to-world matrix (right, down, forward).
    pub fn integrate_depth_frame(
        &mut self, depth: &[f32], width: u32, height: u32,
        fx: f32, fy: f32, cx: f32, cy: f32, c2w: &[f32], stride: u32
    ) -> Result<u32, JsValue> {
        let w = width as usize; let h = height as usize;
        if w == 0 || h == 0 || depth.len() != w*h || c2w.len() != 16 ||
           !fx.is_finite() || !fy.is_finite() || fx <= 0.0 || fy <= 0.0 || stride == 0 {
            return Err(JsValue::from_str("Ongeldige dieptekaart, intrinsics, pose of stride"));
        }
        if c2w.iter().any(|v| !v.is_finite()) { return Err(JsValue::from_str("Pose bevat geen eindige waarden")); }
        // Aggregate all pixel-ray contributions per voxel within this frame first.
        // Neighboring pixels are highly correlated; letting each ray increment the
        // persistent TSDF weight would make one viewpoint outweigh later viewpoints.
        let mut frame_samples: HashMap<(i32, i32, i32), (f32, u16)> = HashMap::new();
        let frame_id = self.frames + 1;
        let step = self.voxel_size;
        let mu = self.truncation;
        for v in (0..h).step_by(stride as usize) {
            for u in (0..w).step_by(stride as usize) {
                let z = depth[v*w+u];
                if !z.is_finite() || z < 0.15 || z > 12.0 { continue; }
                let rx = (u as f32 - cx) / fx;
                let ry = (v as f32 - cy) / fy;
                let start = (z - mu).max(0.10);
                let end = z + mu;
                let mut t = start;
                while t <= end {
                    let cam_x = rx*t; let cam_y = ry*t; let cam_z = t;
                    let wx = c2w[0]*cam_x + c2w[1]*cam_y + c2w[2]*cam_z + c2w[3];
                    let wy = c2w[4]*cam_x + c2w[5]*cam_y + c2w[6]*cam_z + c2w[7];
                    let wz = c2w[8]*cam_x + c2w[9]*cam_y + c2w[10]*cam_z + c2w[11];
                    let key = ((wx/step).floor() as i32, (wy/step).floor() as i32, (wz/step).floor() as i32);
                    // Projective signed distance along camera z; normalized to [-1, 1].
                    let sdf = ((z-t)/mu).clamp(-1.0, 1.0);
                    let sample = frame_samples.entry(key).or_insert((0.0, 0));
                    sample.0 += sdf;
                    sample.1 = sample.1.saturating_add(1);
                    t += step;
                }
            }
        }
        let mut updates = 0u32;
        for (key, (sdf_sum, sample_count)) in frame_samples {
            if sample_count == 0 { continue; }
            let sdf = sdf_sum / sample_count as f32;
            let voxel = self.voxels.entry(key).or_default();
            if voxel.last_frame != frame_id {
                voxel.last_frame = frame_id;
                voxel.observations = voxel.observations.saturating_add(1);
            }
            // One balanced TSDF vote per voxel per depth frame, regardless of how
            // many adjacent image pixels happened to traverse that same voxel.
            let new_weight = (voxel.weight + 1.0).min(64.0);
            voxel.tsdf = (voxel.tsdf*voxel.weight + sdf) / (voxel.weight + 1.0);
            voxel.weight = new_weight;
            updates += 1;
        }
        self.frames += 1;
        Ok(updates)
    }

    // Flat xyz float array of voxels near the zero crossing. This is a point/surfel export,
    // not a watertight marching-cubes mesh.
    pub fn surface_points(&self, max_points: usize) -> Vec<f32> {
        let mut out = Vec::new();
        for (&(x,y,z), voxel) in &self.voxels {
            if voxel.weight >= 1.0 && voxel.tsdf.abs() <= 0.25 && out.len()/3 < max_points {
                out.push((x as f32 + 0.5)*self.voxel_size);
                out.push((y as f32 + 0.5)*self.voxel_size);
                out.push((z as f32 + 0.5)*self.voxel_size);
            }
        }
        out
    }


    // Extract an interpolated triangle surface from fully observed 2cm TSDF grid cells.
    // Six tetrahedra per cube avoid a large marching-cubes lookup table.
    pub fn surface_mesh(&self, max_triangles: usize) -> Vec<f32> {
        let mut out = Vec::new();
        let corners = [(0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1)];
        let tetrahedra = [[0usize,5,1,6],[0,1,2,6],[0,2,3,6],[0,3,7,6],[0,7,4,6],[0,4,5,6]];
        let mut candidates: Vec<(i32,i32,i32)> = self.voxels.keys().copied().collect();
        // HashMap iteration order is not a suitable mesh order when a triangle cap is active.
        // Sort by world-grid coordinates so repeated extractions keep a stable spatial subset.
        candidates.sort_unstable_by_key(|&(x,y,z)| (z,y,x));
        let mut values = [Voxel::default();8];
        let mut positions = [[0.0f32;3];8];
        for (x,y,z) in candidates {
            if out.len()/9 >= max_triangles { break; }
            let mut complete = true;
            for i in 0..8 {
                let (dx,dy,dz)=corners[i];
                if let Some(v)=self.voxels.get(&(x+dx,y+dy,z+dz)) {
                    values[i]=*v;
                    positions[i]=[(x+dx) as f32*self.voxel_size+self.voxel_size*0.5,
                                  (y+dy) as f32*self.voxel_size+self.voxel_size*0.5,
                                  (z+dz) as f32*self.voxel_size+self.voxel_size*0.5];
                    if v.weight < 1.0 || v.observations < 2 { complete=false; }
                } else { complete=false; break; }
            }
            if !complete { continue; }
            for tet in tetrahedra {
                if out.len()/9 >= max_triangles { break; }
                let mut inside=[0usize;4]; let mut outside=[0usize;4]; let mut ni=0; let mut no=0;
                for &idx in &tet {
                    if values[idx].tsdf < 0.0 { inside[ni]=idx; ni+=1; }
                    else { outside[no]=idx; no+=1; }
                }
                if ni==0 || ni==4 { continue; }
                let interp = |a:usize,b:usize| -> [f32;3] {
                    let va=values[a].tsdf; let vb=values[b].tsdf;
                    let denom=va-vb;
                    let t=if denom.abs()<1e-6 {0.5} else {(va/denom).clamp(0.0,1.0)};
                    [positions[a][0]+(positions[b][0]-positions[a][0])*t,
                     positions[a][1]+(positions[b][1]-positions[a][1])*t,
                     positions[a][2]+(positions[b][2]-positions[a][2])*t]
                };
                let mut tri = |a:[f32;3],b:[f32;3],c:[f32;3]| {
                    if out.len()/9 < max_triangles {
                        out.extend_from_slice(&a); out.extend_from_slice(&b); out.extend_from_slice(&c);
                    }
                };
                if ni==1 {
                    tri(interp(inside[0],outside[0]),interp(inside[0],outside[1]),interp(inside[0],outside[2]));
                } else if ni==3 {
                    tri(interp(outside[0],inside[0]),interp(outside[0],inside[2]),interp(outside[0],inside[1]));
                } else {
                    let a=interp(inside[0],outside[0]);
                    let b=interp(inside[0],outside[1]);
                    let c=interp(inside[1],outside[0]);
                    let d=interp(inside[1],outside[1]);
                    tri(a,b,c); tri(b,d,c);
                }
            }
        }
        out
    }


    // Stratified extraction: 32cm world blocks are visited round-robin.
    pub fn surface_mesh_spatial(&self, max_triangles: usize) -> Vec<f32> {
        self.surface_mesh_spatial_rotating(max_triangles, 0)
    }

    // Rotate the starting point between capped extractions so the same spatial
    // subset is not permanently favored. Rotation is a candidate-cell offset.
    pub fn surface_mesh_spatial_rotating(&self, max_triangles: usize, rotation: usize) -> Vec<f32> {
        if max_triangles == 0 { return Vec::new(); }
        let corners = [(0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1)];
        let tetrahedra = [[0usize,5,1,6],[0,1,2,6],[0,2,3,6],[0,3,7,6],[0,7,4,6],[0,4,5,6]];
        let mut blocks: BTreeMap<(i32,i32,i32), Vec<(i32,i32,i32)>> = BTreeMap::new();
        for &(x,y,z) in self.voxels.keys() {
            let valid = corners.iter().all(|&(dx,dy,dz)| self.voxels.get(&(x+dx,y+dy,z+dz))
                .map(|v| v.weight >= 1.0 && v.observations >= 2).unwrap_or(false));
            if valid { blocks.entry((x.div_euclid(16),y.div_euclid(16),z.div_euclid(16))).or_default().push((x,y,z)); }
        }
        for cells in blocks.values_mut() { cells.sort_unstable_by_key(|&(x,y,z)| (z,y,x)); }
        let max_rank=blocks.values().map(|v|v.len()).max().unwrap_or(0);
        let mut candidates=Vec::new();
        for rank in 0..max_rank { for cells in blocks.values() { if let Some(&c)=cells.get(rank) { candidates.push(c); } } }
        let mut out=Vec::new(); let mut values=[Voxel::default();8]; let mut positions=[[0.0f32;3];8];
        let candidate_count=candidates.len();
        if candidate_count==0 { return out; }
        let start=rotation % candidate_count;
        for offset in 0..candidate_count {
            if out.len()/9 >= max_triangles { break; }
            let (x,y,z)=candidates[(start+offset)%candidate_count];
            for i in 0..8 {
                let (dx,dy,dz)=corners[i]; values[i]=self.voxels[&(x+dx,y+dy,z+dz)];
                positions[i]=[(x+dx) as f32*self.voxel_size+self.voxel_size*0.5,(y+dy) as f32*self.voxel_size+self.voxel_size*0.5,(z+dz) as f32*self.voxel_size+self.voxel_size*0.5];
            }
            for tet in tetrahedra {
                if out.len()/9 >= max_triangles { break; }
                let mut inside=[0usize;4]; let mut outside=[0usize;4]; let mut ni=0; let mut no=0;
                for &idx in &tet { if values[idx].tsdf<0.0 { inside[ni]=idx;ni+=1; } else { outside[no]=idx;no+=1; } }
                if ni==0||ni==4 {continue;}
                let interp=|a:usize,b:usize|->[f32;3]{let va=values[a].tsdf;let vb=values[b].tsdf;let d=va-vb;let t=if d.abs()<1e-6{0.5}else{(va/d).clamp(0.0,1.0)};[positions[a][0]+(positions[b][0]-positions[a][0])*t,positions[a][1]+(positions[b][1]-positions[a][1])*t,positions[a][2]+(positions[b][2]-positions[a][2])*t]};
                let mut tri=|a:[f32;3],b:[f32;3],c:[f32;3]|{if out.len()/9<max_triangles{out.extend_from_slice(&a);out.extend_from_slice(&b);out.extend_from_slice(&c);}};
                if ni==1 {tri(interp(inside[0],outside[0]),interp(inside[0],outside[1]),interp(inside[0],outside[2]));}
                else if ni==3 {tri(interp(outside[0],inside[0]),interp(outside[0],inside[2]),interp(outside[0],inside[1]));}
                else {let a=interp(inside[0],outside[0]);let b=interp(inside[0],outside[1]);let c=interp(inside[1],outside[0]);let d=interp(inside[1],outside[1]);tri(a,b,c);tri(b,d,c);}
            }
        }
        out
    }

    // Coarse LOD sampled on a 4-voxel lattice (8 cm at the 2 cm TSDF resolution).
    // It uses the same metric TSDF values; it does not invent or rescale depth.
    pub fn surface_mesh_coarse(&self, max_triangles: usize, rotation: usize) -> Vec<f32> {
        if max_triangles == 0 { return Vec::new(); }
        let step=4i32;
        let radius=2i32;
        let corners=[(0,0,0),(step,0,0),(step,step,0),(0,step,0),(0,0,step),(step,0,step),(step,step,step),(0,step,step)];
        let tetrahedra=[[0usize,5,1,6],[0,1,2,6],[0,2,3,6],[0,3,7,6],[0,7,4,6],[0,4,5,6]];
        // Coarse grid corners rarely coincide with measured 2 cm TSDF voxels.
        // Gather nearby fine voxels (4 cm radius) and average their signed distances.
        let sample_corner=|gx:i32,gy:i32,gz:i32|->Option<Voxel>{
            let(mut weighted_sum,mut total_weight,mut observations)=(0.0f32,0.0f32,0u16);
            for dz in -radius..=radius { for dy in -radius..=radius { for dx in -radius..=radius {
                if let Some(v)=self.voxels.get(&(gx+dx,gy+dy,gz+dz)) {
                    if v.weight>=1.0 {
                        let distance=(dx*dx+dy*dy+dz*dz) as f32;
                        let spatial_weight=1.0/(1.0+distance);
                        let w=v.weight.min(8.0)*spatial_weight;
                        weighted_sum+=v.tsdf*w; total_weight+=w;
                        observations=observations.max(v.observations);
                    }
                }
            }}}
            if total_weight<=0.0 {None} else {Some(Voxel{tsdf:weighted_sum/total_weight,weight:total_weight,observations,last_frame:self.frames})}
        };
        let mut origins=std::collections::HashSet::new();
        for &(x,y,z) in self.voxels.keys() {
            origins.insert((x.div_euclid(step)*step,y.div_euclid(step)*step,z.div_euclid(step)*step));
        }
        let mut candidates=Vec::new();
        for (x,y,z) in origins {
            if corners.iter().all(|&(dx,dy,dz)|sample_corner(x+dx,y+dy,z+dz).is_some()) {
                candidates.push((x,y,z));
            }
        }
        candidates.sort_unstable_by_key(|&(x,y,z)|(z.div_euclid(16),y.div_euclid(16),x.div_euclid(16),z,y,x));
        if candidates.is_empty(){return Vec::new();}
        let start=rotation%candidates.len();
        let mut out=Vec::new();let mut values=[Voxel::default();8];let mut positions=[[0.0f32;3];8];
        for offset in 0..candidates.len(){
            if out.len()/9>=max_triangles{break;}
            let(x,y,z)=candidates[(start+offset)%candidates.len()];
            let mut valid=true;
            for i in 0..8{let(dx,dy,dz)=corners[i];if let Some(v)=sample_corner(x+dx,y+dy,z+dz){values[i]=v;}else{valid=false;break;}positions[i]=[(x+dx)as f32*self.voxel_size+self.voxel_size*0.5,(y+dy)as f32*self.voxel_size+self.voxel_size*0.5,(z+dz)as f32*self.voxel_size+self.voxel_size*0.5];}
            if !valid {continue;}
            for tet in tetrahedra{
                if out.len()/9>=max_triangles{break;}
                let mut inside=[0usize;4];let mut outside=[0usize;4];let(mut ni,mut no)=(0,0);
                for &idx in &tet{if values[idx].tsdf<0.0{inside[ni]=idx;ni+=1;}else{outside[no]=idx;no+=1;}}
                if ni==0||ni==4{continue;}
                let interp=|a:usize,b:usize|->[f32;3]{let va=values[a].tsdf;let vb=values[b].tsdf;let d=va-vb;let t=if d.abs()<1e-6{0.5}else{(va/d).clamp(0.0,1.0)};[positions[a][0]+(positions[b][0]-positions[a][0])*t,positions[a][1]+(positions[b][1]-positions[a][1])*t,positions[a][2]+(positions[b][2]-positions[a][2])*t]};
                let mut tri=|a:[f32;3],b:[f32;3],c:[f32;3]|{if out.len()/9<max_triangles{out.extend_from_slice(&a);out.extend_from_slice(&b);out.extend_from_slice(&c);}};
                if ni==1{tri(interp(inside[0],outside[0]),interp(inside[0],outside[1]),interp(inside[0],outside[2]));}
                else if ni==3{tri(interp(outside[0],inside[0]),interp(outside[0],inside[2]),interp(outside[0],inside[1]));}
                else{let a=interp(inside[0],outside[0]);let b=interp(inside[0],outside[1]);let c=interp(inside[1],outside[0]);let d=interp(inside[1],outside[1]);tri(a,b,c);tri(b,d,c);}
            }
        }
        out
    }

    // Exact available triangle count before the render cap.
    pub fn surface_mesh_available_triangles(&self) -> usize {
        let corners=[(0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1)];
        let tetrahedra=[[0usize,5,1,6],[0,1,2,6],[0,2,3,6],[0,3,7,6],[0,7,4,6],[0,4,5,6]];
        let mut total=0usize;let mut values=[Voxel::default();8];
        for &(x,y,z) in self.voxels.keys(){
            let mut complete=true;
            for i in 0..8{let(dx,dy,dz)=corners[i];if let Some(v)=self.voxels.get(&(x+dx,y+dy,z+dz)){values[i]=*v;if v.weight<1.0||v.observations<2{complete=false;}}else{complete=false;break;}}
            if !complete{continue;}
            for tet in tetrahedra{let mut inside=0;for &idx in &tet{if values[idx].tsdf<0.0{inside+=1;}}total+=match inside{0|4=>0,2=>2,_=>1};}
        }
        total
    }

    // Remove TSDF voxels only where repeated occupancy rays provide strong free-space evidence.
    // Occupancy uses a coarser grid; test each TSDF voxel center against that grid.
    pub fn prune_free_space_diagnostics(&mut self, occupancy: &OccupancyMap, min_misses: u16) -> Vec<u32> {
        if min_misses == 0 { return vec![0,0,0,0]; }
        let tsdf_size = self.voxel_size;
        let mut checked=0u32; let mut free_evidence=0u32; let mut occupied_veto=0u32; let mut removed=0u32;
        self.voxels.retain(|&(x,y,z), _| {
            checked+=1;
            let wx=(x as f32+0.5)*tsdf_size;
            let wy=(y as f32+0.5)*tsdf_size;
            let wz=(z as f32+0.5)*tsdf_size;
            let (free,occupied)=occupancy.free_space_status_nearby_internal(wx,wy,wz,min_misses);
            if free { free_evidence+=1; }
            if occupied { occupied_veto+=1; }
            let should_remove=free&&!occupied;
            if should_remove { removed+=1; }
            !should_remove
        });
        vec![checked,free_evidence,occupied_veto,removed]
    }

    pub fn prune_free_space(&mut self, occupancy: &OccupancyMap, min_misses: u16) -> u32 {
        self.prune_free_space_diagnostics(occupancy,min_misses)[3]
    }

    pub fn voxel_count(&self) -> usize { self.voxels.len() }
    pub fn frame_count(&self) -> u32 { self.frames }
    pub fn clear(&mut self) { self.voxels.clear(); self.frames = 0; }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn integrates_front_facing_plane() {
        let mut v = TsdfVolume { voxel_size: 0.025, truncation: 0.075, voxels: HashMap::new(), frames: 0 };
        let depth = vec![1.0f32; 16*12];
        let pose = [1.,0.,0.,0., 0.,1.,0.,0., 0.,0.,1.,0., 0.,0.,0.,1.];
        let n = v.integrate_depth_frame(&depth,16,12,20.,20.,7.5,5.5,&pose,1).unwrap();
        assert!(n > 0);
        assert!(v.voxel_count() > 0);
        assert_eq!(v.frame_count(),1);
        assert!(!v.surface_points(10000).is_empty());
    }

    #[test]
    fn extracts_triangle_mesh_from_dense_front_facing_plane() {
        let mut v = TsdfVolume { voxel_size: 0.02, truncation: 0.06, voxels: HashMap::new(), frames: 0 };
        let width = 160usize;
        let height = 90usize;
        let depth = vec![1.0f32; width * height];
        let pose = [1.,0.,0.,0., 0.,1.,0.,0., 0.,0.,1.,0., 0.,0.,0.,1.];
        let updates = v.integrate_depth_frame(
            &depth, width as u32, height as u32,
            138.0, 138.0, (width as f32 - 1.0) * 0.5, (height as f32 - 1.0) * 0.5,
            &pose, 1
        ).unwrap();
        let first_mesh = v.surface_mesh(120000);
        assert!(updates > 0);
        assert!(first_mesh.is_empty(), "one depth frame must not create a final mesh");
        v.integrate_depth_frame(
            &depth, width as u32, height as u32,
            138.0, 138.0, (width as f32 - 1.0) * 0.5, (height as f32 - 1.0) * 0.5,
            &pose, 1
        ).unwrap();
        let mesh = v.surface_mesh(120000);
        assert!(!mesh.is_empty(), "two consistent frames should produce triangles, got {} voxels", v.voxel_count());
        let coarse = v.surface_mesh_coarse(30000, 0);
        assert!(!coarse.is_empty(), "coarse neighborhood extraction should recover the confirmed plane");
        assert_eq!(coarse.len() % 9, 0, "coarse mesh must contain complete xyz triangles");
        assert_eq!(mesh.len() % 9, 0, "mesh must contain complete xyz triangles");
        let spatial_a = v.surface_mesh_spatial(120000);
        let spatial_b = v.surface_mesh_spatial(120000);
        assert!(!spatial_a.is_empty(), "spatial extraction should return the confirmed plane");
        assert_eq!(spatial_a, spatial_b, "spatial extraction must be deterministic");
        assert_eq!(spatial_a.len() % 9, 0, "spatial mesh must contain complete triangles");
        let rotating_a=v.surface_mesh_spatial_rotating(20,0);
        let rotating_b=v.surface_mesh_spatial_rotating(20,17);
        assert_eq!(rotating_a.len(),20*9,"rotating extraction must respect the triangle budget");
        assert_ne!(rotating_a,rotating_b,"different offsets should expose different spatial subsets under a cap");
        assert!(v.surface_mesh_spatial(0).is_empty(), "zero budget must return an empty mesh");
    }
    // wasm-bindgen's JsValue error construction is only executable in a JS/WASM runtime.
    // Invalid-input error paths are therefore covered by the browser WASM smoke test.
}

#[derive(Clone, Copy, Default)]
struct OccupancyVoxel { log_odds: f32, hits: u16, misses: u16, last_free_frame: u32, last_hit_frame: u32 }

#[wasm_bindgen]
pub struct OccupancyMap {
    voxel_size: f32,
    cells: HashMap<(i32,i32,i32), OccupancyVoxel>,
    frames: u32,
}

#[wasm_bindgen]
impl OccupancyMap {
    #[wasm_bindgen(constructor)]
    pub fn new(voxel_size: f32) -> Result<OccupancyMap, JsValue> {
        if !voxel_size.is_finite() || voxel_size < 0.01 || voxel_size > 0.25 {
            return Err(JsValue::from_str("voxel_size moet tussen 0,01 en 0,25 meter liggen"));
        }
        Ok(Self { voxel_size, cells: HashMap::new(), frames: 0 })
    }

    // Sparse ray-based occupancy: traversed cells are free; measured endpoints are occupied.
    pub fn integrate_depth_frame(
        &mut self, depth: &[f32], width: u32, height: u32,
        fx: f32, fy: f32, cx: f32, cy: f32, c2w: &[f32], stride: u32
    ) -> Result<u32, JsValue> {
        let w=width as usize; let h=height as usize;
        if w==0 || h==0 || depth.len()!=w*h || c2w.len()!=16 ||
           !fx.is_finite() || !fy.is_finite() || fx<=0.0 || fy<=0.0 || stride==0 ||
           c2w.iter().any(|v| !v.is_finite()) {
            return Err(JsValue::from_str("Ongeldige occupancy-invoer"));
        }
        let s=self.voxel_size; let mut updates=0u32; let frame_id=self.frames+1;
        for v in (0..h).step_by(stride as usize) {
            for u in (0..w).step_by(stride as usize) {
                let z=depth[v*w+u];
                if !z.is_finite() || z<0.2 || z>8.0 { continue; }
                let rx=(u as f32-cx)/fx; let ry=(v as f32-cy)/fy;
                let len=(rx*rx+ry*ry+1.0).sqrt();
                // Do not mark the final truncation band as free; the endpoint is occupied.
                let free_end=(z-0.06).max(0.10);
                let mut t=0.10f32;
                while t<free_end {
                    let x=rx*t; let y=ry*t;
                    let wx=c2w[0]*x+c2w[1]*y+c2w[2]*t+c2w[3];
                    let wy=c2w[4]*x+c2w[5]*y+c2w[6]*t+c2w[7];
                    let wz=c2w[8]*x+c2w[9]*y+c2w[10]*t+c2w[11];
                    let key=((wx/s).floor() as i32,(wy/s).floor() as i32,(wz/s).floor() as i32);
                    let cell=self.cells.entry(key).or_default();
                    if cell.last_free_frame != frame_id && cell.last_hit_frame != frame_id {
                        cell.log_odds=(cell.log_odds-0.20).max(-2.2);
                        cell.misses=cell.misses.saturating_add(1);
                        cell.last_free_frame=frame_id;
                        updates+=1;
                    }
                    t+=s*0.8/len;
                }
                let x=rx*z; let y=ry*z;
                let wx=c2w[0]*x+c2w[1]*y+c2w[2]*z+c2w[3];
                let wy=c2w[4]*x+c2w[5]*y+c2w[6]*z+c2w[7];
                let wz=c2w[8]*x+c2w[9]*y+c2w[10]*z+c2w[11];
                let key=((wx/s).floor() as i32,(wy/s).floor() as i32,(wz/s).floor() as i32);
                let cell=self.cells.entry(key).or_default();
                if cell.last_hit_frame != frame_id {
                    // A measured surface wins over any free-ray vote for this cell in the same frame.
                    if cell.last_free_frame == frame_id {
                        cell.log_odds=(cell.log_odds+0.20).min(2.2);
                        cell.misses=cell.misses.saturating_sub(1);
                    }
                    cell.log_odds=(cell.log_odds+0.35).min(2.2);
                    cell.hits=cell.hits.saturating_add(1);
                    cell.last_hit_frame=frame_id;
                    updates+=1;
                }
            }
        }
        self.frames+=1;
        Ok(updates)
    }

    // True only when this exact 2cm world-space cell has repeated, predominantly free evidence.
    pub fn is_confirmed_free(&self, x: f32, y: f32, z: f32, min_misses: u16) -> bool {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() || min_misses == 0 { return false; }
        let s=self.voxel_size;
        let key=((x/s).floor() as i32,(y/s).floor() as i32,(z/s).floor() as i32);
        self.cells.get(&key).map(|cell| cell.log_odds <= -1.40 && cell.misses >= min_misses && cell.misses >= cell.hits.saturating_mul(3).saturating_add(min_misses)).unwrap_or(false)
    }

    // Strong occupied evidence anywhere in the neighborhood vetoes the free-space result.
    pub fn is_confirmed_free_nearby(&self, x: f32, y: f32, z: f32, min_misses: u16) -> bool {
        let (free,occupied)=self.free_space_status_nearby_internal(x,y,z,min_misses);
        free && !occupied
    }

    pub fn stats(&self) -> Vec<u32> {
        let mut free=0u32; let mut occupied=0u32; let mut uncertain=0u32;
        for cell in self.cells.values() {
            if cell.log_odds>=1.40 && cell.hits>0 { occupied+=1; }
            else if cell.log_odds <= -1.00 && cell.misses>0 { free+=1; }
            else { uncertain+=1; }
        }
        vec![self.cells.len() as u32,free,occupied,uncertain,self.frames]
    }
    pub fn clear(&mut self) { self.cells.clear(); self.frames=0; }
}

impl OccupancyMap {
    fn free_space_status_nearby_internal(&self, x: f32, y: f32, z: f32, min_misses: u16) -> (bool,bool) {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() || min_misses == 0 { return (false,false); }
        let s=self.voxel_size;
        let ix=(x/s).floor() as i32; let iy=(y/s).floor() as i32; let iz=(z/s).floor() as i32;
        let mut found_free=false; let mut found_occupied=false;
        for dx in -1..=1 { for dy in -1..=1 { for dz in -1..=1 {
            if let Some(cell)=self.cells.get(&(ix+dx,iy+dy,iz+dz)) {
                if cell.log_odds >= 0.0 && cell.hits >= 2 { found_occupied=true; }
                if cell.log_odds <= -1.40 && cell.misses >= min_misses &&
                   cell.misses >= cell.hits.saturating_mul(3).saturating_add(min_misses) {
                    found_free=true;
                }
            }
        }}}
        (found_free,found_occupied)
    }
}

#[cfg(test)]
mod tsdf_pruning_tests {
    use super::*;
    #[test]
    fn tsdf_weight_counts_one_balanced_vote_per_voxel_per_frame() {
        let mut tsdf = TsdfVolume::new(0.02, 0.06).unwrap();
        let depth = vec![1.0f32, 1.0];
        let pose = [1.,0.,0.,0., 0.,1.,0.,0., 0.,0.,1.,0., 0.,0.,0.,1.];
        tsdf.integrate_depth_frame(&depth, 2, 1, 1000., 1000., 0.5, 0., &pose, 1).unwrap();
        assert!(!tsdf.voxels.is_empty());
        assert!(tsdf.voxels.values().all(|v| v.weight <= 1.0 && v.observations == 1),
            "overlapping pixel rays must contribute only one persistent vote per voxel in a frame");
        tsdf.integrate_depth_frame(&depth, 2, 1, 1000., 1000., 0.5, 0., &pose, 1).unwrap();
        assert!(tsdf.voxels.values().all(|v| v.weight <= 2.0 && v.observations == 2),
            "a second frame should add exactly one more vote to voxels seen in both frames");
    }

    #[test]
    fn neighborhood_free_evidence_tolerates_adjacent_cell_but_occupied_neighbor_vetoes() {
        let mut occupancy = OccupancyMap { voxel_size: 0.02, cells: HashMap::new(), frames: 8 };
        occupancy.cells.insert((1,0,0), OccupancyVoxel { log_odds: -1.6, hits: 0, misses: 8, last_free_frame: 8, last_hit_frame: 0 });
        assert!(occupancy.is_confirmed_free_nearby(0.001,0.001,0.001,6));
        occupancy.cells.insert((0,0,0), OccupancyVoxel { log_odds: 2.0, hits: 2, misses: 0, last_free_frame: 0, last_hit_frame: 8 });
        assert!(!occupancy.is_confirmed_free_nearby(0.001,0.001,0.001,6));
    }
    #[test]
    fn prunes_only_repeatedly_observed_free_space() {
        let mut tsdf = TsdfVolume { voxel_size: 0.02, truncation: 0.06, voxels: HashMap::new(), frames: 0 };
        tsdf.voxels.insert((0,0,0), Voxel { tsdf: 0.0, weight: 3.0, observations: 3, last_frame: 3 });
        tsdf.voxels.insert((4,0,0), Voxel { tsdf: 0.0, weight: 3.0, observations: 3, last_frame: 3 });
        tsdf.voxels.insert((8,0,0), Voxel { tsdf: 0.0, weight: 3.0, observations: 3, last_frame: 3 });
        let mut occupancy = OccupancyMap { voxel_size: 0.02, cells: HashMap::new(), frames: 6 };
        occupancy.cells.insert((0,0,0), OccupancyVoxel { log_odds: -1.6, hits: 0, misses: 8, last_free_frame: 8, last_hit_frame: 0 });
        occupancy.cells.insert((4,0,0), OccupancyVoxel { log_odds: 2.0, hits: 8, misses: 0, last_free_frame: 0, last_hit_frame: 8 });
        occupancy.cells.insert((8,0,0), OccupancyVoxel { log_odds: -1.6, hits: 2, misses: 8, last_free_frame: 8, last_hit_frame: 2 });
        let diagnostics = tsdf.prune_free_space_diagnostics(&occupancy, 6);
        assert_eq!(diagnostics, vec![3,1,1,1], "expected 3 checked, 1 free candidate, 1 occupied veto and 1 removal");
        let removed = diagnostics[3];
        assert_eq!(removed, 1);
        assert!(!tsdf.voxels.contains_key(&(0,0,0)));
        assert!(tsdf.voxels.contains_key(&(4,0,0)), "occupied cells must be preserved");
        assert!(tsdf.voxels.contains_key(&(8,0,0)), "mixed evidence must be preserved");
    }
}


#[cfg(test)]
mod occupancy_tests {
    use super::*;
    #[test]
    fn ray_marks_free_space_and_surface_occupied() {
        let mut map=OccupancyMap::new(0.05).unwrap();
        let depth=vec![1.0f32; 1];
        let pose=[1.,0.,0.,0., 0.,1.,0.,0., 0.,0.,1.,0., 0.,0.,0.,1.];
        let mut n=0;
        for _ in 0..5 {
            n += map.integrate_depth_frame(&depth,1,1,10.,10.,0.,0.,&pose,1).unwrap();
        }
        let s=map.stats();
        assert!(n>0); assert!(s[0]>0); assert!(s[1]>0); assert!(s[2]>0); assert_eq!(s[4],5);
        for cell in map.cells.values() {
            assert!(cell.misses <= map.frames as u16, "free evidence must be counted at most once per frame");
            assert!(cell.hits <= map.frames as u16, "surface evidence must be counted at most once per frame");
        }
    }
}
