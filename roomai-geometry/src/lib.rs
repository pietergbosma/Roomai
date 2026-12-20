use std::collections::HashMap;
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
        let mut updates = 0u32;
        let frame_id = self.frames + 1;
        let step = self.voxel_size;
        let mu = self.truncation;
        for v in (0..h).step_by(stride as usize) {
            for u in (0..w).step_by(stride as usize) {
                let z = depth[v*w+u];
                if !z.is_finite() || z < 0.15 || z > 12.0 { continue; }
                let rx = (u as f32 - cx) / fx;
                let ry = (v as f32 - cy) / fy;
                let ray_len = (rx*rx + ry*ry + 1.0).sqrt();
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
                    let voxel = self.voxels.entry(key).or_default();
                    if voxel.last_frame != frame_id {
                        voxel.last_frame = frame_id;
                        voxel.observations = voxel.observations.saturating_add(1);
                    }
                    let new_weight = (voxel.weight + 1.0).min(64.0);
                    voxel.tsdf = (voxel.tsdf*voxel.weight + sdf) / (voxel.weight + 1.0);
                    voxel.weight = new_weight;
                    updates += 1;
                    t += step;
                }
                let _ = ray_len;
            }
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


    // Spatially unbiased capped extraction. A stable 64-bit coordinate hash
    // shuffles eligible cells across the whole observed volume before applying
    // the triangle budget, avoiding the old z/y/x prefix bias.
    pub fn surface_mesh_spatial(&self, max_triangles: usize) -> Vec<f32> {
        if max_triangles == 0 { return Vec::new(); }
        let corners = [(0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1)];
        let tetrahedra = [[0usize,5,1,6],[0,1,2,6],[0,2,3,6],[0,3,7,6],[0,7,4,6],[0,4,5,6]];
        let mut candidates: Vec<((i32,i32,i32),u64)> = Vec::new();
        for &(x,y,z) in self.voxels.keys() {
            let mut valid = true;
            for &(dx,dy,dz) in &corners {
                match self.voxels.get(&(x+dx,y+dy,z+dz)) {
                    Some(v) if v.weight >= 1.0 && v.observations >= 2 => {},
                    _ => { valid=false; break; }
                }
            }
            if valid {
                let mut h = (x as u32 as u64) ^ 0x9E3779B97F4A7C15;
                h = h.wrapping_add((y as u32 as u64).wrapping_mul(0xBF58476D1CE4E5B9));
                h ^= (z as u32 as u64).wrapping_mul(0x94D049BB133111EB);
                h = (h ^ (h >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
                h = (h ^ (h >> 27)).wrapping_mul(0x94D049BB133111EB);
                h ^= h >> 31;
                candidates.push(((x,y,z),h));
            }
        }
        candidates.sort_unstable_by(|a,b| a.1.cmp(&b.1).then_with(|| a.0.cmp(&b.0)));
        let mut out = Vec::new();
        let mut values = [Voxel::default();8];
        let mut positions = [[0.0f32;3];8];
        for ((x,y,z),_) in candidates {
            if out.len()/9 >= max_triangles { break; }
            for i in 0..8 {
                let (dx,dy,dz)=corners[i];
                values[i]=self.voxels[&(x+dx,y+dy,z+dz)];
                positions[i]=[(x+dx) as f32*self.voxel_size+self.voxel_size*0.5,
                              (y+dy) as f32*self.voxel_size+self.voxel_size*0.5,
                              (z+dz) as f32*self.voxel_size+self.voxel_size*0.5];
            }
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
        assert_eq!(mesh.len() % 9, 0, "mesh must contain complete xyz triangles");
        let spatial_a = v.surface_mesh_spatial(120000);
        let spatial_b = v.surface_mesh_spatial(120000);
        assert!(!spatial_a.is_empty(), "spatial extraction should return the confirmed plane");
        assert_eq!(spatial_a, spatial_b, "spatial extraction must be deterministic");
        assert_eq!(spatial_a.len() % 9, 0, "spatial mesh must contain complete triangles");
        assert!(v.surface_mesh_spatial(0).is_empty(), "zero budget must return an empty mesh");
    }
    // wasm-bindgen's JsValue error construction is only executable in a JS/WASM runtime.
    // Invalid-input error paths are therefore covered by the browser WASM smoke test.
}

#[derive(Clone, Copy, Default)]
struct OccupancyVoxel { log_odds: f32, hits: u16, misses: u16 }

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
        let s=self.voxel_size; let mut updates=0u32;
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
                    cell.log_odds=(cell.log_odds-0.20).max(-2.2);
                    cell.misses=cell.misses.saturating_add(1); updates+=1;
                    t+=s*0.8/len;
                }
                let x=rx*z; let y=ry*z;
                let wx=c2w[0]*x+c2w[1]*y+c2w[2]*z+c2w[3];
                let wy=c2w[4]*x+c2w[5]*y+c2w[6]*z+c2w[7];
                let wz=c2w[8]*x+c2w[9]*y+c2w[10]*z+c2w[11];
                let key=((wx/s).floor() as i32,(wy/s).floor() as i32,(wz/s).floor() as i32);
                let cell=self.cells.entry(key).or_default();
                cell.log_odds=(cell.log_odds+0.35).min(2.2);
                cell.hits=cell.hits.saturating_add(1); updates+=1;
            }
        }
        self.frames+=1;
        Ok(updates)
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
    }
}
