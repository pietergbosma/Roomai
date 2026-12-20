use std::collections::HashMap;
use wasm_bindgen::prelude::*;

#[derive(Clone, Copy, Default)]
struct Voxel { tsdf: f32, weight: f32 }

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

    pub fn voxel_count(&self) -> usize { self.voxels.len() }
    pub fn frame_count(&self) -> u32 { self.frames }
    pub fn clear(&mut self) { self.voxels.clear(); self.frames = 0; }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn integrates_front_facing_plane() {
        let mut v = TsdfVolume::new(0.025, 0.075).unwrap();
        let depth = vec![1.0f32; 16*12];
        let pose = [1.,0.,0.,0., 0.,1.,0.,0., 0.,0.,1.,0., 0.,0.,0.,1.];
        let n = v.integrate_depth_frame(&depth,16,12,20.,20.,7.5,5.5,&pose,1).unwrap();
        assert!(n > 0);
        assert!(v.voxel_count() > 0);
        assert_eq!(v.frame_count(),1);
        assert!(!v.surface_points(10000).is_empty());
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
                    cell.log_odds=(cell.log_odds-0.35).max(-4.0);
                    cell.misses=cell.misses.saturating_add(1); updates+=1;
                    t+=s*0.8;
                }
                let x=rx*z; let y=ry*z;
                let wx=c2w[0]*x+c2w[1]*y+c2w[2]*z+c2w[3];
                let wy=c2w[4]*x+c2w[5]*y+c2w[6]*z+c2w[7];
                let wz=c2w[8]*x+c2w[9]*y+c2w[10]*z+c2w[11];
                let key=((wx/s).floor() as i32,(wy/s).floor() as i32,(wz/s).floor() as i32);
                let cell=self.cells.entry(key).or_default();
                cell.log_odds=(cell.log_odds+0.85).min(4.0);
                cell.hits=cell.hits.saturating_add(1); updates+=1;
                let _=len;
            }
        }
        self.frames+=1;
        Ok(updates)
    }

    pub fn stats(&self) -> Vec<u32> {
        let mut free=0u32; let mut occupied=0u32; let mut uncertain=0u32;
        for cell in self.cells.values() {
            if cell.log_odds>0.85 && cell.hits>0 { occupied+=1; }
            else if cell.log_odds < -0.85 && cell.misses>0 { free+=1; }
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
        for _ in 0..3 {
            n += map.integrate_depth_frame(&depth,1,1,10.,10.,0.,0.,&pose,1).unwrap();
        }
        let s=map.stats();
        assert!(n>0); assert!(s[0]>0); assert!(s[1]>0); assert!(s[2]>0); assert_eq!(s[4],3);
    }
}
