//! Bounded primitive archive DTOs; independent of API and geometry crates.
#[cfg(test)]
#[path = "variant_codec_tests.rs"]
pub(crate) mod tests;
use sha2::{Digest, Sha256};
use std::io::{self, Read};
fn bad() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, "invalid archive detail codec")
}
trait Wire: Sized {
    fn put(&self, out: &mut Vec<u8>);
    fn get(r: &mut &[u8]) -> io::Result<Self>;
}
macro_rules! integer {
    ($t:ty) => {
        impl Wire for $t {
            fn put(&self, o: &mut Vec<u8>) {
                o.extend_from_slice(&self.to_le_bytes());
            }
            fn get(r: &mut &[u8]) -> io::Result<Self> {
                let mut b = [0; std::mem::size_of::<Self>()];
                r.read_exact(&mut b)?;
                Ok(Self::from_le_bytes(b))
            }
        }
    };
}
integer!(u8);
integer!(u16);
integer!(u32);
integer!(u64);
impl Wire for f32 {
    fn put(&self, o: &mut Vec<u8>) {
        self.to_bits().put(o);
    }
    fn get(r: &mut &[u8]) -> io::Result<Self> {
        let x = Self::from_bits(u32::get(r)?);
        if x.is_finite() && x >= 0.0 {
            Ok(x)
        } else {
            Err(bad())
        }
    }
}
impl Wire for bool {
    fn put(&self, o: &mut Vec<u8>) {
        u8::from(*self).put(o);
    }
    fn get(r: &mut &[u8]) -> io::Result<Self> {
        match u8::get(r)? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(bad()),
        }
    }
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Choice(pub u8);
impl Wire for Choice {
    fn put(&self, o: &mut Vec<u8>) {
        self.0.put(o);
    }
    fn get(r: &mut &[u8]) -> io::Result<Self> {
        let v = u8::get(r)?;
        if v <= 1 { Ok(Self(v)) } else { Err(bad()) }
    }
}
impl Wire for String {
    fn put(&self, o: &mut Vec<u8>) {
        (self.len() as u32).put(o);
        o.extend_from_slice(self.as_bytes());
    }
    fn get(r: &mut &[u8]) -> io::Result<Self> {
        let n = u32::get(r)? as usize;
        if n > 4096 || n > r.len() {
            return Err(bad());
        }
        let (b, tail) = r.split_at(n);
        *r = tail;
        String::from_utf8(b.to_vec()).map_err(|_| bad())
    }
}
impl<T: Wire> Wire for Option<T> {
    fn put(&self, o: &mut Vec<u8>) {
        self.is_some().put(o);
        if let Some(v) = self {
            v.put(o)
        }
    }
    fn get(r: &mut &[u8]) -> io::Result<Self> {
        if bool::get(r)? {
            Ok(Some(T::get(r)?))
        } else {
            Ok(None)
        }
    }
}
impl<T: Wire> Wire for Vec<T> {
    fn put(&self, o: &mut Vec<u8>) {
        (self.len() as u32).put(o);
        for v in self {
            v.put(o)
        }
    }
    fn get(r: &mut &[u8]) -> io::Result<Self> {
        let n = u32::get(r)? as usize;
        if n > 128 {
            return Err(bad());
        }
        (0..n).map(|_| T::get(r)).collect()
    }
}
/// Invalid rejected-candidate metrics retain exact bits under an explicit tag.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Diagnostic(pub u32);
impl Diagnostic {
    pub fn from_f32(x: f32) -> Self {
        Self(x.to_bits())
    }
    pub fn value(self) -> f32 {
        f32::from_bits(self.0)
    }
}
impl Wire for Diagnostic {
    fn put(&self, o: &mut Vec<u8>) {
        (!self.value().is_finite()).put(o);
        self.0.put(o);
    }
    fn get(r: &mut &[u8]) -> io::Result<Self> {
        let invalid = bool::get(r)?;
        let v = Self(u32::get(r)?);
        if invalid == !v.value().is_finite() && (invalid || v.value() >= 0.0) {
            Ok(v)
        } else {
            Err(bad())
        }
    }
}
macro_rules! dto { ($name:ident { $($f:ident:$t:ty),* $(,)? }) => {
 #[derive(Debug,Clone,PartialEq)] pub struct $name { $(pub $f:$t),* }
 impl Wire for $name {
  fn put(&self,o:&mut Vec<u8>){$(self.$f.put(o);)*}
  fn get(r:&mut &[u8])->io::Result<Self>{Ok(Self{$($f: <$t>::get(r)?),*})}
 }
}; }
dto!(Goals {
    edge_sharpness: f32,
    surface_smoothness: f32,
    burr_suppression: f32,
    detail_preservation: f32,
    dimensional_accuracy: f32,
    roundness: f32,
    contour_closing: f32,
    simplification: f32
});
dto!(Recipe {
    method: Choice,
    min_weight: f32,
    min_obs_frames: u16,
    smooth_iterations_flat: u32,
    smooth_iterations_round: u32,
    smooth_lambda: f32,
    round_strength: f32,
    edge_angle_deg: f32,
    sharpen_iterations: u32,
    sharpen_max_snap_mm: f32,
    spike_sigma: f32,
    spike_abs_mm: f32,
    spike_max_pull_mm: f32,
    artifact_residual: f32,
    hole_fill_max_perimeter_mm: f32,
    decimate_keep_ratio: f32
});
dto!(Repair {
    smooth_iterations_flat: u32,
    smooth_iterations_round: u32,
    smooth_lambda: f32,
    round_strength: f32,
    artifact_extra_iterations: u32,
    edge_angle_deg: f32,
    flat_tolerance_deg: f32,
    cluster_tolerance_deg: f32,
    artifact_residual: f32,
    artifact_view_diversity: f32,
    spike_sigma: f32,
    spike_abs_mm: f32,
    spike_max_pull_mm: f32,
    sharpen_iterations: u32,
    sharpen_max_snap_mm: f32,
    sharpen_snap_range_mm: f32
});
dto!(Attempt {
    stage: String,
    attempt: u64,
    accepted: bool,
    reason: String,
    vertices: u64,
    faces: u64,
    max_edge_mm: Diagnostic,
    max_aspect: Diagnostic,
    invalid: u64,
    degenerate: u64,
    parameter: f32
});
dto!(Report {
    requested_goals: Goals,
    requested_recipe: Option<Recipe>,
    effective_recipe: Option<Recipe>,
    safety_attempts: Vec<Attempt>,
    deviation_observed_count: u64,
    deviation_unknown_count: u64,
    source_name: String,
    used_retained_volume: bool,
    method: Choice,
    topology: Choice,
    voxel_mm: f32,
    vertex_count: u64,
    triangle_count: u64,
    quad_count: u64,
    flat_count: u64,
    round_count: u64,
    edge_count: u64,
    artifact_count: u64,
    spikes_suppressed: u64,
    holes_filled: u64,
    edge_dihedral_deg: f32,
    deviation_mean_mm: f32,
    deviation_rms_mm: f32,
    deviation_p95_mm: f32,
    deviation_max_mm: f32,
    decimated_to_ratio: f32
});
dto!(Parameters {
    goals: Goals,
    voxel_mm: f32,
    method: Choice,
    topology: Choice,
    requested: Recipe,
    effective: Recipe,
    requested_repair: Repair,
    applied_repair: Option<Repair>,
    repair_attempts: Vec<Repair>,
    safety_budget_mm: f32,
    deviation_policy: Choice
});
fn encode<T: Wire>(v: &T, magic: &[u8]) -> Vec<u8> {
    let mut o = magic.to_vec();
    v.put(&mut o);
    let hash = Sha256::digest(&o);
    o.extend_from_slice(&hash);
    o
}
fn decode<T: Wire>(b: &[u8], magic: &[u8]) -> io::Result<T> {
    if b.len() > 1024 * 1024 || b.len() < magic.len() + 32 || !b.starts_with(magic) {
        return Err(bad());
    }
    let (body, hash) = b.split_at(b.len() - 32);
    if Sha256::digest(body).as_slice() != hash {
        return Err(bad());
    }
    let mut r = &body[magic.len()..];
    let v = T::get(&mut r)?;
    if !r.is_empty() {
        return Err(bad());
    }
    Ok(v)
}
impl Goals {
    fn validate(&self) -> io::Result<()> {
        if [
            self.edge_sharpness,
            self.surface_smoothness,
            self.burr_suppression,
            self.detail_preservation,
            self.dimensional_accuracy,
            self.roundness,
            self.contour_closing,
            self.simplification,
        ]
        .iter()
        .any(|x| !(0.0..=1.0).contains(x))
        {
            Err(bad())
        } else {
            Ok(())
        }
    }
}
impl Recipe {
    fn validate(&self) -> io::Result<()> {
        if self.min_weight <= 0.0
            || self.min_obs_frames == 0
            || self.smooth_lambda > 1.0
            || self.round_strength > 1.0
            || self.edge_angle_deg > 180.0
            || self.artifact_residual > 1.0
            || self.decimate_keep_ratio <= 0.0
            || self.decimate_keep_ratio > 1.0
        {
            Err(bad())
        } else {
            Ok(())
        }
    }
}
impl Repair {
    fn validate(&self) -> io::Result<()> {
        if self.smooth_lambda > 1.0
            || self.round_strength > 1.0
            || self.edge_angle_deg > 180.0
            || self.flat_tolerance_deg > 180.0
            || self.cluster_tolerance_deg > 180.0
            || self.artifact_residual > 1.0
        {
            Err(bad())
        } else {
            Ok(())
        }
    }
}
impl Parameters {
    pub fn encode(&self) -> Vec<u8> {
        encode(self, b"RAPTVARPAR2")
    }
    pub fn decode(b: &[u8]) -> io::Result<Self> {
        let v: Self = decode(b, b"RAPTVARPAR2")?;
        v.goals.validate()?;
        v.requested.validate()?;
        v.effective.validate()?;
        v.requested_repair.validate()?;
        for p in v.applied_repair.iter().chain(v.repair_attempts.iter()) {
            p.validate()?
        }
        if v.applied_repair
            .as_ref()
            .is_some_and(|p| v.repair_attempts.last() != Some(p))
            || v.repair_attempts
                .first()
                .is_some_and(|p| p != &v.requested_repair)
            || v.repair_attempts.len() > 5
        {
            return Err(bad());
        }
        if v.voxel_mm <= 0.0 || v.safety_budget_mm <= 0.0 || v.deviation_policy.0 != 0 {
            return Err(bad());
        }
        Ok(v)
    }
}
impl Report {
    pub fn encode(&self) -> Vec<u8> {
        encode(self, b"RAPTVARRPT2")
    }
    pub fn decode(b: &[u8]) -> io::Result<Self> {
        let v: Self = decode(b, b"RAPTVARRPT2")?;
        v.requested_goals.validate()?;
        for p in v.requested_recipe.iter().chain(v.effective_recipe.iter()) {
            p.validate()?
        }
        if v.voxel_mm <= 0.0
            || v.edge_dihedral_deg > 180.0
            || v.decimated_to_ratio > 1.0
            || v.deviation_observed_count
                .checked_add(v.deviation_unknown_count)
                != Some(v.vertex_count)
        {
            return Err(bad());
        }
        for a in &v.safety_attempts {
            if a.accepted
                && (!a.max_edge_mm.value().is_finite()
                    || !a.max_aspect.value().is_finite()
                    || a.invalid > 0
                    || a.degenerate > 0)
            {
                return Err(bad());
            }
        }
        Ok(v)
    }
}
