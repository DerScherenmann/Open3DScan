//! Presets never include scene bindings, reports, per-region masks or selections.
use super::*;
use serde_json::{Value, json};

fn resolution(mode: ResolutionMode) -> Value {
    match mode {
        ResolutionMode::Fixed { voxel_mm } => json!({"voxel_mm":voxel_mm}),
        ResolutionMode::Adaptive { min_mm, max_mm } => json!({"min_mm":min_mm,"max_mm":max_mm}),
    }
}
fn number(v: &Value, min: f32, max: f32) -> Option<f32> {
    let x = v.as_f64()? as f32;
    (min..=max).contains(&x).then_some(x)
}
fn parse_resolution(v: &Value) -> Option<ResolutionMode> {
    let voxel = |key: &str| number(&v[key], MIN_VOXEL_MM, MAX_VOXEL_MM);
    match v.as_object()?.len() {
        1 => Some(ResolutionMode::Fixed {
            voxel_mm: voxel("voxel_mm")?,
        }),
        2 => {
            let min_mm = voxel("min_mm")?;
            let max_mm = voxel("max_mm")?;
            (scan_api::AdaptiveRange { min_mm, max_mm })
                .validate()
                .ok()?;
            Some(ResolutionMode::Adaptive { min_mm, max_mm })
        }
        _ => None,
    }
}
impl MeshPanel {
    pub(crate) fn parameters(&self, tool: Tool) -> Value {
        let gap = match self.gap_mode {
            GapMode::Profile => "profile",
            GapMode::Off => "off",
            GapMode::Small => "small",
        };
        match tool {
            Tool::SmoothFusion => {
                let r = self.smoothing.recipe;
                json!({"flat":r.flat,"round":r.round,"edge":r.edge,"detail":r.detail,"anchor":r.anchor,"limit_mm":r.limit_mm})
            }
            Tool::SolidCopy => {
                let s = &self.solid_copy;
                json!({"grid":s.grid,"base":s.base,"trim":s.trim,"keep":s.keep,"gap":s.gap,
                    "floor":s.floor,"preserve":s.preserve,"pca":s.pca,"end_arc":s.end_arc})
            }
            Tool::Generate => {
                json!({"resolution":resolution(self.resolution_mode),"gap":gap,"gap_mm":self.gap_mm,
                "solid":self.watertight,"main_only":self.main_only,"goals":std::array::from_fn::<_,8,_>(|i|self.goals.get(i)),
                "method":match self.method {ReconstructionMethod::SurfaceNets=>"surface_nets",ReconstructionMethod::DualContouring=>"dual_contouring"},
                "topology":match self.topology {MeshOutputTopology::Triangles=>"triangles",MeshOutputTopology::Quads=>"quads"}})
            }
            Tool::Smooth => {
                json!({"iterations":self.smooth_iterations,"lambda":self.smooth_lambda})
            }
            Tool::Fill => {
                json!({"max_perimeter_mm":self.max_hole_perimeter_mm,"curvature_continuous":self.curvature_continuous})
            }
            Tool::Decimate => {
                json!({"keep_ratio":self.decimate_keep_ratio,"preserve_sharp_edges":self.preserve_sharp_edges})
            }
            Tool::Reconstruct => {
                json!({"resolution":resolution(self.resolution_mode),"watertight":self.watertight,"poisson_depth":self.poisson_depth})
            }
            Tool::Precision => {
                let [strength, sigma, limit_mm, import_mm] = self.precision.settings();
                json!({"gap":gap,"gap_mm":self.gap_mm,"strength":strength,"sigma":sigma,"limit_mm":limit_mm,"import_mm":import_mm})
            }
            Tool::Features => {
                let [plane_strength, cylinder_strength, limit_mm, import_mm] =
                    self.features.settings();
                json!({"gap":gap,"gap_mm":self.gap_mm,"plane_strength":plane_strength,"cylinder_strength":cylinder_strength,"limit_mm":limit_mm,"import_mm":import_mm})
            }
            _ => json!({}),
        }
    }
    pub(crate) fn restore(&mut self, tool: Tool, v: &Value) -> bool {
        self.restore_checked(tool, v).is_some()
    }
    fn restore_checked(&mut self, tool: Tool, v: &Value) -> Option<()> {
        let fields = v.as_object()?;
        let expected = self.parameters(tool);
        let legacy = tool == Tool::Generate && !fields.contains_key("solid");
        let all_parts = tool == Tool::Generate && !fields.contains_key("main_only");
        if fields.len() + usize::from(legacy) + usize::from(all_parts) != expected.as_object()?.len()
            || fields.keys().any(|key| expected.get(key).is_none())
        {
            return None;
        }
        let num = |key: &str, lo, hi| number(&v[key], lo, hi);
        let integer = |key: &str, range: std::ops::RangeInclusive<u32>| {
            let n = u32::try_from(v[key].as_u64()?).ok()?;
            range.contains(&n).then_some(n)
        };
        let gap = || {
            Some((
                match v["gap"].as_str()? {
                    "profile" => GapMode::Profile,
                    "off" => GapMode::Off,
                    "small" => GapMode::Small,
                    _ => return None,
                },
                num("gap_mm", 0.5, 50.)?,
            ))
        };
        // Evaluate each complete RHS before updating any of the draft fields.
        match tool {
            Tool::SmoothFusion => {
                self.smoothing.recipe = scan_api::FusionRecipe {
                    flat: num("flat", 0., 1.)?, round: num("round", 0., 1.)?,
                    edge: num("edge", 0., 1.)?, detail: num("detail", 0., 1.)?,
                    anchor: num("anchor", 0., 1.)?, limit_mm: num("limit_mm", 0.001, 1.)?,
                };
            }
            Tool::SolidCopy => {
                let copy = solid_copy::Editor {
                    grid: num("grid", 0.2, 1.5)?, base: num("base", 0., 10.)?,
                    trim: num("trim", 0., 20.)?, keep: num("keep", 0.2, 1.)?,
                    gap: num("gap", 0., 15.)?, floor: v["floor"].as_bool()?,
                    preserve: v["preserve"].as_bool()?, pca: v["pca"].as_bool()?,
                    end_arc: v["end_arc"].as_bool()?,
                };
                if !copy.valid() { return None; }
                self.solid_copy = copy;
            }
            Tool::Generate => {
                let solid = if legacy { false } else { v["solid"].as_bool()? };
                let main_only = if all_parts { false } else { v["main_only"].as_bool()? };
                let mut goals = MeshGoals::default();
                let axes = v["goals"].as_array()?;
                if axes.len() != 8 {
                    return None;
                }
                for (i, x) in axes.iter().enumerate() {
                    goals.set(i, number(x, 0., 1.)?);
                }
                let method = match v["method"].as_str()? {
                    "surface_nets" => ReconstructionMethod::SurfaceNets,
                    "dual_contouring" => ReconstructionMethod::DualContouring,
                    _ => return None,
                };
                let topology = match v["topology"].as_str()? {
                    "triangles" => MeshOutputTopology::Triangles,
                    "quads" => MeshOutputTopology::Quads,
                    _ => return None,
                };
                (self.resolution_mode, (self.gap_mode, self.gap_mm)) =
                    (parse_resolution(&v["resolution"])?, gap()?);
                self.goals = goals;
                self.watertight = solid;
                self.main_only = main_only;
                self.method = method;
                self.topology = topology;
            }
            Tool::Smooth => {
                (self.smooth_iterations, self.smooth_lambda) =
                    (integer("iterations", 0..=30)?, num("lambda", 0.1, 0.8)?)
            }
            Tool::Fill => {
                (self.max_hole_perimeter_mm, self.curvature_continuous) = (
                    num("max_perimeter_mm", 2., 200.)?,
                    v["curvature_continuous"].as_bool()?,
                )
            }
            Tool::Decimate => {
                (self.decimate_keep_ratio, self.preserve_sharp_edges) = (
                    num("keep_ratio", 0.01, 1.)?,
                    v["preserve_sharp_edges"].as_bool()?,
                )
            }
            Tool::Reconstruct => {
                (self.resolution_mode, self.watertight, self.poisson_depth) = (
                    parse_resolution(&v["resolution"])?,
                    v["watertight"].as_bool()?,
                    integer("poisson_depth", 6..=11)?,
                )
            }
            Tool::Precision => {
                let values = [
                    num("strength", 0., 1.)?,
                    num("sigma", 0., 6.)?,
                    num("limit_mm", 0.001, 0.5)?,
                    num("import_mm", 0.2, 2.)?,
                ];
                (self.gap_mode, self.gap_mm) = gap()?;
                self.precision.set_settings(values);
            }
            Tool::Features => {
                let values = [
                    num("plane_strength", 0., 1.)?,
                    num("cylinder_strength", 0., 1.)?,
                    num("limit_mm", 0.001, 0.1)?,
                    num("import_mm", 0.2, 2.)?,
                ];
                (self.gap_mode, self.gap_mm) = gap()?;
                self.features.set_settings(values);
            }
            Tool::Variants | Tool::Deviation => {}
            _ => return None,
        }
        Some(())
    }
}
