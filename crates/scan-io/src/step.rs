//! AP214: a single MANIFOLD_SOLID_BREP, shared topology and exact planar
//! triangle faces. The backend must certify the shell before calling the writer.
use std::{
    collections::HashMap,
    io::{self, Write},
};

fn direction(a: [f64; 3]) -> io::Result<String> {
    let n = a.iter().map(|x| x * x).sum::<f64>().sqrt();
    if !(n.is_finite() && n > 0.) {
        return Err(io::Error::other("Invalid STEP direction"));
    }
    let [x, y, z] = a.map(|x| x / n);
    Ok(format!("DIRECTION('',({x:.16E},{y:.16E},{z:.16E}))"))
}

pub fn write_solid(mut w: impl Write, p: &[[f32; 3]], tris: &[[u32; 3]]) -> io::Result<()> {
    if tris.is_empty()
        || p.iter().flatten().any(|x| !x.is_finite())
        || tris.iter().flatten().any(|&v| v as usize >= p.len())
    {
        return Err(io::Error::other("Invalid STEP geometry"));
    }
    let time = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs();
    let mut days = time / 86400;
    let mut year = 1970;
    let leap = |y: u64| {
        u64::from(y.is_multiple_of(4) && (!y.is_multiple_of(100) || y.is_multiple_of(400)))
    };
    while days >= 365 + leap(year) {
        days -= 365 + leap(year);
        year += 1;
    }
    let mut month = 1;
    for d in [31, 28 + leap(year), 31, 30, 31, 30, 31, 31, 30, 31, 30, 31] {
        if days < d {
            break;
        }
        days -= d;
        month += 1;
    }
    let stamp = format!(
        "{year:04}-{month:02}-{:02}T{:02}:{:02}:{:02}",
        days + 1,
        time / 3600 % 24,
        time / 60 % 60,
        time % 60
    );
    writeln!(w,"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Planar solid in mm'),'2;1');
FILE_NAME('part.step','{stamp}',('Open3DScan'),('Open3DScan'),'Open3DScan','Open3DScan','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#2);
#2=APPLICATION_CONTEXT('core data for automotive mechanical design processes');
#3=SHAPE_DEFINITION_REPRESENTATION(#4,#10);
#4=PRODUCT_DEFINITION_SHAPE('','',#5);
#5=PRODUCT_DEFINITION('design','',#6,#9);
#6=PRODUCT_DEFINITION_FORMATION('','',#7);
#7=PRODUCT('part','part','',(#8));
#8=PRODUCT_CONTEXT('',#2,'mechanical');
#9=PRODUCT_DEFINITION_CONTEXT('part definition',#2,'design');
#10=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#11,#15),#17);
#11=AXIS2_PLACEMENT_3D('',#12,#13,#14);
#12=CARTESIAN_POINT('',(0.,0.,0.));
#13=DIRECTION('',(0.,0.,1.));
#14=DIRECTION('',(1.,0.,0.));
#15=MANIFOLD_SOLID_BREP('Solid',#16);
#17=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#21)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#18,#19,#20)) REPRESENTATION_CONTEXT('',''));
#18=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#19=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#20=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());
#21=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#18,'distance_accuracy_value','');
#22=PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#7));")?;
    let mut id = 23u64;
    let mut entity = |value: String| -> io::Result<u64> {
        let current = id;
        writeln!(w, "#{id}={value};")?;
        id += 1;
        Ok(current)
    };
    let mut verts = vec![0; p.len()];
    let mut edges = HashMap::new();
    let mut faces = Vec::with_capacity(tris.len());
    for &tri in tris {
        let mut oriented = [0; 3];
        for &v in &tri {
            let i = v as usize;
            if verts[i] == 0 {
                let [x, y, z] = p[i].map(f64::from);
                let point = entity(format!("CARTESIAN_POINT('',({x:.16E},{y:.16E},{z:.16E}))"))?;
                verts[i] = entity(format!("VERTEX_POINT('',#{point})"))?;
            }
        }
        let delta = |a: usize, b: usize| -> [f64; 3] {
            std::array::from_fn(|k| f64::from(p[b][k]) - f64::from(p[a][k]))
        };
        for k in 0..3 {
            let (a, b) = (tri[k] as usize, tri[(k + 1) % 3] as usize);
            let (edge, sense) = if let Some(edge) = edges.remove(&(b, a)) {
                (edge, ".F.")
            } else {
                let dir = entity(direction(delta(a, b))?)?;
                let vector = entity(format!("VECTOR('',#{dir},1.)"))?;
                let line = entity(format!("LINE('',#{},#{vector})", verts[a] - 1))?;
                let edge = entity(format!(
                    "EDGE_CURVE('',#{},#{},#{line},.T.)",
                    verts[a], verts[b]
                ))?;
                if edges.insert((a, b), edge).is_some() {
                    return Err(io::Error::other("Inconsistent STEP edge"));
                }
                (edge, ".T.")
            };
            oriented[k] = entity(format!("ORIENTED_EDGE('',*,*,#{edge},{sense})"))?;
        }
        let [a, b, c] = tri.map(|x| x as usize);
        let u = delta(a, b);
        let [x, y, z] = u;
        let [i, j, k] = delta(a, c);
        let n = entity(direction([y * k - z * j, z * i - x * k, x * j - y * i])?)?;
        let axis = entity(direction(u)?)?;
        let frame = entity(format!(
            "AXIS2_PLACEMENT_3D('',#{},#{n},#{axis})",
            verts[a] - 1
        ))?;
        let plane = entity(format!("PLANE('',#{frame})"))?;
        let [e, f, g] = oriented;
        let wire = entity(format!("EDGE_LOOP('',(#{e},#{f},#{g}))"))?;
        let bound = entity(format!("FACE_OUTER_BOUND('',#{wire},.T.)"))?;
        faces.push(entity(format!(
            "ADVANCED_FACE('',(#{bound}),#{plane},.T.)"
        ))?);
    }
    if !edges.is_empty() {
        return Err(io::Error::other("Open STEP shell"));
    }
    write!(w, "#16=CLOSED_SHELL('',(")?;
    for (i, f) in faces.iter().enumerate() {
        if i > 0 {
            write!(w, ",")?;
        }
        if i % 8 == 0 {
            writeln!(w)?;
        }
        write!(w, "#{f}")?;
    }
    writeln!(w, "));\nENDSEC;\nEND-ISO-10303-21;")?;
    w.flush()
}
