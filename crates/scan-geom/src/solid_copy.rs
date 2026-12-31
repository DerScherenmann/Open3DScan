//! Embedded offline worker. No user-supplied scripts, project paths or temporary meshes.
use std::io::Write;
use std::process::{Command, Stdio};

type Mesh = (Vec<[f32; 3]>, Vec<[u32; 3]>);

pub struct Settings {
    pub grid_mm: f32,
    pub base_mm: f32,
    pub trim_mm: f32,
    pub keep: f32,
    pub gap_mm: f32,
    pub preserve: bool,
    pub pca: bool,
    pub end_arc: bool,
}

pub fn decode(bytes: &[u8]) -> Result<Mesh, String> {
    if bytes.len() < 8 {
        return Err("Leere Netzdaten".into());
    }
    let mut words = bytes
        .as_chunks::<4>()
        .0
        .iter()
        .copied()
        .map(u32::from_le_bytes);
    let nv = words.next().unwrap() as usize;
    let nf = words.next().unwrap() as usize;
    if nv < 3 || nf == 0 || nv > 12_000_000 || nf > 24_000_000 || bytes.len() != 8 + 12 * (nv + nf)
    {
        return Err("Ungültige Netzgröße".into());
    }
    let v: Vec<[f32; 3]> = (0..nv)
        .map(|_| std::array::from_fn(|_| f32::from_bits(words.next().unwrap())))
        .collect();
    let f: Vec<[u32; 3]> = (0..nf)
        .map(|_| std::array::from_fn(|_| words.next().unwrap()))
        .collect();
    if v.iter().flatten().any(|a| !a.is_finite()) || f.iter().flatten().any(|&i| i as usize >= nv) {
        return Err("Ungültige Netzdaten".into());
    }
    Ok((v, f))
}

pub fn reconstruct(
    v: &[[f32; 3]],
    f: &[[u32; 3]],
    settings: &Settings,
) -> Result<(Mesh, String), String> {
    if v.len() > 4_000_000
        || f.len() > 8_000_000
        || f.is_empty()
        || f.iter().flatten().any(|&i| i as usize >= v.len())
    {
        return Err("Ungültiges oder zu großes Netz".into());
    }
    let mut script = String::from("import sys, types\n");
    for (name, src) in [
        ("volume", include_str!("offline/volume.py")),
        ("flank", include_str!("offline/flank.py")),
        ("adaptive", include_str!("offline/adaptive.py")),
        ("channels", include_str!("offline/channels.py")),
        ("fidelity", include_str!("offline/fidelity.py")),
        ("repair", include_str!("offline/repair.py")),
        ("workflow", include_str!("offline/workflow.py")),
    ] {
        script.push_str(&format!(
            "m=sys.modules['{name}']=types.ModuleType('{name}')\nexec({src:?},m.__dict__)\n"
        ));
    }
    script.push_str(include_str!("offline/worker.py"));
    let python = interpreter()?;
    let mut child = Command::new(python)
        .args(["-I", "-B", "-c", &script])
        .args(
            [
                settings.grid_mm,
                settings.base_mm,
                settings.trim_mm,
                settings.keep,
                settings.gap_mm,
            ]
            .map(|a| a.to_string()),
        )
        .args(
            [settings.preserve, settings.pca, settings.end_arc].map(|b| if b { "1" } else { "0" }),
        )
        .env("OPENBLAS_NUM_THREADS", "1")
        .env("OMP_NUM_THREADS", "2")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("Körpermodul: {e}"))?;
    let mut raw = Vec::with_capacity(8 + 12 * (v.len() + f.len()));
    for n in [v.len(), f.len()] {
        raw.extend((n as u32).to_le_bytes());
    }
    for item in v.iter().flatten() {
        raw.extend(item.to_le_bytes());
    }
    for item in f.iter().flatten() {
        raw.extend(item.to_le_bytes());
    }
    let sent = child.stdin.take().unwrap().write_all(&raw);
    let result = child.wait_with_output().map_err(|e| e.to_string())?;
    let report = String::from_utf8_lossy(&result.stderr)
        .lines()
        .last()
        .unwrap_or("Modul beendet")
        .to_string();
    if !result.status.success() {
        return Err(format!("Körper: {report}"));
    }
    sent.map_err(|e| e.to_string())?;
    Ok((decode(&result.stdout)?, report))
}

fn interpreter() -> Result<std::path::PathBuf, String> {
    let path = if let Some(p) = std::env::var_os("OPEN3DSCAN_SOLID_PYTHON") {
        std::path::PathBuf::from(p)
    } else {
        let exe = std::env::current_exe().map_err(|e| e.to_string())?;
        let dir = exe.parent().ok_or("Kein Programmverzeichnis")?;
        let root = if cfg!(test) && dir.ends_with("deps") {
            dir.parent().unwrap_or(dir)
        } else {
            dir
        };
        root.join("solid-runtime/bin/python")
    };
    if path.is_absolute() && path.is_file() {
        Ok(path)
    } else {
        Err("Körpermodul fehlt: solid-runtime neben scan-app installieren oder OPEN3DSCAN_SOLID_PYTHON auf absoluten Interpreter setzen".into())
    }
}
