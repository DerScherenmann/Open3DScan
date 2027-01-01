//! Windows CrealityScan OBP result clouds → native .raptor-proj (geometry only).
use scan_io::project::{ProjectNode, ProjectNodeKind, RaptorProject};
use std::{
    collections::HashSet,
    fs::{self, File},
    io::{self, BufReader, BufWriter, Read, Write},
    path::{Path, PathBuf},
};
#[cfg(test)]
#[path = "import_obp/tests.rs"]
mod tests;
fn invalid(msg: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.into())
}

// Only the observed Windows subset, not a general YAML parser. data_dir is
// project metadata, never a base path for the sibling session directories.
fn parse(text: &str) -> io::Result<Vec<String>> {
    let mut lines = text.trim_start_matches('\u{feff}').lines().peekable();
    if !lines.next().is_some_and(|s| s.starts_with("name: ")) {
        return Err(invalid("OBP: name fehlt"));
    }
    if lines.peek().is_some_and(|s| s.starts_with("data_dir: ")) {
        lines.next();
    }
    let mut sessions = vec![];
    let mut seen = HashSet::new();
    for (key, prefix) in [("combinations:", 'c'), ("sessions:", 's')] {
        if lines.next() != Some(key) {
            return Err(invalid(format!("OBP: erwartet {key}")));
        }
        if lines.next_if_eq(&"  []").is_some() {
            continue;
        }
        let start = seen.len();
        while let Some(line) = lines.next_if(|line| line.starts_with("  - ")) {
            let id = &line[4..];
            if !(2..=128).contains(&id.len())
                || !id.starts_with(prefix)
                || !id
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
                || !seen.insert(id.to_ascii_lowercase())
            {
                return Err(invalid(format!("Ungültige oder doppelte OBP-ID: {id:?}")));
            }
            if prefix == 's' {
                sessions.push(id.to_owned())
            } else {
                eprintln!("Kombination {id} nicht als Sitzung importiert");
            }
        }
        if start == seen.len() {
            return Err(invalid("OBP: Liste fehlt"));
        }
    }
    if lines.next() != Some("platform: windows") || lines.next().is_some() {
        return Err(invalid("Kein unterstütztes Windows-OBP"));
    }
    Ok(sessions)
}
const HELP: &str = "import_obp list DATEI.obp
import_obp import DATEI.obp ZIEL.raptor-proj fused|optimization [SITZUNGS-ID ...]
Ohne IDs: alle direkten Sitzungen. Fehlende Ergebnisse führen zum Abbruch.
Nur XYZ (mm) und Normalen, keine Flächen, Ausrichtung, Rohdaten oder Historie.
Neues Ziel außerhalb des Quellprojekts wählen (Dateisystem mit Hardlinks).";
fn main() -> io::Result<()> {
    let args = std::env::args().skip(1).collect::<Vec<_>>();
    match args.as_slice() {
        [cmd] if cmd == "--help" || cmd == "-h" => {
            println!("{HELP}");
            Ok(())
        }
        [cmd, path] if cmd == "list" => list(Path::new(path), io::stdout().lock()),
        [cmd, path, out, source, ids @ ..] if cmd == "import" => {
            import(Path::new(path), Path::new(out), source, ids)
        }
        _ => {
            eprintln!("{HELP}");
            Err(invalid("Ungültiger Aufruf"))
        }
    }
}
fn list(path: &Path, mut output: impl Write) -> io::Result<()> {
    let (root, sessions) = manifest(path)?;
    writeln!(
        output,
        "{} direkte Sitzungen (Header und Dateilänge):",
        sessions.len()
    )?;
    for id in sessions {
        write!(output, "{id}")?;
        for file in ["Fused.ply", "Optimization.ply"] {
            let status = match result(&root, &id, file) {
                Ok(c) => format!("{} Punkte", c.count),
                Err(e) if e.kind() == io::ErrorKind::NotFound => "fehlt".into(),
                Err(e) => format!("Fehler: {e}"),
            };
            write!(output, "  {file}: {status}")?;
        }
        writeln!(output)?;
    }
    Ok(())
}
#[path = "import_obp/ply.rs"]
mod ply;
fn manifest(path: &Path) -> io::Result<(PathBuf, Vec<String>)> {
    if !path.symlink_metadata()?.is_file() {
        return Err(invalid("OBP muss eine reguläre Datei sein"));
    }
    let mut text = String::new();
    File::open(path)?.take(65537).read_to_string(&mut text)?;
    if text.len() > 65536 {
        return Err(invalid("OBP zu groß"));
    }
    Ok((
        path.canonicalize()?.parent().unwrap().to_owned(),
        parse(&text)?,
    ))
}
fn import(path: &Path, out: &Path, source: &str, ids: &[String]) -> io::Result<()> {
    let (root, sessions) = manifest(path)?;
    let file = match source {
        "fused" => "Fused.ply",
        "optimization" => "Optimization.ply",
        _ => return Err(invalid("Quelle: fused oder optimization")),
    };
    if sessions.is_empty() {
        return Err(invalid("OBP enthält keine direkten Sitzungen"));
    }
    let mut selected = HashSet::new();
    for id in ids {
        if !sessions.contains(id) || !selected.insert(id) {
            return Err(invalid(format!("Unbekannte oder doppelte Sitzung: {id:?}")));
        }
    }
    if out.extension().is_none_or(|s| s != "raptor-proj") {
        return Err(invalid("Ziel muss auf .raptor-proj enden"));
    }
    let parent = out.parent().unwrap();
    let dest = if parent.as_os_str().is_empty() {
        std::env::current_dir()?
    } else {
        parent.canonicalize()?
    };
    if dest.starts_with(&root) {
        return Err(invalid("Ziel außerhalb des OBP-Ordners wählen"));
    }
    let out = dest.join(out.file_name().unwrap());
    if out.symlink_metadata().is_ok() {
        return Err(invalid("Ziel existiert bereits"));
    }
    let mut project = RaptorProject::default();
    let mut total = 0usize;
    for (i, id) in sessions.iter().enumerate() {
        if !ids.is_empty() && !ids.contains(id) {
            continue;
        }
        let cloud =
            result(&root, id, file).map_err(|e| invalid(format!("{id}/result/{file}: {e}")))?;
        total += cloud.count;
        if total > 32_000_000 {
            return Err(invalid("Über 32 Mio. Punkte: Sitzungen einzeln wählen"));
        }
        println!("{id}/result/{file}: {} Punkte", cloud.count);
        project
            .nodes
            .push(cloud.node(i as u64 + 1, format!("{id} · {file}"))?);
    }
    project.active_node_id = project.nodes.first().map(|n| n.id);
    // Publish only verified files; hard_link fails atomically on existing targets.
    let tmp = dest.join(format!(".obp-{}.part", std::process::id()));
    let mut writer = BufWriter::new(File::create_new(&tmp)?);
    let saved = (|| -> io::Result<()> {
        project.save(&mut writer)?;
        writer.flush()?;
        writer.get_ref().sync_all()?;
        if RaptorProject::load_with_metadata(BufReader::new(File::open(&tmp)?))?.0 != project {
            return Err(invalid("Projektprüfung fehlgeschlagen"));
        }
        fs::hard_link(&tmp, &out)
    })();
    fs::remove_file(&tmp)?;
    saved?;
    println!(
        "Geprüft: {} Punktwolken, {total} Punkte → {}",
        project.nodes.len(),
        out.display()
    );
    Ok(())
}
fn result(root: &Path, id: &str, file: &str) -> io::Result<ply::Cloud> {
    let mut path = root.to_path_buf();
    for part in [id, "result"] {
        path.push(part);
        if !path.symlink_metadata()?.is_dir() {
            return Err(invalid("Kein reguläres Verzeichnis"));
        }
    }
    path.push(file);
    if !path.symlink_metadata()?.is_file() {
        return Err(invalid("Keine reguläre Datei"));
    }
    ply::Cloud::open(&path)
}
