//! Local, non-recursive project discovery. Preview work runs on one disposable
//! reader; leaving the dashboard drops its receiver and releases all textures.
use crate::preferences::{config_path, save_atomic};
use scan_io::project::{ProjectNodeKind, preview};
use std::{
    collections::HashSet,
    fs::{self, File},
    io::{self, Read},
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver},
    time::SystemTime,
};

const LIMIT: usize = 24;

// Match the canonical names used by discovery, including relative save paths.
pub(super) fn document_path(path: &Path) -> PathBuf {
    path.canonicalize()
        .or_else(|_| std::path::absolute(path))
        .unwrap_or_else(|_| path.to_owned())
}

pub(super) struct Entry {
    pub path: PathBuf,
    pub modified: SystemTime,
    pub bytes: u64,
}

pub(super) struct Preview {
    pub image: egui::ColorImage,
    pub count: usize,
    pub mesh: bool,
}

fn history_file() -> Option<PathBuf> {
    Some(config_path()?.with_file_name("recent-projects.json"))
}
fn read_history(file: &Path) -> io::Result<Vec<PathBuf>> {
    let input = match File::open(file) {
        Ok(f) => f,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(e),
    };
    if input.metadata()?.len() > 256 * 1024 {
        return Err(io::ErrorKind::InvalidData.into());
    }
    let paths: Vec<PathBuf> = serde_json::from_reader(input.take(256 * 1024))?;
    Ok(paths)
}

// Only a confirmed snapshot can supply the current document. Queuing Open or
// saving a compact export is not a switch to another document.
pub(crate) fn remember(path: &Path) -> io::Result<()> {
    let Some(file) = history_file() else {
        return Ok(());
    };
    update(&file, std::path::absolute(path)?)
}
fn update(file: &Path, path: PathBuf) -> io::Result<()> {
    let mut list = read_history(file)?;
    list.retain(|p| p != &path);
    list.insert(0, path);
    list.truncate(LIMIT);
    save_atomic(file, &serde_json::to_vec(&list)?)
}

fn directories() -> Vec<PathBuf> {
    let mut roots: Vec<_> = std::env::current_dir().into_iter().collect();
    if let Some(home) = std::env::var_os("HOME")
        .map(PathBuf::from)
        .filter(|p| p.is_absolute())
    {
        for name in [
            "",
            "Documents",
            "Dokumente",
            "Open3DScan-Scandaten",
            "Open3DScan-Captures",
        ] {
            roots.push(home.join(name));
        }
    }
    roots
}

fn discover(recent: Vec<PathBuf>, roots: Vec<PathBuf>) -> Vec<Entry> {
    let files = roots
        .into_iter()
        .filter_map(|root| fs::read_dir(root).ok())
        .flat_map(|dir| dir.take(8192).flatten())
        .filter_map(|e| {
            let path = e.path();
            (path.extension()?.eq_ignore_ascii_case("raptor-proj") && e.file_type().ok()?.is_file())
                .then_some(path)
        });
    let mut seen = HashSet::new();
    let mut items: Vec<_> = recent
        .into_iter()
        .take(LIMIT)
        .chain(files)
        .filter_map(|path| {
            if !path.is_absolute() {
                return None;
            }
            let path = path.canonicalize().ok()?;
            let meta = path.metadata().ok()?;
            if !meta.is_file() || !seen.insert(path.clone()) {
                return None;
            }
            Some(Entry {
                path,
                modified: meta.modified().ok()?,
                bytes: meta.len(),
            })
        })
        .collect();
    items.sort_by(|a, b| {
        b.modified
            .cmp(&a.modified)
            .then_with(|| a.path.cmp(&b.path))
    });
    items.truncate(LIMIT);
    items
}

pub(super) fn start(ctx: egui::Context) -> Receiver<(Entry, Option<Preview>)> {
    let (tx, rx) = mpsc::sync_channel(2);
    std::thread::spawn(move || {
        let recent = history_file()
            .and_then(|p| read_history(&p).ok())
            .unwrap_or_default();
        for entry in discover(recent, directories()) {
            let preview = File::open(&entry.path)
                .and_then(preview::sample)
                .ok()
                .flatten()
                .map(|sample| Preview {
                    image: super::thumbnail::render(&sample.positions),
                    count: sample.count,
                    mesh: sample.kind == ProjectNodeKind::Mesh,
                });
            if tx.send((entry, preview)).is_err() {
                break;
            }
            ctx.request_repaint();
        }
    });
    rx
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn dashboard_history_deduplicates_and_preserves_invalid_index() {
        let dir = std::env::temp_dir().join(format!("dash-test-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let file = dir.join("index.json");
        let a = dir.join("Gehäuse.raptor-proj");
        let b = dir.join("other.raptor-proj");
        fs::write(&a, b"a").unwrap();
        fs::write(&b, b"b").unwrap();
        for p in [&a, &b, &a] {
            update(&file, p.clone()).unwrap();
        }
        let history = read_history(&file).unwrap();
        assert_eq!(history, [a.clone(), b.clone()]);
        fs::remove_file(b).unwrap();
        let items = discover(history, vec![dir.clone()]);
        assert_eq!(items.len(), 1);
        assert_eq!(items[0].path, a.canonicalize().unwrap());
        fs::write(&file, b"corrupt").unwrap();
        assert!(update(&file, a).is_err());
        assert_eq!(fs::read(&file).unwrap(), b"corrupt");
        fs::remove_dir_all(dir).unwrap();
    }
}
