//! Read-only project metadata probe; never writes the supplied project.
use std::{fs::File, io::BufReader};
fn main() {
    let path = std::env::args_os().nth(1).expect("project path");
    let p =
        scan_io::project::RaptorProject::load(BufReader::new(File::open(path).unwrap())).unwrap();
    println!("active={:?}, nodes={}", p.active_node_id, p.nodes.len());
    for n in p.nodes {
        println!(
            "id={} name={:?} kind={:?} visible={} locked={} positions={} normals={} triangles={} reconstruction_bytes={}",
            n.id,
            n.name,
            n.kind,
            n.visible,
            n.locked,
            n.positions.len(),
            n.normals.len(),
            n.indices.len(),
            n.reconstruction.len()
        );
    }
}
