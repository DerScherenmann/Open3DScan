//! Non-destructive `.raptor-raw` synchronized capture container, `.raptor-proj` multi-scan
//! project persistence, and standard 3D importers/exporters (PLY, STL, OBJ, DXF).

pub mod archive;
pub mod capture_integrity;
pub mod derived;
pub mod mesh_export;
pub mod mesh_import;
pub mod project;
pub mod raw_recording;
pub mod step;
pub mod variant_codec;
pub mod variant_result;
