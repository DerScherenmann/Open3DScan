//! Backend implementations (`MockRaptorBackend` and `LiveRaptorBackend`) for `raptor-app`.
//!
//! Re-exports the shared [`raptor_api`] contract so UI panels can import everything from
//! `crate::bindings`.

pub mod live;
pub mod mock;

pub use live::LiveRaptorBackend;
pub use mock::MockRaptorBackend;
pub use raptor_api::*;
