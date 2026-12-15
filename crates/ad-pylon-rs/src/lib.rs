//! areaDetector driver for Basler cameras through the pylon SDK: a port of
//! ADPylon on top of `ad-genicam-rs`.

pub mod camera;
pub mod driver;
mod ffi;
pub mod node;
mod task;
mod trace;

// `tokio_backend` as well as the feature: this module registers into
// `ad_plugins_rs::ioc::AdIoc`, which the reactor-free backend does not
// compile.
#[cfg(all(feature = "ioc", tokio_backend))]
pub mod ioc_support;

pub use driver::{ADPylon, PylonBackend, PylonParams, PylonRuntime, create_pylon};
