//! The mici robot face without its device: `Signals` in, shapes out. Nothing here reads a clock, a
//! file or a message, so openpilot's UI and Road Viewer run the same code.
//! Signals → Director (scene) → targets → spring Rig → vector Painter; `FacePlayer` runs the chain.
mod bored;
pub mod bump;
pub mod canvas;
pub mod cue;
pub mod director;
pub mod glyph_data;
pub mod glyphs;
pub mod life;
pub mod math;
pub mod mood;
pub mod paint;
pub mod pass;
pub mod player;
#[cfg(any(test, feature = "raster"))]
pub mod raster;
pub mod rig;
pub mod scene;
pub mod signals;
pub mod targets;
pub mod toll;
pub mod tunnel;
pub mod ultra;
pub mod variation;
pub mod wind;
pub mod yoke;
mod yoke_data;

pub use player::FacePlayer;
pub use signals::Signals;
