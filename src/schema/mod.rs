//! Declarative BSP schema definitions for BareFOC (`barefoc.cfg`) and BareBoot (`bareboot.cfg`).

pub mod board;
pub mod cfg_parser;
pub mod memory;
pub mod pin;
pub mod runtime_profile;
#[cfg(test)]
mod tests;

pub use board::*;
pub use cfg_parser::*;
pub use memory::*;
pub use pin::*;
pub use runtime_profile::*;
