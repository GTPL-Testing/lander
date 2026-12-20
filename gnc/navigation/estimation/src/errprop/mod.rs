//! Error-state propagation: F and Q.
//!
//! - `transition`: the error-state transition matrix F
//! - `process_noise`: the process noise Q
//! - `continuous`: Q from continuous-time densities, for steps of varying length

mod transition;
pub use transition::*;
mod process_noise;
pub use process_noise::*;
mod continuous;
pub use continuous::*;
