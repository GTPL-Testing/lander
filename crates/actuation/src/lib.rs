//! From what the flight software commands to what an actuator has to do: gimbal angle to servo or
//! linear actuator travel ([`Linkage`]), and measured calibrations such as thrust to throttle valve
//! opening ([`Curve`], with the `config` feature).
//!
//! No vehicle's dimensions are in here. They come from the vehicle's own files.
#![no_std]

#[cfg(feature = "config")]
extern crate alloc;
#[cfg(test)]
extern crate std;

#[cfg(feature = "config")]
mod curve;
mod linkage;

#[cfg(feature = "config")]
pub use curve::Curve;
pub use linkage::{LinearLinkage, Linkage, ServoLinkage};
