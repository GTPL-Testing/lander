//! Bench status only; no measured RPM, thrust or electrical current is implied.
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EscTestPhase {
    Waiting,
    IdleHold,
    Running,
    Rest,
    Complete,
    Stopped,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EscTestTelemetry {
    pub sequence: u32,
    pub uptime_ms: u64,
    pub phase: EscTestPhase,
    /// One-based step, or zero before the first throttle step.
    pub step: u8,
    pub steps_total: u8,
    pub phase_remaining_ms: u32,
    pub commanded_throttle_norm: f32,
    pub left_pulse_us: u16,
    pub right_pulse_us: u16,
    pub stop_latched: bool,
    pub rx_bytes: u32,
    pub rx_errors: u32,
    pub tx_bytes_queued: u32,
}
