pub mod full_state_esekf;

pub use full_state_esekf::RocketState;

// Type alias for convenience
pub type RocketESEKF = crate::es_ekf::filter::ErrorStateKalmanFilter<RocketState>;
