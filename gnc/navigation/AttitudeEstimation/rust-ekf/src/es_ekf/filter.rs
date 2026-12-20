use crate::es_ekf::model::ESEKFModel;
use nalgebra::{DMatrix, DVector};
use ndarray::{Array1, Array2};

fn to_dmatrix(a: &Array2<f64>) -> DMatrix<f64> {
    DMatrix::from_fn(a.nrows(), a.ncols(), |i, j| a[[i, j]])
}

fn from_dmatrix(m: &DMatrix<f64>) -> Array2<f64> {
    Array2::from_shape_fn((m.nrows(), m.ncols()), |(i, j)| m[(i, j)])
}

/// (P + P^T) / 2: removes the asymmetry rounding leaves behind.
fn symmetrized(p: &Array2<f64>) -> Array2<f64> {
    (p + &p.t()) * 0.5
}

/// What happened to a measurement handed to the filter. A single filter is
/// expected to ride through sensor faults on its own (dropouts, outliers,
/// NaNs from firmware), so rejected measurements are a normal, reportable
/// outcome rather than a panic.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum UpdateOutcome {
    /// Measurement fused; `nis` is the normalized innovation squared
    /// (Mahalanobis distance of the residual), useful for consistency checks.
    Fused { nis: f64 },
    /// Measurement contained NaN/Inf and was ignored.
    RejectedNonFinite,
    /// Innovation failed the chi-square gate and was ignored.
    RejectedGate { nis: f64 },
    /// Innovation covariance S = H P H^T + R was not positive definite (its Cholesky
    /// factorization failed); measurement ignored, state and covariance unchanged.
    RejectedSingular,
}

pub struct ErrorStateKalmanFilter<T: ESEKFModel> {
    pub nominal_state: Array1<f64>,
    pub error_covariance: Array2<f64>, // Size of Error State (e.g., 15x15)
    pub process_noise: Array2<f64>,    // Size of Error State (e.g., 15x15)
    pub model: T,
}

impl<T: ESEKFModel> ErrorStateKalmanFilter<T> {
    pub fn new(
        initial_nominal: Array1<f64>,
        initial_p: Array2<f64>,
        q: Array2<f64>,
        model: T,
    ) -> Self {
        Self {
            nominal_state: initial_nominal,
            error_covariance: initial_p,
            process_noise: q,
            model,
        }
    }

    /// Fast loop: integrate IMU data forward. Returns false (and leaves the
    /// state untouched) if the IMU sample or dt is non-finite — a NaN here
    /// would otherwise poison the whole state vector in one step.
    pub fn predict(&mut self, imu_data: &[f64], dt: f64) -> bool {
        if !dt.is_finite() || dt <= 0.0 || imu_data.iter().any(|v| !v.is_finite()) {
            return false;
        }

        // 1. Linearize the error dynamics about the state at the START of the
        // step (the same state the nonlinear prediction integrates from).
        let f = self.model.error_transition_jacobian(&self.nominal_state, imu_data, dt);

        // 2. Advance the nominal state non-linearly
        self.nominal_state = self.model.nominal_prediction(&self.nominal_state, imu_data, dt);

        // 3. Advance the error covariance linearly. `process_noise` must be
        // the DISCRETE Q for this dt (see RocketState::process_noise, which
        // scales the datasheet noise densities by the sample period).
        self.error_covariance =
            symmetrized(&(f.dot(&self.error_covariance).dot(&f.t()) + &self.process_noise));
        true
    }

    /// Slow loop: apply the model's default measurement (e.g., GPS position)
    /// to update and inject errors
    pub fn update(&mut self, measurement: &Array1<f64>, r_matrix: &Array2<f64>) -> UpdateOutcome {
        let prediction = self.model.measurement_prediction(&self.nominal_state);
        let h = self.model.measurement_jacobian(&self.nominal_state);
        self.update_with(measurement, &prediction, &h, r_matrix)
    }

    /// Apply an arbitrary linearized measurement given its predicted value and
    /// Jacobian with respect to the error state. This lets callers fuse
    /// additional sensors beyond the model's default measurement (e.g., a
    /// magnetometer for yaw observability) without changing the model trait.
    pub fn update_with(
        &mut self,
        measurement: &Array1<f64>,
        prediction: &Array1<f64>,
        h: &Array2<f64>,
        r_matrix: &Array2<f64>,
    ) -> UpdateOutcome {
        self.update_gated(measurement, prediction, h, r_matrix, None)
    }

    /// Like `update_with`, but with an optional chi-square gate on the
    /// normalized innovation squared (NIS = r^T S^-1 r). A measurement whose
    /// NIS exceeds `gate` is statistically inconsistent with the filter's own
    /// uncertainty (wild outlier, stuck sensor, wrong frame) and is dropped
    /// instead of fused. For a 3D measurement, gate = 16.27 keeps 99.9% of
    /// genuine measurements (chi-square, 3 degrees of freedom).
    pub fn update_gated(
        &mut self,
        measurement: &Array1<f64>,
        prediction: &Array1<f64>,
        h: &Array2<f64>,
        r_matrix: &Array2<f64>,
        gate: Option<f64>,
    ) -> UpdateOutcome {
        // Firmware faults show up as NaN/Inf; fusing one would corrupt the
        // entire state and covariance in a single update.
        if measurement.iter().any(|v| !v.is_finite()) {
            return UpdateOutcome::RejectedNonFinite;
        }

        let residual = measurement - prediction;
        let p = &self.error_covariance;

        // S = H P H^T + R, factored by Cholesky. S is a covariance, so a failed factorization means
        // it is not positive definite (singular R and H P H^T, or a corrupted P): skip the update
        // and leave the state and P untouched rather than fuse through a bad inverse.
        let pht = p.dot(&h.t());
        let s = h.dot(&pht) + r_matrix;
        let chol = match to_dmatrix(&s).cholesky() {
            Some(c) => c,
            None => return UpdateOutcome::RejectedSingular,
        };

        // NIS = r^T S^-1 r, with S^-1 r from the Cholesky solve.
        let residual_d = DVector::from_iterator(residual.len(), residual.iter().copied());
        let nis = residual_d.dot(&chol.solve(&residual_d));
        // `!(nis <= g)` also refuses a NaN NIS.
        if let Some(g) = gate {
            if !(nis <= g) {
                return UpdateOutcome::RejectedGate { nis };
            }
        }

        // K = P H^T S^-1 = (S^-1 H P)^T, since S and P are symmetric.
        let k = from_dmatrix(&chol.solve(&to_dmatrix(&pht).transpose()).transpose());

        // Error state delta_x = K r, injected into the nominal state.
        let error_state = k.dot(&residual);
        let injected = self.model.inject_error(&self.nominal_state, &error_state);

        // Joseph form P = (I - K H) P (I - K H)^T + K R K^T: stays symmetric positive semi-definite
        // under rounding and for a suboptimal K, unlike (I - K H) P.
        let ikh = Array2::<f64>::eye(p.nrows()) - k.dot(h);
        let mut p_new = ikh.dot(p).dot(&ikh.t()) + k.dot(r_matrix).dot(&k.t());

        // Error-state reset: the injected attitude correction rotates the error frame, so
        // P <- G P G^T with G = I except the attitude block I - [dtheta/2]x.
        if let Some(g) = self.model.reset_jacobian(&self.nominal_state, &error_state) {
            p_new = g.dot(&p_new).dot(&g.t());
        }

        self.nominal_state = injected;
        self.error_covariance = symmetrized(&p_new);

        UpdateOutcome::Fused { nis }
    }
}