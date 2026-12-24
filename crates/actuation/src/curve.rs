use alloc::{format, string::{String, ToString}, vec::Vec};

/// Straight lines between measured points. Holds the end values outside them.
#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
#[serde(try_from = "Vec<[f64; 2]>")]
pub struct Curve(Vec<[f64; 2]>);

impl TryFrom<Vec<[f64; 2]>> for Curve {
    type Error = String;

    fn try_from(points: Vec<[f64; 2]>) -> Result<Self, String> {
        if points.len() < 2 {
            return Err("a calibration needs at least two points".to_string());
        }
        if !points.iter().flatten().all(|v| v.is_finite()) {
            return Err("a calibration point is not a number".to_string());
        }
        let steps = || points.windows(2).map(|p| [p[1][0] - p[0][0], p[1][1] - p[0][1]]);
        if !steps().all(|[x, _]| x > 0.0) {
            return Err("calibration points must be in rising order".to_string());
        }
        if !(steps().all(|[_, y]| y > 0.0) || steps().all(|[_, y]| y < 0.0)) {
            return Err("a calibration must rise all the way or fall all the way".to_string());
        }
        Ok(Self(points))
    }
}

impl Curve {
    pub fn at(&self, x: f64) -> f64 {
        let points = &self.0;
        if !(x > points[0][0]) {
            return points[0][1];
        }
        for p in points.windows(2) {
            if x <= p[1][0] {
                return p[0][1] + (p[1][1] - p[0][1]) * (x - p[0][0]) / (p[1][0] - p[0][0]);
            }
        }
        points[points.len() - 1][1]
    }

    pub fn first(&self) -> [f64; 2] {
        self.0[0]
    }

    pub fn last(&self) -> [f64; 2] {
        self.0[self.0.len() - 1]
    }

    /// Largest change of the input for one unit of output, over all segments.
    pub fn input_per_output(&self) -> f64 {
        self.0.windows(2).map(|p| ((p[1][0] - p[0][0]) / (p[1][1] - p[0][1])).abs()).fold(0.0, f64::max)
    }

    /// Thrust [N] to throttle valve opening [%]: why this cannot be a vehicle's table, if it cannot.
    pub fn check_throttle(&self, max_thrust_n: f64) -> Result<(), String> {
        if self.first() != [0.0, 0.0] {
            return Err("the opening must start at [0, 0], valve closed for no thrust".to_string());
        }
        if self.last()[0] < max_thrust_n || !(0.0..=100.0).contains(&self.last()[1]) {
            return Err(format!("the opening must cover 0 to {max_thrust_n} N, within 100 %"));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    #[test]
    fn interpolates_holds_its_ends_and_refuses_nonsense() {
        let curve = Curve::try_from(vec![[0.0, 0.0], [400.0, 30.0], [1000.0, 80.0]]).unwrap();
        for (thrust, opening) in [(-5.0, 0.0), (200.0, 15.0), (700.0, 55.0), (2000.0, 80.0), (f64::NAN, 0.0)] {
            assert!((curve.at(thrust) - opening).abs() < 1e-12, "{thrust}");
        }
        for bad in [vec![[0.0, 0.0]], vec![[0.0, 0.0], [0.0, 1.0]], vec![[0.0, 0.0], [1.0, 5.0], [2.0, 3.0]], vec![[0.0, 0.0], [1.0, f64::NAN]]] {
            assert!(Curve::try_from(bad.clone()).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn a_throttle_table_starts_closed_and_covers_the_thrust() {
        let check = |points: &[[f64; 2]]| Curve::try_from(points.to_vec()).unwrap().check_throttle(1000.0);
        check(&[[0.0, 0.0], [1000.0, 80.0]]).unwrap();
        for bad in [[[0.0, 5.0], [1000.0, 80.0]], [[100.0, 0.0], [1000.0, 80.0]], [[0.0, 0.0], [900.0, 80.0]], [[0.0, 0.0], [1000.0, 120.0]], [[0.0, 0.0], [1000.0, -80.0]]] {
            assert!(check(&bad).is_err(), "{bad:?}");
        }
    }
}
