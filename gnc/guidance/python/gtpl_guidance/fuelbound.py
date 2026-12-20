"""Continuous-time certificates for the landing problem: a fuel lower bound and a minimum-flight-time lower bound.

Both hold for EVERY flight of the rigid-body vehicle (any attitude history, any gimbal history, any controller), not
only for plans of a particular planner, and they involve no time discretization of the dynamics.

Model used (a relaxation of every 6-DOF model in this package). The centre of mass obeys

    r' = v,    v' = b(t) + g,    b = (thrust vector) / m,    m' = -alpha * ||thrust||,

with ||thrust|| in [T_lo, T_hi] and the thrust direction within `cone` of the vertical (body tilt plus gimbal
deflection). Attitude, body rate, gimbal and every path constraint are dropped, which only enlarges the set of
admissible b(t), so every bound below is also a bound for the full problem.

Fuel. Integrating the mass equation gives int ||b|| dt = (1/alpha) ln(m0/m_f) (the rocket equation), so a lower
bound J on int ||b|| dt is a lower bound m0 (1 - exp(-alpha J)) on the fuel.

Lower bound on int ||b|| (Lagrangian / primer-vector duality). For an affine multiplier lam(t) = l0 + l1 t,
integration by parts gives int lam.b dt = Phi(lam), a number fixed by the boundary data alone:

    Phi = lam(tf).v_f - l0.v_0 - l1.(r_f - r_0) - g.(l0 tf + l1 tf^2 / 2).

Hence  int ||b|| = Phi + int (||b|| - lam.b) >= Phi + int min_{b admissible at t} (||b|| - lam.b) dt.
The pointwise minimum is closed form: with mu(t) = max over unit d in the cone of lam(t).d (the support function of
the cone's directions, convex in lam), it equals s_lo (1 - mu) when mu <= 1 and s_hi (1 - mu) when mu > 1, where
s_lo <= T_lo/m(t) and s_hi >= T_hi/m(t) bound the acceleration magnitude (m0 - alpha T_hi t <= m(t) <= m0).
With lam restricted to the unit ball and the throttle and cone limits dropped, the bound reduces to the closed-form
"two-moment" bound ||B||/tf + ||D - B/tf|| (`moment_bound`); the multiplier form adds the throttle range and the
pointing cone and is never weaker once lam is optimized.

Minimum flight time. A flight of duration tf exists only if Phi(lam) <= int max_{b admissible} lam.b dt for every
affine lam. A lam for which this fails certifies that no flight of that duration exists (Farkas). Bisection on tf
gives a lower bound on the minimum flight time of the full problem.

Rigour of the integrals. Both integrands are monotone in mu, mu is convex in lam, and lam is affine in t, so on a
subinterval mu is at most the larger of its endpoint values. Summing the resulting one-sided values over a uniform
partition gives a lower (fuel) or upper (time) Riemann bound with no quadrature error; refining only tightens it.
The choice of lam is found numerically and needs no accuracy: any lam gives a valid bound.
"""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize

from .params import G0

E3 = np.array([0.0, 0.0, 1.0])
GVEC = -G0 * E3


@dataclass
class Limits:
    """Actuator limits that define the admissible accelerations b(t)."""
    T_lo: float           # N, smallest thrust magnitude
    T_hi: float           # N, largest thrust magnitude
    cone: float           # rad, largest angle of the thrust vector from the vertical
    alpha: float          # kg/(N s), mass flow per newton
    m0: float             # kg, mass at t = 0
    tilt: float = None    # rad, body tilt limit (part of `cone`); needed only with ang_acc
    ang_acc: float = None  # rad/s^2, bound on the body's angular acceleration; None = ignore rotation time

    def cone_hi(self, ta, tb, tf):
        """Largest thrust angle from the vertical on [ta, tb]. With ang_acc, a body that starts and ends upright
        and at rest tilts by at most ang_acc t^2/2 after t seconds and ang_acc (tf - t)^2/2 before the end."""
        if self.ang_acc is None:
            return np.full_like(np.asarray(ta, float), self.cone)
        defl = self.cone - self.tilt
        tilt = np.minimum(self.tilt, np.minimum(self.ang_acc * tb ** 2 / 2, self.ang_acc * (tf - ta) ** 2 / 2))
        return tilt + defl

    @staticmethod
    def planning(veh, cfg, m0):
        """The planners' limits: throttle [T_min_plan, T_max_plan]; thrust within tilt_max plus the largest
        deflection the per-axis gimbal box allows, atan(sqrt(2) tan(gimbal_plan)), of the vertical."""
        defl = np.arctan(np.sqrt(2.0) * np.tan(cfg.gimbal_plan))
        return Limits(cfg.T_min_plan, cfg.T_max_plan, cfg.tilt_max + defl, veh.alpha, m0)

    @staticmethod
    def planning_rigid(veh, cfg, m0, eps):
        """The planning limits plus the rotation time of the rigid body of Theorem F, upright and at rest at both ends.
        The gimbal torque about the centre of mass is at most T_max_plan L sin(defl), and J_t = eps m L with
        m >= m_dry, so the angular acceleration is at most T_max_plan sin(defl) / (eps m_dry) (roll held at zero, so
        the transverse gyroscopic term vanishes)."""
        lim = Limits.planning(veh, cfg, m0)
        defl = lim.cone - cfg.tilt_max
        lim.tilt = cfg.tilt_max
        lim.ang_acc = cfg.T_max_plan * np.sin(defl) / (eps * veh.m_dry)
        return lim

    @staticmethod
    def physical(veh, cfg, m0, tilt=None):
        """The actuators' own limits: throttle [T_min, T_max] and the full gimbal box. The body tilt is not an actuator
        limit; pass `tilt` (rad) to keep one, or None to use cfg.tilt_max."""
        tilt = cfg.tilt_max if tilt is None else tilt
        defl = np.arctan(np.sqrt(2.0) * np.tan(veh.gimbal_max))
        return Limits(veh.T_min, veh.T_max, tilt + defl, veh.alpha, m0)


def cone_support(lam, cone):
    """max over unit d with angle(d, e3) <= cone of lam . d, for lam of shape (..., 3). Convex in lam."""
    lam = np.asarray(lam, float)
    nrm = np.linalg.norm(lam, axis=-1)
    hz = np.linalg.norm(lam[..., :2], axis=-1)
    phi = np.arctan2(hz, lam[..., 2])                      # angle of lam from the vertical, in [0, pi]
    return np.where(phi <= cone, nrm, nrm * np.cos(np.minimum(phi - cone, np.pi)))


def _phi(l0, l1, tf, r0, v0, rf, vf):
    lt = l0 + l1 * tf
    return lt @ vf - l0 @ v0 - l1 @ (rf - r0) - GVEC @ (l0 * tf + l1 * tf ** 2 / 2)


def _grid(tf, n):
    t = np.linspace(0.0, tf, n + 1)
    return t, t[1:] - t[:-1]


def _mu_hi(l0, l1, tf, lim, n):
    """Grid, widths, and an upper bound of mu on each subinterval: mu is convex in lam and lam is affine in t, so it
    is at most the larger endpoint value, evaluated with the largest cone of the subinterval."""
    t, h = _grid(tf, n)
    cone = lim.cone_hi(t[:-1], t[1:], tf)
    lam_a = l0[None, :] + t[:-1, None] * l1[None, :]
    lam_b = l0[None, :] + t[1:, None] * l1[None, :]
    return t, h, np.maximum(cone_support(lam_a, cone), cone_support(lam_b, cone))


def _s_bounds(lim, t_right):
    s_lo = lim.T_lo / lim.m0                                          # <= T_lo / m(t) since m(t) <= m0
    m_lo = lim.m0 - lim.alpha * lim.T_hi * t_right                    # <= m(t) on the subinterval
    if np.any(m_lo <= 0):
        raise ValueError('flight time too long for the mass bound')
    return s_lo, lim.T_hi / m_lo


def dv_lower_bound_at(lam, tf, r0, v0, rf, vf, lim, n=4000):
    """Rigorous lower bound on int_0^tf ||b|| dt from the affine multiplier lam = (l0, l1) (6 numbers)."""
    l0, l1 = np.asarray(lam[:3], float), np.asarray(lam[3:], float)
    t, h, mu_hi = _mu_hi(l0, l1, tf, lim, n)
    s_lo, s_hi = _s_bounds(lim, t[1:])
    integrand = np.where(mu_hi <= 1.0, s_lo * (1.0 - mu_hi), s_hi * (1.0 - mu_hi))
    return float(_phi(l0, l1, tf, r0, v0, rf, vf) + integrand @ h)


def infeasibility_margin_at(lam, tf, r0, v0, rf, vf, lim, n=4000):
    """Phi(lam) minus a rigorous upper bound on int max_b lam.b dt. Positive => no flight of duration tf exists."""
    l0, l1 = np.asarray(lam[:3], float), np.asarray(lam[3:], float)
    t, h, mu_hi = _mu_hi(l0, l1, tf, lim, n)
    s_lo, s_hi = _s_bounds(lim, t[1:])
    upper = np.where(mu_hi > 0.0, s_hi * mu_hi, s_lo * mu_hi)
    return float(_phi(l0, l1, tf, r0, v0, rf, vf) - upper @ h)


def moment_bound(tf, r0, v0, rf, vf):
    """Closed-form two-moment bound ||B||/tf + ||D - B/tf|| on int ||b|| dt (no throttle or cone limits), with
    B = int (tf - t) b dt and D = int b dt fixed by the boundary data."""
    r0, v0, rf, vf = (np.asarray(x, float) for x in (r0, v0, rf, vf))
    B = rf - r0 - v0 * tf - GVEC * tf ** 2 / 2
    D = vf - v0 - GVEC * tf
    return float(np.linalg.norm(B) / tf + np.linalg.norm(D - B / tf))


def _moment_multiplier(tf, r0, v0, rf, vf):
    """The multiplier that attains the two-moment bound, as (l0, l1)."""
    B = rf - r0 - v0 * tf - GVEC * tf ** 2 / 2
    D = vf - v0 - GVEC * tf
    a = B / max(np.linalg.norm(B), 1e-12)
    c = D - B / tf
    c = c / max(np.linalg.norm(c), 1e-12)
    return np.concatenate([a, (c - a) / tf])


@dataclass
class FuelBound:
    tf: float
    dv: float              # lower bound on int ||b|| dt  [m/s]
    fuel: float            # lower bound on fuel [kg]
    dv_moment: float       # the closed-form two-moment bound [m/s]
    fuel_moment: float     # its fuel bound [kg]
    lam: np.ndarray        # the certifying multiplier (l0, l1)


def fuel_lower_bound(tf, r0, v0, rf, vf, lim, n=4000, n_opt=400):
    """Certified lower bound on the fuel of any flight of duration tf from (r0, v0) to (rf, vf)."""
    r0, v0, rf, vf = (np.asarray(x, float) for x in (r0, v0, rf, vf))
    lam0 = _moment_multiplier(tf, r0, v0, rf, vf)
    f = lambda lam: -dv_lower_bound_at(lam, tf, r0, v0, rf, vf, lim, n=n_opt)
    best = lam0
    for method, opts in (('Nelder-Mead', dict(maxiter=6000, xatol=1e-9, fatol=1e-11)),
                         ('Powell', dict(maxiter=6000, xtol=1e-9, ftol=1e-11))):
        res = minimize(f, best, method=method, options=opts)
        if res.fun < f(best):
            best = res.x
    dv = max(dv_lower_bound_at(best, tf, r0, v0, rf, vf, lim, n=n),
             dv_lower_bound_at(lam0, tf, r0, v0, rf, vf, lim, n=n))
    dvm = moment_bound(tf, r0, v0, rf, vf)
    to_fuel = lambda j: lim.m0 * (1.0 - np.exp(-lim.alpha * j))
    return FuelBound(tf, dv, float(to_fuel(dv)), dvm, float(to_fuel(dvm)), best)


def _certify_infeasible(tf, r0, v0, rf, vf, lim, n, n_opt, starts):
    """Search for a multiplier proving that no flight of duration tf exists. Returns it or None."""
    def obj(lam):
        nrm = np.linalg.norm(np.concatenate([lam[:3], lam[3:] * tf]))
        return -infeasibility_margin_at(lam / max(nrm, 1e-12), tf, r0, v0, rf, vf, lim, n=n_opt)
    for lam in starts:
        res = minimize(obj, lam, method='Nelder-Mead', options=dict(maxiter=4000, xatol=1e-10, fatol=1e-12))
        nrm = np.linalg.norm(np.concatenate([res.x[:3], res.x[3:] * tf]))
        lam = res.x / max(nrm, 1e-12)
        if infeasibility_margin_at(lam, tf, r0, v0, rf, vf, lim, n=n) > 0:
            return lam
    return None


def min_tf_lower_bound(r0, v0, rf, vf, lim, lo=0.5, hi=None, tol=0.005, grid=0.01, n=4000, n_opt=400):
    """Lower bound on the flight time. Bisection finds the largest tf (to within tol) that a multiplier certifies
    infeasible; then every tf on a grid of spacing `grid` from `lo` up to that value is certified as well, reusing the
    previous multiplier when it still works. Returns (t_bound, all_grid_points_certified)."""
    r0, v0, rf, vf = (np.asarray(x, float) for x in (r0, v0, rf, vf))
    if hi is None:
        hi = 0.9 * lim.m0 / (lim.alpha * lim.T_hi)
    starts = lambda tf, extra=(): list(extra) + [
        np.concatenate([-E3, np.zeros(3)]), np.concatenate([E3, np.zeros(3)]),
        -_moment_multiplier(tf, r0, v0, rf, vf), _moment_multiplier(tf, r0, v0, rf, vf),
        np.concatenate([-(rf - r0) / max(np.linalg.norm(rf - r0), 1e-9), np.zeros(3)])]
    a, b = lo, hi
    if _certify_infeasible(a, r0, v0, rf, vf, lim, n, n_opt, starts(a)) is None:
        return 0.0, False
    while b - a > tol:
        mid = 0.5 * (a + b)
        if _certify_infeasible(mid, r0, v0, rf, vf, lim, n, n_opt, starts(mid)) is not None:
            a = mid
        else:
            b = mid
    lam, ok = None, True
    for tf in np.arange(a, lo - 1e-12, -grid):
        if lam is not None and infeasibility_margin_at(lam, tf, r0, v0, rf, vf, lim, n=n) > 0:
            continue
        lam = _certify_infeasible(tf, r0, v0, rf, vf, lim, n, n_opt, starts(tf, [lam] if lam is not None else []))
        if lam is None:
            ok = False
            break
    return float(a), ok


# --------------------------------------------------------------------------- whole regions of initial states
#
# For a fixed multiplier, Phi is affine in the initial state (r0, v0) and the integral of max_b lam.b does not depend on
# it, so the infeasibility margin is affine in the initial state: if one multiplier certifies every vertex of a box of
# initial states, it certifies the whole box. Feasibility is monotone in tf for this model (a flight that lands at rest
# can hover at the pad, since g lies in the thrust-acceleration range at every admissible mass), so a certificate at tf
# also excludes every shorter flight.

def hover_extends(lim, m_dry):
    """True if hovering is admissible at every mass in [m_dry, m0]: then infeasibility at tf implies it below tf."""
    return lim.T_lo / m_dry <= G0 <= lim.T_hi / lim.m0 and lim.cone >= 0.0


def region_margin_at(lam, tf, starts, rf, vf, lim, n=4000):
    """Smallest infeasibility margin of one multiplier over the given initial states (rows (r0, v0))."""
    l0, l1 = np.asarray(lam[:3], float), np.asarray(lam[3:], float)
    t, h, mu_hi = _mu_hi(l0, l1, tf, lim, n)
    s_lo, s_hi = _s_bounds(lim, t[1:])
    upper = float(np.where(mu_hi > 0.0, s_hi * mu_hi, s_lo * mu_hi) @ h)
    return min(float(_phi(l0, l1, tf, np.asarray(r, float), np.asarray(v, float), rf, vf)) for r, v in starts) - upper


def certify_region_infeasible(tf, starts, rf, vf, lim, n=4000, n_opt=400, warm=()):
    """A multiplier proving that no flight of duration tf exists from ANY state in the convex hull of `starts`."""
    rf, vf = np.asarray(rf, float), np.asarray(vf, float)
    rc = np.mean([s[0] for s in starts], axis=0)
    vc = np.mean([s[1] for s in starts], axis=0)

    def obj(lam):
        nrm = np.linalg.norm(np.concatenate([lam[:3], lam[3:] * tf]))
        return -region_margin_at(lam / max(nrm, 1e-12), tf, starts, rf, vf, lim, n=n_opt)
    guesses = [w for w in warm if w is not None] + [
        np.concatenate([-E3, np.zeros(3)]), -_moment_multiplier(tf, rc, vc, rf, vf), _moment_multiplier(tf, rc, vc, rf, vf)]
    for lam in guesses:
        if region_margin_at(lam, tf, starts, rf, vf, lim, n=n) > 0:
            return lam
        res = minimize(obj, lam, method='Nelder-Mead', options=dict(maxiter=6000, xatol=1e-10, fatol=1e-12))
        nrm = np.linalg.norm(np.concatenate([res.x[:3], res.x[3:] * tf]))
        lam = res.x / max(nrm, 1e-12)
        if region_margin_at(lam, tf, starts, rf, vf, lim, n=n) > 0:
            return lam
    return None


def region_min_tf_lower_bound(starts, rf, vf, lim, lo=2.0, hi=None, tol=0.005, n=4000, n_opt=400):
    """Largest tf (to within tol) at which one multiplier certifies the whole region infeasible. With
    `hover_extends`, no flight from the region lasts this long or less."""
    if hi is None:
        hi = 0.9 * lim.m0 / (lim.alpha * lim.T_hi)
    lam_a = certify_region_infeasible(lo, starts, rf, vf, lim, n, n_opt)
    if lam_a is None:
        return 0.0, None
    a, b = lo, hi
    while b - a > tol:
        mid = 0.5 * (a + b)
        lam = certify_region_infeasible(mid, starts, rf, vf, lim, n, n_opt, warm=(lam_a,))
        if lam is not None:
            a, lam_a = mid, lam
        else:
            b = mid
    return float(a), lam_a
