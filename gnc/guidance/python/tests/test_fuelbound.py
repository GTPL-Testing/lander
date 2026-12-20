"""Tests for the continuous-time fuel and flight-time certificates (gtpl_guidance/fuelbound.py)."""
import os
import sys
import warnings

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
warnings.filterwarnings('ignore')

from gtpl_guidance.params import default_vehicle, default_config, G0
from gtpl_guidance.fcg import FCG
from gtpl_guidance.rotations import expm_so3
from gtpl_guidance.fuelbound import (Limits, cone_support, moment_bound, dv_lower_bound_at, fuel_lower_bound,
                                     infeasibility_margin_at, min_tf_lower_bound, _moment_multiplier)

VEH, CFG = default_vehicle(), default_config()
TGT = np.array([0, 0, 1.5])
Z = np.zeros(3)
LIM = Limits.planning(VEH, CFG, 80.0)


def _problems():
    R1 = expm_so3(np.radians(3) * np.array([0.6, 0.8, 0]))
    return [([10, 20, 50], [0, 0, 0], np.eye(3), np.zeros(3), 8.89),
            ([0, 0, 50], [4, 0, -5], R1, np.array([0.03, -0.02, 0]), 8.02),
            ([-8, 5, 45], [2, -1, -4], np.eye(3), np.zeros(3), 7.72)]


def test_moment_bound_reproduces_the_closed_form_example():
    """The two-moment bound ||B||/T + ||D - B/T||, on boundary data with B = (-150, 100, 1696), T = 40 s and
    D - B/T = (0.75, -0.5, 42.4): 42.6389 + 42.4096 = 85.0484 m/s."""
    T = 40.0
    B = np.array([-150.0, 100.0, 1696.0])
    D = B / T + np.array([0.75, -0.5, 42.4])
    g = np.array([0, 0, -G0])
    rf, vf = B + g * T ** 2 / 2, D + g * T            # r0 = v0 = 0
    assert abs(moment_bound(T, Z, Z, rf, vf) - 85.0484) < 5e-4


def test_cone_support_matches_brute_force():
    rng = np.random.default_rng(0)
    cone = np.radians(34.0)
    th = np.linspace(0, cone, 60)
    ph = np.linspace(0, 2 * np.pi, 120)
    d = np.stack([np.outer(np.sin(th), np.cos(ph)), np.outer(np.sin(th), np.sin(ph)),
                  np.outer(np.cos(th), np.ones_like(ph))], -1).reshape(-1, 3)
    for _ in range(50):
        lam = rng.normal(size=3)
        assert cone_support(lam, cone) >= (d @ lam).max() - 1e-12
        assert cone_support(lam, cone) <= (d @ lam).max() + 2e-3 * np.linalg.norm(lam)


def test_multiplier_bound_is_never_weaker_than_the_moment_bound():
    for r0, v0, _, _, tf in _problems():
        lam0 = _moment_multiplier(tf, np.array(r0, float), np.array(v0, float), TGT, Z)
        assert dv_lower_bound_at(lam0, tf, r0, v0, TGT, Z, LIM) >= moment_bound(tf, r0, v0, TGT, Z) - 1e-12
        fb = fuel_lower_bound(tf, r0, v0, TGT, Z, LIM)
        assert fb.dv >= fb.dv_moment - 1e-12 and fb.fuel >= fb.fuel_moment - 1e-12


def test_refining_the_partition_only_tightens_the_bounds():
    r0, v0, _, _, tf = _problems()[0]
    fb = fuel_lower_bound(tf, r0, v0, TGT, Z, LIM)
    a, b = (dv_lower_bound_at(fb.lam, tf, r0, v0, TGT, Z, LIM, n=n) for n in (1000, 2000))
    assert b >= a - 1e-12 and b - a < 5e-3
    lam = np.array([0, 0, -1.0, 0, 0, 0])
    a, b = (infeasibility_margin_at(lam, 6.0, r0, v0, TGT, Z, LIM, n=n) for n in (1000, 2000))
    assert b >= a - 1e-12


def test_bounds_hold_for_flyable_plans():
    """Every planner-F plan is a flyable flight within the planning limits, so its fuel and its flight time must
    respect both certificates."""
    F = FCG(VEH, CFG, S=16)
    for r0, v0, R0, w0, tf in _problems():
        p = F.plan(r0, v0, 80.0, R0, w0, TGT, tf, refine=0)
        assert p.traj is not None
        fb = fuel_lower_bound(tf, r0, v0, TGT, Z, LIM)
        assert fb.fuel <= p.fuel + 1e-9
        assert p.fuel <= 1.01 * fb.fuel                               # and the certificate is close (within 1 %)
    t_lb, ok = min_tf_lower_bound([10, 20, 50], Z, TGT, Z, LIM, lo=4.0, grid=0.1)
    assert ok and 7.0 < t_lb < 8.89
    assert F.plan([10, 20, 50], Z, 80.0, np.eye(3), Z, TGT, t_lb, refine=0).traj is None


def test_vertical_descent_bound_is_tight():
    """Straight down from rest: the fuel-optimal flight is one-dimensional, and the certificate meets planner F."""
    F = FCG(VEH, CFG, S=16)
    p = F.plan([0, 0, 50], Z, 80.0, np.eye(3), Z, TGT, 8.87, refine=0)
    fb = fuel_lower_bound(8.87, [0, 0, 50], Z, TGT, Z, LIM)
    assert fb.fuel <= p.fuel + 1e-9 and p.fuel - fb.fuel < 1e-3


def test_rotation_time_only_tightens_and_hover_makes_time_monotone():
    from gtpl_guidance.fuelbound import hover_extends
    F = FCG(VEH, CFG, S=16)
    rig = Limits.planning_rigid(VEH, CFG, 80.0, F.eps)
    assert hover_extends(LIM, VEH.m_dry) and rig.ang_acc > 0
    r0, v0, _, _, tf = _problems()[0]
    assert fuel_lower_bound(tf, r0, v0, TGT, Z, rig).fuel >= fuel_lower_bound(tf, r0, v0, TGT, Z, LIM).fuel - 1e-9


def test_region_certificate_covers_the_whole_box():
    """One multiplier certifies every vertex, hence (affine margin) every point of the box; spot-check interior points
    and check planner F is infeasible there, as it must be."""
    from gtpl_guidance.fuelbound import region_min_tf_lower_bound, infeasibility_margin_at
    import itertools
    lo, hi = np.array([5, 0, 45, -1, 0, -3.0]), np.array([10, 0, 50, 1, 1, -1.0])
    verts = [(np.array(c[:3]), np.array(c[3:])) for c in itertools.product(*zip(lo, hi))]
    t_lo, lam = region_min_tf_lower_bound(verts, TGT, Z, LIM, lo=2.0, hi=12.0, tol=0.02)
    assert t_lo > 5.0 and lam is not None
    rng = np.random.default_rng(3)
    F = FCG(VEH, CFG, S=16)
    for _ in range(5):
        x = lo + rng.uniform(size=6) * (hi - lo)
        assert infeasibility_margin_at(lam, t_lo, x[:3], x[3:], TGT, Z, LIM) > 0
    x = (lo + hi) / 2
    assert F.solve(x[:3], x[3:], 80.0, np.eye(3), Z, TGT, t_lo)[0] is None
