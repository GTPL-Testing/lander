"""Reference data for the Rust port, computed with the Python planner F (gnc/guidance/python).

Usage (from the repository root, with the venv of gnc/guidance/python/README.md):
    OMP_NUM_THREADS=1 gnc/guidance/python/.venv/bin/python gnc/guidance/planner_f/scripts/make_fixtures.py

Writes gnc/guidance/planner_f/tests/data/python_reference.json.
"""
import json
import os
import sys
import time
import warnings
from dataclasses import replace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'python'))
warnings.filterwarnings('ignore')

from gtpl_guidance.params import default_vehicle, default_config  # noqa: E402
from gtpl_guidance.flat import SplineBasis  # noqa: E402
from gtpl_guidance.fcg import FCG  # noqa: E402
from gtpl_guidance.flatcert import check_limits  # noqa: E402
from gtpl_guidance.landing import LandingGuidance  # noqa: E402
from gtpl_guidance.rotations import expm_so3, R_to_quat  # noqa: E402

TGT = np.array([0.0, 0.0, 1.5])
X0 = np.array([10.0, 20.0, 50.0, 0.0, 0.0, -3.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 79.0])


def vehicle_crate(isp=209.5):
    """vehicles/monarch/vehicle.toml values (wet/dry inertia and lever arm after the mass-properties fix)."""
    return replace(default_vehicle(), m_wet=79.90, m_dry=55.88, isp=isp, J_t=25.10, L=0.580,
                   mass_table=((55.88, 21.06, 0.543), (79.90, 25.10, 0.580)))


def plan_samples(traj, n=41):
    t = np.linspace(0.0, traj.tf, n)
    e = traj.eval(t)
    return dict(t=t.tolist(), r=e['r'].tolist(), v=e['v'].tolist(), b=e['b'].tolist(), bd=e['bd'].tolist(),
                thrust=e['T'].tolist(), gim_tan=e['gim_tan'].tolist(), m=e['m'].tolist())


def landing_case(veh, name):
    guide = LandingGuidance(TGT, vehicle=veh)
    t0 = time.perf_counter()
    guide.update(0.0, X0)
    wall = time.perf_counter() - t0
    p = guide.plan
    out = dict(name=name, eps_plan=p.traj.eps, tof=p.tf, n_tf_solves=guide.n_tf_solves, wall=wall)
    out.update(fuel=p.fuel, fuel_bound=p.fuel_bound, solve_time=p.solve_time, coeffs=p.traj.c.tolist(),
               samples=plan_samples(p.traj))
    return out


def main():
    veh, cfg = default_vehicle(), default_config()
    data = {}
    # spline basis
    bs = SplineBasis(16)
    xs = [0.0, 0.03, 0.25, 0.5, 0.61, 0.999, 1.0]
    data['basis16'] = dict(ctrl={str(d): bs.ctrl[d].tolist() for d in (2, 3, 4, 5)},
                           xs=xs, design={str(d): bs.design(np.array(xs), d).tolist() for d in range(6)})
    # single solves (tests/test_flat.py problems)
    R1 = expm_so3(np.radians(3) * np.array([0.6, 0.8, 0]))
    probs = [([10, 20, 50], [0, 0, 0], np.eye(3), np.zeros(3), 8.89, (0.0, 0.0)),
             ([0, 0, 50], [4, 0, -5], R1, np.array([0.03, -0.02, 0]), 8.02, (0.0, 0.0)),
             ([-8, 5, 45], [2, -1, -4], np.eye(3), np.zeros(3), 7.72, (0.0, 0.0)),
             ([0, 0, 50], [4, 0, -5], R1, np.array([0.03, -0.02, 0]), 8.52, (25.0, -18.0)),
             ([10, 20, 50], [0, 0, 0], np.eye(3), np.zeros(3), 6.0, (0.0, 0.0))]
    F = FCG(veh, cfg, S=16)
    data['solves'] = []
    for r0, v0, R0, w0, tf, tl in probs:
        p = F.plan(r0, v0, 80.0, R0, w0, TGT, tf, refine=0, T_lat0=tl)
        d = dict(r0=list(map(float, r0)), v0=list(map(float, v0)), q0=R_to_quat(R0).tolist(), w0=w0.tolist(), tf=tf,
                 t_lat0=list(tl), status=p.status, eps=F.eps)
        if p.traj is not None:
            c = check_limits(p, veh, cfg, np.array(r0, float), np.array(v0, float), 80.0, R0, w0, TGT, frame=False)
            d.update(coeffs=p.traj.c.tolist(), fuel=p.fuel, fuel_bound=p.fuel_bound,
                     checks={k: bool(v) for k, v in c['checks'].items()},
                     peaks={k: c[k] for k in ('T_min', 'T_max', 'gimbal_cone_max_deg', 'gimbal_rate_max_dps',
                                              'thrust_rate_max', 'tilt_max_deg', 'glide_violation')})
        data['solves'].append(d)
    # scripts/example_landing.py initial condition: paper params, vehicle crate, vehicle crate with Isp 180
    data['landing'] = [landing_case(veh, 'paper'), landing_case(vehicle_crate(), 'vehicle'),
                       landing_case(vehicle_crate(isp=180.0), 'vehicle_isp180')]
    path = os.path.join(HERE, '..', 'tests', 'data', 'python_reference.json')
    with open(path, 'w') as f:
        json.dump(data, f)
    for c in data['landing']:
        print(f"{c['name']:16s} eps {c['eps_plan']:.4f}  tof {c['tof']:.4f}  fuel {c['fuel']:.4f}  "
              f"bound {c['fuel_bound']:.4f}  tf solves {c['n_tf_solves']}  solve {1e3 * c['solve_time']:.1f} ms")


if __name__ == '__main__':
    main()
