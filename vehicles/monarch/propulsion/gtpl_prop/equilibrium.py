"""Shifting-equilibrium rocket performance for C/H/N/O gas products.

A small stand-in for NASA CEA on machines without the CEA executable: infinite-area
combustor at assigned enthalpy and pressure, then isentropic expansion with shifting
composition. Species data are the GRI-Mech 3.0 seven-coefficient fits for 1000 to 3500 K, with
the OH enthalpy moved to CEA's value. tests/test_equilibrium.py checks it against a committed CEA
run (LOX / paraffin): c* and Isp agree to 0.02 %, chamber temperature to 2 K.

Soot and methane are not modelled, so keep O/F above 3.5 for N2O / paraffin.
"""

import numpy as np
from scipy.optimize import brentq, minimize_scalar

R = 8.314462618
M = np.array([12.011, 1.00794, 14.0067, 15.9994]) / 1000.0  # C H N O, kg/mol

# name: (C, H, N, O), a1..a7
SPECIES = {
    "CO": ((1, 0, 0, 1), [2.71518561, 2.06252743e-3, -9.98825771e-7, 2.30053008e-10, -2.03647716e-14, -1.41518724e4, 7.81868772]),
    "CO2": ((1, 0, 0, 2), [3.85746029, 4.41437026e-3, -2.21481404e-6, 5.23490188e-10, -4.72084164e-14, -4.87591660e4, 2.27163806]),
    "H": ((0, 1, 0, 0), [2.50000001, -2.30842973e-11, 1.61561948e-14, -4.73515235e-18, 4.98197357e-22, 2.54736599e4, -0.446682914]),
    "H2": ((0, 2, 0, 0), [3.33727920, -4.94024731e-5, 4.99456778e-7, -1.79566394e-10, 2.00255376e-14, -950.158922, -3.20502331]),
    "H2O": ((0, 2, 0, 1), [3.03399249, 2.17691804e-3, -1.64072518e-7, -9.70419870e-11, 1.68200992e-14, -3.00042971e4, 4.96677010]),
    "OH": ((0, 1, 0, 1), [3.09288767, 5.48429716e-4, 1.26505228e-7, -8.79461556e-11, 1.17412376e-14, 3858.657 - 249.0, 4.47669610]),
    "O": ((0, 0, 0, 1), [2.56942078, -8.59741137e-5, 4.19484589e-8, -1.00177799e-11, 1.22833691e-15, 2.92175791e4, 4.78433864]),
    "O2": ((0, 0, 0, 2), [3.28253784, 1.48308754e-3, -7.57966669e-7, 2.09470555e-10, -2.16717794e-14, -1088.45772, 5.45323129]),
    "HO2": ((0, 1, 0, 2), [4.01721090, 2.23982013e-3, -6.33658150e-7, 1.14246370e-10, -1.07908535e-14, 111.856713, 3.78510215]),
    "H2O2": ((0, 2, 0, 2), [4.16500285, 4.90831694e-3, -1.90139225e-6, 3.71185986e-10, -2.87908305e-14, -1.78617877e4, 2.91615662]),
    "N2": ((0, 0, 2, 0), [2.92664, 1.4879768e-3, -5.68476e-7, 1.0097038e-10, -6.753351e-15, -922.7977, 5.980528]),
    "N": ((0, 0, 1, 0), [2.4159429, 1.7489065e-4, -1.1902369e-7, 3.0226245e-11, -2.0360982e-15, 5.6133773e4, 4.6496096]),
    "NO": ((0, 0, 1, 1), [3.2606056, 1.1911043e-3, -4.2917048e-7, 6.9457669e-11, -4.0336099e-15, 9920.9746, 6.3693027]),
    "NO2": ((0, 0, 1, 2), [4.8847542, 2.1723956e-3, -8.2806906e-7, 1.574751e-10, -1.0510895e-14, 2316.4983, -0.11741695]),
}
NAMES = list(SPECIES)
A_ALL = np.array([SPECIES[s][0] for s in NAMES], float).T
C_ALL = np.array([SPECIES[s][1] for s in NAMES])

PARAFFIN = ((73, 124, 0, 0), -444600 * 4.184)  # formula, enthalpy J/mol (as in cea.PARAFFIN_CARD)
O2_FORMULA, N2O_FORMULA = (0, 0, 0, 2), (0, 0, 2, 1)


def _h(c, T):  # H/RT
    return c[:, 0] + c[:, 1]*T/2 + c[:, 2]*T**2/3 + c[:, 3]*T**3/4 + c[:, 4]*T**4/5 + c[:, 5]/T


def _s(c, T):  # S/R at 1 bar
    return c[:, 0]*np.log(T) + c[:, 1]*T + c[:, 2]*T**2/2 + c[:, 3]*T**3/3 + c[:, 4]*T**4/4 + c[:, 6] + np.log(1.01325)


class Mixture:
    """1 kg of propellant: element moles and enthalpy."""

    def __init__(self, reactants):  # [(mass fraction, formula, J/mol)]
        b = np.zeros(4)
        self.h0 = 0.0
        for w, f, h in reactants:
            n = w / (np.array(f) @ M)
            b += n * np.array(f, float)
            self.h0 += n * h
        el = b > 0
        keep = [j for j in range(len(NAMES)) if not A_ALL[~el, j].any()]
        self.A, self.b, self.c = A_ALL[np.ix_(el, keep)], b[el], C_ALL[keep]
        self.names = [NAMES[j] for j in keep]
        self.pi, self.lnN = None, None

    def tp(self, T, p):
        """Equilibrium moles per kg at T [K], p [bar]. Newton on element potentials."""
        g = _h(self.c, T) - _s(self.c, T) + np.log(p)
        A, b = self.A, self.b
        n = np.full(A.shape[1], b.sum() / 3 / A.shape[1])
        ln, N = np.log(n), n.sum()
        for _ in range(500):  # Gordon-McBride reduced iteration
            n = np.exp(ln)
            mu = g + ln - np.log(N)
            k = len(b)
            J = np.zeros((k + 1, k + 1))
            J[:k, :k] = (A * n) @ A.T
            J[:k, k] = J[k, :k] = A @ n
            J[k, k] = n.sum() - N
            r = np.append(b - A @ n + (A * n) @ mu, N - n.sum() + n @ mu)
            x = np.linalg.solve(J, r)
            d = A.T @ x[:k] + x[k] - mu
            lim = np.where((ln < -40) & (d < 0), 0, np.abs(d))  # vanishing species do not limit the step
            lam = min(1.0, 2.0 / max(5 * abs(x[k]), np.max(lim), 1e-9))
            ln, N = np.maximum(ln + lam * d, -80), N * np.exp(lam * x[k])
            if lam == 1.0 and np.max(np.abs(d) * n) < 1e-12 and abs(x[k]) < 1e-12:
                break
        else:
            raise RuntimeError(f"no equilibrium at {T} K, {p} bar")
        n = np.exp(ln)
        assert np.allclose(A @ n, b, rtol=1e-9)
        h = R * T * (n @ _h(self.c, T))
        s = R * (n @ (_s(self.c, T) - np.log(np.maximum(n, 1e-300) / N) - np.log(p)))
        return n, h, s

    def hp(self, p):
        return brentq(lambda T: self.tp(T, p)[1] - self.h0, 900, 4000, xtol=1e-8)

    def sp(self, s, p, hi):
        f = lambda T: self.tp(T, p)[2] - s
        lo = 0.9 * hi
        while f(lo) > 0:
            lo *= 0.9
        return brentq(f, lo, hi, xtol=1e-8)


def rocket(mix, pc, pe):
    """Ideal c* [m/s], Isp [m/s] at ambient = exit pressure pe [bar], and states."""
    Tc = mix.hp(pc)
    nc, h0, s = mix.tp(Tc, pc)

    def state(p):
        T = mix.sp(s, p, Tc)
        n, h, _ = mix.tp(T, p)
        u = np.sqrt(max(2 * (h0 - h), 0))
        return T, n, u, p * 1e5 / (n.sum() * R * T) * u  # last: mass flux

    # Throat: maximum mass flux.
    o = minimize_scalar(lambda p: -state(p)[3], bounds=(0.4 * pc, 0.7 * pc), method="bounded", options={"xatol": 1e-7})
    Tt = state(o.x)[0]
    Te, ne, ue, _ = state(pe)
    return {"tc": Tc, "tt": Tt, "te": Te, "pt": o.x, "cstar": pc * 1e5 / -o.fun, "isp": ue,
            "x": dict(zip(mix.names, nc / nc.sum())), "xe": dict(zip(mix.names, ne / ne.sum())),
            "h": h0 / 1e3, "s": s / 1e3, "mw": 1e3 / nc.sum()}


def mixture(of, ox_formula, ox_h):
    """Paraffin with an oxidizer given by formula (C, H, N, O) and enthalpy [J/mol], at O/F ``of``."""
    f = 1 / (1 + of)
    return Mixture([(f, *PARAFFIN), (1 - f, ox_formula, ox_h)])
