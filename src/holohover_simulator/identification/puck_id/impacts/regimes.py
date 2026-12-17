"""Walton parameters of a set of measured impacts, fitted by contact regime.

Every impact gives the slip of the contact point before and after it (u_t, u_t') and the impulse on the puck
divided by its mass (p_n, p_t: the change of its velocity along n and t). With M_t the tangential effective
mass, the contact

    sticks when M_t |u_t| <= mu P_n:  u_t' = -e_t u_t                (gives e_t)
    slides otherwise:                 |P_t| = (1 + e_t) mu P_n       (gives mu, for a given e_t)

so e_t is a least squares fit of u_t' = -e_t u_t on the sticking impacts and mu the median of |P_t| / P_n on
the sliding ones, divided by 1 + e_t. The split uses the measured P_n and depends on mu: both are iterated to
a fixed point. Sticking impacts with |u_t| below min_slip are left out of e_t (their ratio is noise).
e_n is the mean of the per-impact e_n = -u_n' / u_n. The +- are bootstraps over the impacts.
"""

import numpy as np


def fit(e_n, ut0, ut1, p_n, p_t, mt_ratio, min_slip, n_boot=2000, seed=0):
    """Fit e_n, mu, e_t. Arrays have one entry per impact; mt_ratio = M_t / m_puck (1/3 for a wall).

    Returns a dict with the values, their bootstrap std and the stick / slide split (`slide`: bool per impact).
    """
    e_n, ut0, ut1, p_n, p_t = (np.asarray(a, float) for a in (e_n, ut0, ut1, p_n, p_t))
    mu_app_all = -np.sign(ut0) * p_t / p_n  # |P_t| / P_n with the sign of the friction opposing the slip
    need = np.asarray(mt_ratio, float) * np.abs(ut0)  # friction impulse that stops the slip, / m_puck

    def f_et(i):
        return float(-(ut0[i] @ ut1[i]) / (ut0[i] @ ut0[i]))

    def f_mu_app(i):
        return float(np.median(mu_app_all[i]))

    mu, e_t = 0.07, 0.0
    for iterations in range(1, 51):  # noqa: B007 (reported after the loop)
        slide = need > mu * p_n
        stick = np.flatnonzero(~slide)
        used = stick[np.abs(ut0[stick]) > min_slip]
        e_t_new = f_et(used)
        mu_new = f_mu_app(np.flatnonzero(slide)) / (1 + max(e_t_new, 0.0))
        done = abs(mu_new - mu) < 1e-6 and abs(e_t_new - e_t) < 1e-6
        mu, e_t = mu_new, e_t_new
        if done:
            break
    slide_i = np.flatnonzero(slide)

    rng = np.random.default_rng(seed)

    def boot(f, idx):
        return float(np.std([f(rng.choice(idx, len(idx))) for _ in range(n_boot)]))

    return {
        "e_n": float(e_n.mean()),
        "e_n_std": boot(lambda i: float(e_n[i].mean()), np.arange(len(e_n))),
        "e_n_rms": float(e_n.std()),
        "mu": mu,
        "mu_std": boot(lambda i: f_mu_app(i) / (1 + max(e_t, 0.0)), slide_i),
        "e_t": e_t,
        "e_t_std": boot(f_et, used),
        "mu_app": f_mu_app(slide_i),  # (1 + e_t) mu
        "n": len(e_n),
        "n_stick": len(stick),
        "n_stick_used": len(used),
        "n_slide": len(slide_i),
        "min_slip": min_slip,
        "iterations": iterations,
        "slide": slide,
    }


def summary(r, what):
    return "\n".join(
        [
            f"{what}: {r['n']} impacts, {r['n_stick']} stick ({r['n_stick_used']} with |u_t| > {r['min_slip']} m/s "
            f"used for e_t), {r['n_slide']} slide, {r['iterations']} iterations",
            f"  e_n = {r['e_n']:.3f} +- {r['e_n_std']:.3f}  (rms over impacts {r['e_n_rms']:.3f})",
            f"  mu  = {r['mu']:.3f} +- {r['mu_std']:.3f}  (|P_t|/P_n of the sliding impacts: {r['mu_app']:.3f})",
            f"  e_t = {r['e_t']:.3f} +- {r['e_t_std']:.3f}" + ("  (negative: use 0)" if r["e_t"] < 0 else ""),
        ]
    )


def report(r):
    """The result without the per-impact split, for the yaml files."""
    return {k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items() if k != "slide"}
