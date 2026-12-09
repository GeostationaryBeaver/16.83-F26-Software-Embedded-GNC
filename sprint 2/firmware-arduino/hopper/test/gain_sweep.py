#!/usr/bin/env python3
"""
Find one pair of firmware PD gains (pd_kp, pd_kd) that flies every vehicle mass from
0.2 to 1.2 kg with no oscillation and the fastest settling it can manage.

Builds and drives test/gain_sweep.cpp, which flies the REAL ctrl_pd.cpp through the
production controller_run() dispatch, so the winning numbers are the ones you would
put in controllers.cpp or send from the dashboard's Gains panel.

    python gain_sweep.py                 # coarse pass, then a fine pass, then the report
    python gain_sweep.py --coarse-only
    python gain_sweep.py --plot           # also write gain_sweep.png

THE PLANT. Earth gravity, 20 N full-scale thrust, LINEAR valve with no deadband, 250 Hz,
0.05 s valve actuator lag. Trim (hover_pct) is set per mass to the true weight, which
assumes you re-trim for each vehicle configuration - that is what the dashboard's Gains
panel is for, and it is what makes "one kp/kd for every mass" a fair question.

*** THE 20 N IS NOT YOUR CURRENT THRUSTER. *** The real unit is 5.738 N, which on Earth
hovers at most 5.738/9.81 = 0.585 kg, so 0.6-1.2 kg is physically unflyable with it. The
gains below are for a ~20 N thruster.
"""

import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent      # .../hopper/test
HOPPER = HERE.parent                        # .../hopper
BIN = Path("/tmp/gain_sweep_driver")

SOURCES = ["src/control/controllers.cpp", "src/control/ctrl_pd.cpp",
           "src/control/ctrl_cascade.cpp"]

# ---- the plant, and the vehicle masses asked for ----
MASSES = [round(0.2 + 0.1 * i, 1) for i in range(11)]   # 0.2 .. 1.2 kg
THRUST_N = 20.0
GRAVITY = 9.80665
TARGET_M = 0.5       # m, the step height. Inside the firmware's own hop range (0.1-0.8 m)
# 45 s, not 20: at 1.0 kg the quantiser limit cycle is still 6.8 mm pk-pk at t=11-12 s
# and only reaches 9 um by t=35-40 s. A 20 s horizon truncated that and charged the
# undecayed transient as tail ripple, which rejected 63 of 64 gain pairs at that one mass.
HORIZON_S = 45.0

# ---- acceptance: "reasonably fast settling time with no oscillation" ----
# Dynamic overshoot is measured against the STEADY STATE, not the setpoint, because the
# valve command is an integer percent (controllers.cpp:71) and the PD has no integrator,
# so the craft cannot sit exactly on the setpoint - it settles within 0.5/kp of it. That
# floor is not oscillation and gains must not be rejected for it.
MAX_DYN_OVERSHOOT_M = 0.005   # 5 mm of ring past the steady state
MAX_REVERSALS = 2             # vz sign changes (test_hop.cpp:219 counts switches)
MAX_TAIL_RIPPLE_M = 0.002     # peak-to-peak over the last 5 s (sweep.py:39-40). Tightened
                              # from 5 mm now the horizon is long enough for the cycle to
                              # decay: a settled run is ~10 um, so 2 mm still has margin.

# kd is swept well BELOW kp as well as above: the fast region of this plant is
# kd ~ 0.5-1x kp, and the first grid (kd 5-70 against kp 5-70) found only sluggish
# over-damped corners because it never sampled there.
COARSE_KP = [10, 15, 20, 30, 40, 55, 70, 90, 120, 160]
COARSE_KD = [5, 8, 12, 16, 20, 25, 32, 40, 50, 65]


def build() -> None:
    cmd = ["c++", "-std=c++17", "-Itest/stub", "-Isrc", "-O2", "-o", str(BIN),
           "test/gain_sweep.cpp"] + SOURCES
    r = subprocess.run(cmd, cwd=HOPPER, capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(f"build failed:\n{r.stderr}")
    # Never trust the harness without its own checks passing first
    r = subprocess.run([str(BIN), "--selftest"], capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(f"harness selftest FAILED, refusing to sweep:\n{r.stdout}")
    print(f"harness built and self-checked ({r.stdout.strip().splitlines()[-1]})")


def header() -> list:
    return subprocess.run([str(BIN), "--header"], capture_output=True, text=True
                          ).stdout.strip().split(",")


def fly(mass: float, kp: float, kd: float) -> dict:
    """One run. Trim defaults to this mass's true weight inside the harness."""
    out = subprocess.run(
        [str(BIN), "--csv", "--mass", str(mass), "--kp", str(kp), "--kd", str(kd),
         "--thrust", str(THRUST_N), "--gravity", str(GRAVITY),
         "--target", str(TARGET_M), "--horizon", str(HORIZON_S)],
        capture_output=True, text=True, check=True).stdout.strip()
    row = dict(zip(header(), out.split(",")))
    return {k: (float(v) if "." in v or "e" in v.lower() or k.endswith("_m")
                or k.endswith("_s") or k in ("mass_kg", "kp", "kd", "hover_pct",
                                             "thrust_n", "max_valve", "min_valve")
                else int(v)) for k, v in row.items()}


def accepted(r: dict, max_over_m: float = None) -> bool:
    return (r["settled"] == 1 and r["diverged"] == 0
            and r["dyn_overshoot_m"] <= (MAX_DYN_OVERSHOOT_M if max_over_m is None
                                         else max_over_m)
            and r["reversals"] <= MAX_REVERSALS
            and r["tail_ripple_m"] <= MAX_TAIL_RIPPLE_M)


def pareto(rows: list) -> list:
    """Fastest gains valid at EVERY mass, for a range of overshoot budgets.

    Worth printing even though a strict no-overshoot rule was asked for, because the
    trade is a cliff rather than a gradient: on this plant, going from a 5 mm budget to
    10 mm takes worst-case settling from 10.9 s to 1.1 s. That is a 10x speed-up for
    10 mm of ring - 2 % of a 0.5 m step, and well inside the range sensor's own noise -
    so it is a decision worth surfacing rather than burying.
    """
    from collections import defaultdict
    by_pair = defaultdict(list)
    for r in rows:
        by_pair[(r["kp"], r["kd"])].append(r)
    out = []
    for budget in (0.001, 0.002, 0.005, 0.010, 0.020, 0.050):
        best = None
        for (kp, kd), runs in by_pair.items():
            if len(runs) < len(MASSES):
                continue
            if all(accepted(r, budget) for r in runs):
                worst = max(r["settle_s"] for r in runs)
                if best is None or worst < best["worst_settle_s"]:
                    best = {"budget_m": budget, "kp": kp, "kd": kd,
                            "worst_settle_s": worst,
                            "worst_overshoot_m": max(r["dyn_overshoot_m"] for r in runs),
                            "max_valve": max(r["max_valve"] for r in runs),
                            "max_sat_hi_s": max(r["sat_hi_s"] for r in runs)}
        if best:
            out.append(best)
    return out


def zeta(kp: float, kd: float, m: float) -> float:
    return kd / 2 * math.sqrt(THRUST_N / (100 * m * kp))


def wn(kp: float, m: float) -> float:
    return math.sqrt(THRUST_N * kp / (100 * m))


def settle_estimate(kp: float, kd: float, m: float) -> float:
    """4 time constants of the SLOWEST closed-loop pole.

    NOT 4/(zeta*wn): that is the under-damped formula and it is badly wrong once the
    loop is over-damped, which is exactly where a no-overshoot rule pushes the gains.
    s^2 + (F*kd/100m) s + (F*kp/100m) = 0, so for zeta > 1 the two real poles split and
    the SLOW one dominates - adding kd then makes the response slower, not faster.
    Measured: kp 27 / kd 80.5 has a slow pole at tau 2.97 s and settles in 6.4 s, while
    4/(zeta*wn) claimed 0.10 s - a 64x error that made over-damped gains look optimal.
    """
    a = THRUST_N * kd / (100 * m)
    b = THRUST_N * kp / (100 * m)
    disc = a * a - 4 * b
    slow = (a - math.sqrt(disc)) / 2 if disc >= 0 else a / 2
    return 4.0 / slow if slow > 0 else float("inf")


def sweep(kps, kds, rows, label) -> dict:
    """Fly every (mass, kp, kd). Returns {(kp,kd): [per-mass rows]}."""
    pairs = {}
    total = len(kps) * len(kds) * len(MASSES)
    n = 0
    for kp in kps:
        for kd in kds:
            runs = []
            for m in MASSES:
                r = fly(m, kp, kd)
                r["pass"] = label
                rows.append(r)
                runs.append(r)
                n += 1
            pairs[(kp, kd)] = runs
        print(f"  {label}: kp={kp:<6g} {n}/{total} runs", flush=True)
    return pairs


def survivors(pairs: dict) -> list:
    """Pairs accepted at EVERY mass, sorted by worst-case settling time."""
    out = []
    for (kp, kd), runs in pairs.items():
        if all(accepted(r) for r in runs):
            worst = max(r["settle_s"] for r in runs)
            binding = max(runs, key=lambda r: r["settle_s"])["mass_kg"]
            out.append({"kp": kp, "kd": kd, "worst_settle_s": worst,
                        "binding_mass_kg": binding,
                        "worst_pole_settle_s": max(settle_estimate(kp, kd, m)
                                                   for m in MASSES),
                        "max_dyn_overshoot_m": max(r["dyn_overshoot_m"] for r in runs),
                        "max_reversals": max(r["reversals"] for r in runs),
                        "max_sat_hi_s": max(r["sat_hi_s"] for r in runs),
                        "quant_limit_m": 0.5 / kp})
    return sorted(out, key=lambda d: d["worst_settle_s"])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--coarse-only", action="store_true")
    ap.add_argument("--plot", action="store_true", help="write gain_sweep.png")
    args = ap.parse_args()

    build()
    rows = []

    print(f"\ncoarse pass: {len(COARSE_KP)}x{len(COARSE_KD)} gains x {len(MASSES)} masses")
    coarse = sweep(COARSE_KP, COARSE_KD, rows, "coarse")
    surv = survivors(coarse)
    print(f"  {len(surv)}/{len(coarse)} gain pairs accepted at all {len(MASSES)} masses")

    fine = {}
    if surv and not args.coarse_only:
        best = surv[0]
        kp0, kd0 = best["kp"], best["kd"]
        kps = sorted({round(kp0 * f, 2) for f in (0.75, 0.9, 1.0, 1.1, 1.25, 1.45)})
        kds = sorted({round(kd0 * f, 2) for f in (0.6, 0.8, 0.9, 1.0, 1.15, 1.35)})
        print(f"\nfine pass around kp={kp0} kd={kd0}: {len(kps)}x{len(kds)} gains")
        fine = sweep(kps, kds, rows, "fine")
        surv = survivors({**coarse, **fine})
        print(f"  {len(surv)} accepted overall")

    # ---- write the data ----
    csv_path = HERE / "gain_sweep.csv"
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"\nwrote {len(rows)} runs -> {csv_path.name}")

    # ---- the report ----
    print("\n" + "=" * 78)
    print(f"PD GAIN SWEEP  |  {len(MASSES)} masses {MASSES[0]}-{MASSES[-1]} kg  |  "
          f"Earth {GRAVITY} m/s^2  |  {THRUST_N} N linear valve")
    print("=" * 78)
    print(f"accept: dyn overshoot <= {MAX_DYN_OVERSHOOT_M*1000:.0f} mm, "
          f"reversals <= {MAX_REVERSALS}, tail ripple <= {MAX_TAIL_RIPPLE_M*1000:.0f} mm, "
          f"settled within {HORIZON_S:.0f} s")

    if not surv:
        print("\nNO gain pair was accepted at every mass. Per-mass best effort:")
        for m in MASSES:
            best = min((r for r in rows if r["mass_kg"] == m and accepted(r)),
                       key=lambda r: r["settle_s"], default=None)
            if best:
                print(f"  {m:.1f} kg: kp {best['kp']:g} kd {best['kd']:g} "
                      f"settle {best['settle_s']:.2f} s")
            else:
                print(f"  {m:.1f} kg: nothing accepted")
        return

    print(f"\nRECOMMENDED  pd_kp = {surv[0]['kp']:g}   pd_kd = {surv[0]['kd']:g}")
    w0 = surv[0]
    print(f"  worst-case settling {w0['worst_settle_s']:.2f} s, at {w0['binding_mass_kg']:.1f} kg")
    print(f"  worst dynamic overshoot {w0['max_dyn_overshoot_m']*1000:.1f} mm, "
          f"worst reversals {w0['max_reversals']}")
    print(f"  altitude hold floor 0.5/kp = {w0['quant_limit_m']*1000:.0f} mm "
          f"(integer valve percent, no integrator)")
    if w0["max_sat_hi_s"] > 0.05:
        print(f"  NOTE saturates at 100 % for up to {w0['max_sat_hi_s']:.2f} s: "
              f"thrust-limited, not damping-limited")

    print(f"\ntop {min(8, len(surv))} by worst-case settling time:")
    print(f"  {'kp':>6} {'kd':>6} {'worst s':>8} {'at kg':>6} {'zeta@1.2':>9} "
          f"{'dynover mm':>11} {'hold mm':>8}")
    for s in surv[:8]:
        print(f"  {s['kp']:6g} {s['kd']:6g} {s['worst_settle_s']:8.2f} "
              f"{s['binding_mass_kg']:6.1f} {zeta(s['kp'], s['kd'], 1.2):9.2f} "
              f"{s['max_dyn_overshoot_m']*1000:11.2f} {s['quant_limit_m']*1000:8.0f}")

    print(f"\nper-mass behaviour at the recommended gains:")
    print(f"  {'mass':>6} {'trim %':>7} {'settle s':>9} {'peak m':>8} {'steady m':>9} "
          f"{'dynover mm':>11} {'rev':>4} {'zeta':>6}")
    for r in sorted((x for x in rows if x["kp"] == w0["kp"] and x["kd"] == w0["kd"]),
                    key=lambda x: x["mass_kg"]):
        print(f"  {r['mass_kg']:6.1f} {r['hover_pct']:7.2f} {r['settle_s']:9.2f} "
              f"{r['peak_m']:8.4f} {r['steady_z_m']:9.4f} "
              f"{r['dyn_overshoot_m']*1000:11.2f} {r['reversals']:4d} "
              f"{zeta(r['kp'], r['kd'], r['mass_kg']):6.2f}")

    # Analytic cross-check: the closed form should predict the measurement
    print(f"\nanalytic check: 4 time constants of the slowest closed-loop pole")
    for m in (MASSES[0], MASSES[len(MASSES) // 2], MASSES[-1]):
        z = zeta(w0["kp"], w0["kd"], m)
        pred = settle_estimate(w0["kp"], w0["kd"], m)
        meas = next(r["settle_s"] for r in rows
                    if r["mass_kg"] == m and r["kp"] == w0["kp"] and r["kd"] == w0["kd"])
        ratio = meas / pred if pred > 0 else float("nan")
        print(f"  {m:.1f} kg: zeta {z:.2f} -> predicted {pred:.2f} s, measured {meas:.2f} s "
              f"({ratio:.2f}x)")

    # ---- the speed/overshoot trade, which is a cliff on this plant ----
    pf = pareto(rows)
    if pf:
        print(f"\nspeed vs overshoot - fastest gains valid at ALL {len(MASSES)} masses:")
        print(f"  {'budget':>8} {'kp':>7} {'kd':>7} {'worst settle':>13} "
              f"{'worst over':>11} {'peak valve':>11}")
        for q in pf:
            print(f"  {q['budget_m']*1000:6.0f}mm {q['kp']:7g} {q['kd']:7g} "
                  f"{q['worst_settle_s']:12.2f}s {q['worst_overshoot_m']*1000:10.1f}mm "
                  f"{q['max_valve']:10.0f}%")
        strict = next((q for q in pf if q["budget_m"] <= MAX_DYN_OVERSHOOT_M), None)
        loose = pf[-1]
        if strict and loose["worst_settle_s"] < 0.5 * strict["worst_settle_s"]:
            print(f"\n  NOTE relaxing the overshoot budget from "
                  f"{strict['budget_m']*1000:.0f} mm to {loose['budget_m']*1000:.0f} mm "
                  f"takes worst-case settling from {strict['worst_settle_s']:.1f} s to "
                  f"{loose['worst_settle_s']:.1f} s "
                  f"({strict['worst_settle_s']/loose['worst_settle_s']:.0f}x faster).")
            if loose["max_valve"] > 90:
                print(f"  Those faster gains reach {loose['max_valve']:.0f} % valve, "
                      f"so they are near the thrust limit at the heavy end.")

    (HERE / "gain_sweep.json").write_text(json.dumps(
        {"plant": {"gravity": GRAVITY, "thrust_n": THRUST_N, "valve": "linear, no deadband",
                   "target_m": TARGET_M, "trim": "per mass, m*g/thrust*100"},
         "masses_kg": MASSES, "accept": {"max_dyn_overshoot_m": MAX_DYN_OVERSHOOT_M,
                                         "max_reversals": MAX_REVERSALS,
                                         "max_tail_ripple_m": MAX_TAIL_RIPPLE_M},
         "recommended": surv[0], "all_survivors": surv,
         "speed_vs_overshoot": pf}, indent=2))
    print(f"\nwrote gain_sweep.json")

    if args.plot:
        make_plot(rows, surv[0])


def make_plot(rows, best) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    kps = sorted({r["kp"] for r in rows if r["pass"] == "coarse"})
    kds = sorted({r["kd"] for r in rows if r["pass"] == "coarse"})
    fig, axes = plt.subplots(1, 3, figsize=(16, 5))

    # feasibility count per (kp,kd)
    grid = np.full((len(kds), len(kps)), np.nan)
    for i, kd in enumerate(kds):
        for j, kp in enumerate(kps):
            runs = [r for r in rows if r["kp"] == kp and r["kd"] == kd
                    and r["pass"] == "coarse"]
            if runs:
                grid[i, j] = sum(accepted(r) for r in runs)
    im = axes[0].imshow(grid, origin="lower", aspect="auto", cmap="viridis",
                        extent=(-0.5, len(kps) - 0.5, -0.5, len(kds) - 0.5))
    axes[0].set_xticks(range(len(kps)), [f"{k:g}" for k in kps])
    axes[0].set_yticks(range(len(kds)), [f"{k:g}" for k in kds])
    axes[0].set_xlabel("pd_kp"); axes[0].set_ylabel("pd_kd")
    axes[0].set_title(f"masses accepted (of {len(MASSES)})")
    plt.colorbar(im, ax=axes[0])

    # settling time vs mass at the winner
    sel = sorted((r for r in rows if r["kp"] == best["kp"] and r["kd"] == best["kd"]),
                 key=lambda r: r["mass_kg"])
    axes[1].plot([r["mass_kg"] for r in sel], [r["settle_s"] for r in sel], "o-")
    axes[1].set_xlabel("mass (kg)"); axes[1].set_ylabel("settling time (s)")
    axes[1].set_title(f"kp={best['kp']:g} kd={best['kd']:g}")
    axes[1].grid(alpha=0.3)

    # steady state vs setpoint, showing the quantisation floor
    axes[2].axhline(TARGET_M, color="k", ls="--", lw=1, label="setpoint")
    axes[2].plot([r["mass_kg"] for r in sel], [r["steady_z_m"] for r in sel], "o-",
                 label="steady altitude")
    axes[2].fill_between([r["mass_kg"] for r in sel],
                         TARGET_M - best["quant_limit_m"], TARGET_M + best["quant_limit_m"],
                         alpha=0.2, label=f"+/-0.5/kp = {best['quant_limit_m']*1000:.0f} mm")
    axes[2].set_xlabel("mass (kg)"); axes[2].set_ylabel("altitude (m)")
    axes[2].set_title("integer-valve hold floor"); axes[2].legend(); axes[2].grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(HERE / "gain_sweep.png", dpi=110)
    print(f"wrote gain_sweep.png")


if __name__ == "__main__":
    main()
