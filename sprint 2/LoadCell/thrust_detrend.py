#!/usr/bin/env python3
"""Remove the mass-loss trend from a load-cell thrust run.

The run must be: valve closed -> valve open (thrust) -> valve closed. The two
closed segments give the system's weight before and after the burn; the drop
between them is propellant that left. This subtracts that off so what remains
is thrust.

Model
    Mass leaves the system only while the valve is open, at a constant rate
    (the "approximately linear" assumption). So the baseline is

        flat at the opening weight   while the valve is shut, before the burn
        ramping straight down        while the valve is open
        flat at the closing weight   while the valve is shut, after the burn

    With several open periods in one run, the ramp accumulates across them and
    holds level in the closed gaps between -- mass only leaves while flowing.

    Everything in the before/after difference is attributed to mass loss. The
    rig also has sensor drift and load-cell creep, which this does NOT separate
    out; doing that needs closed-valve runs long enough to characterise them.
    Until then, read the result as "thrust, with the mass trend removed" and
    treat the residual report below as the honest error bar.

Valve-open detection is automatic: a hysteresis threshold set from the noise of
the closed-valve signal, short gaps bridged, brief spikes dropped. Override it
with --burn T0 T1 when the automatic choice is wrong.

Usage
    python3 thrust_detrend.py run.csv
    python3 thrust_detrend.py run.csv --burn 25.6 39.9
    python3 thrust_detrend.py run.csv --no-plot

Writes <name>_detrended.csv and <name>_detrended.png next to the input.
"""

import argparse
import os
import sys

import numpy as np

G = 9.804  # local gravity, for turning a weight step into a propellant mass

# Detection tuning
ENTER_K = 8.0        # enter "open" at this many noise sigmas above the closed level
EXIT_K = 3.0         # stay open until it falls back to this many (hysteresis)
ENTER_FRAC = 0.10    # ...or this fraction of the signal's full span, whichever is larger
EXIT_FRAC = 0.04
MERGE_S = 0.75       # bridge closed gaps shorter than this (sputter, not a valve close)
MIN_BURN_S = 0.30    # discard "open" stretches shorter than this (spikes)
BASELINE_WIN_S = 20.0  # window for the rolling closed-valve level

_trapz = getattr(np, 'trapezoid', None) or np.trapz


# ----------------------------------------------------------------- input

def read_run(path):
    """Returns (t_s, force_N, header_lines). Unparsable rows are skipped."""
    t, f, header = [], [], []
    with open(path, newline='') as fh:
        for line in fh:
            s = line.strip()
            if s.startswith('#'):
                header.append(s)
                continue
            if not s or s.startswith('millis'):
                continue
            parts = s.split(',')
            if len(parts) < 4:
                continue
            try:
                t.append(int(parts[0]) / 1000.0)
                f.append(float(parts[3]))
            except ValueError:
                continue
    if len(t) < 20:
        sys.exit('%s: only %d usable rows -- is this a load-cell CSV?' % (path, len(t)))
    t = np.asarray(t, dtype=float)
    f = np.asarray(f, dtype=float)
    good = ~np.isnan(f)
    if not good.any():
        sys.exit('%s: force_N is all nan. The run was logged without --grams, so it has\n'
                 'no calibration and cannot be corrected in newtons.' % path)
    t, f = t[good], f[good]
    order = np.argsort(t)
    t, f = t[order], f[order]
    return t - t[0], f, header


# ------------------------------------------------- valve-open detection

def _closed_level_and_noise(f, win):
    """Robust closed-valve level and noise, tracked as a rolling local baseline.

    The closed level is not one number: mass loss means the system weighs less
    after the burn than before, so a single median over the whole record sits
    between the two and the pre-burn samples look "high". Instead take a rolling
    low quantile, which follows the closed level wherever it currently is and
    steps down across the burn.

    Returns (level_per_sample, sigma). Noise is the MAD of the signal about that
    rolling level, over the samples at or below it (i.e. not during thrust).
    """
    n = len(f)
    win = max(5, min(int(win), n))
    half = win // 2
    pad = np.pad(f, (half, half), mode='edge')
    # Rolling 20th percentile: low enough to ignore thrust, high enough to be stable.
    level = np.empty(n)
    for i in range(n):
        level[i] = np.percentile(pad[i:i + win], 20)
    resid = f - level
    low = resid[resid <= 0]
    if len(low) < 5:
        low = resid
    mad = float(np.median(np.abs(low - np.median(low))))
    sigma = 1.4826 * mad
    if sigma <= 0:
        sigma = float(np.std(low)) or 1e-6
    return level, sigma


def _hysteresis(f, enter, exit_):
    """Schmitt trigger against per-sample thresholds."""
    mask = np.zeros(len(f), dtype=bool)
    is_open = False
    for i, v in enumerate(f):
        if not is_open and v >= enter[i]:
            is_open = True
        elif is_open and v < exit_[i]:
            is_open = False
        mask[i] = is_open
    return mask


def detect_open(t, f):
    """Boolean mask of 'valve open', plus the thresholds used.

    Two passes. The first uses a rolling low quantile, which finds the burn but
    creeps up inside a burn longer than its own window, so a long burn can come
    back split. The second rebuilds the closed-valve level the way the physics
    says it behaves -- flat, stepping down only while open -- and re-thresholds
    against that, which holds across a burn of any length.
    """
    rate = len(t) / max(t[-1] - t[0], 1e-9)
    level, sigma = _closed_level_and_noise(f, win=int(rate * BASELINE_WIN_S))
    span = float(np.max(f - level))
    m_enter = max(ENTER_K * sigma, ENTER_FRAC * span)
    m_exit = max(EXIT_K * sigma, EXIT_FRAC * span)

    mask = _hysteresis(f, level + m_enter, level + m_exit)
    mask = _drop_short(t, _bridge_gaps(t, mask, MERGE_S), MIN_BURN_S)

    # Second pass: a flat-ramp-flat closed level from the rough window's outside.
    idx = np.nonzero(mask)[0]
    if len(idx):
        first, last = int(idx[0]), int(idx[-1])
        pre, post = f[:first], f[last + 1:]
        if len(pre) >= 5 and len(post) >= 5:
            base, _ = build_baseline(t, f, mask)
            mask2 = _hysteresis(f, base + m_enter, base + m_exit)
            mask2 = _drop_short(t, _bridge_gaps(t, mask2, MERGE_S), MIN_BURN_S)
            if mask2.any():
                idx2 = np.nonzero(mask2)[0]
                # Keep it only if it still has closed valve on both sides.
                if int(idx2[0]) > 0 and int(idx2[-1]) < len(t) - 1:
                    mask = mask2
                    level = base

    thr = dict(closed_level=float(np.median(level)), noise=sigma,
               enter=float(np.median(level + m_enter)),
               exit=float(np.median(level + m_exit)),
               margin_enter=m_enter, margin_exit=m_exit)
    return mask, thr


def _runs(mask, value):
    """Yield (start, stop_inclusive) index pairs where mask == value."""
    i, n = 0, len(mask)
    while i < n:
        if mask[i] == value:
            j = i
            while j + 1 < n and mask[j + 1] == value:
                j += 1
            yield i, j
            i = j + 1
        else:
            i += 1


def _bridge_gaps(t, mask, max_s):
    out = mask.copy()
    for a, b in _runs(mask, False):
        if a == 0 or b == len(mask) - 1:   # leading/trailing closed stretch: keep
            continue
        if t[b] - t[a] <= max_s:
            out[a:b + 1] = True
    return out


def _drop_short(t, mask, min_s):
    out = mask.copy()
    for a, b in _runs(mask, True):
        if t[b] - t[a] < min_s:
            out[a:b + 1] = False
    return out


def mask_from_window(t, t0, t1):
    m = np.zeros(len(t), dtype=bool)
    m[(t >= t0) & (t <= t1)] = True
    return m


# ------------------------------------------------------------- baseline

def build_baseline(t, f, open_mask):
    """Flat - ramp - flat baseline. Returns (baseline, info)."""
    idx = np.nonzero(open_mask)[0]
    first, last = int(idx[0]), int(idx[-1])

    pre_f = f[:first]
    post_f = f[last + 1:]
    pre_level = float(np.median(pre_f))
    post_level = float(np.median(post_f))
    shift = post_level - pre_level

    # Fraction of the propellant gone by each sample: cumulative open time,
    # normalised. Flat wherever the valve is shut, including gaps between bursts.
    dt = np.gradient(t)
    open_time = np.cumsum(np.where(open_mask, dt, 0.0))
    total_open = float(open_time[-1])
    frac = open_time / total_open if total_open > 0 else np.zeros_like(t)

    baseline = pre_level + shift * frac
    info = dict(pre_level=pre_level, post_level=post_level, shift=shift,
                pre_n=len(pre_f), post_n=len(post_f),
                pre_noise=float(np.std(pre_f)) if len(pre_f) > 1 else float('nan'),
                post_noise=float(np.std(post_f)) if len(post_f) > 1 else float('nan'),
                open_s=total_open, first=first, last=last)
    return baseline, info


# -------------------------------------------------------------- outputs

def write_csv(path, t, raw, baseline, corrected, open_mask, header, info):
    with open(path, 'w', newline='') as fh:
        for h in header:
            fh.write(h + '\n')
        fh.write('# detrended by thrust_detrend.py (linear mass loss, open-time ramp)\n')
        fh.write('# closed_level_before_N=%.4f\n' % info['pre_level'])
        fh.write('# closed_level_after_N=%.4f\n' % info['post_level'])
        fh.write('# mass_loss_step_N=%.4f\n' % info['shift'])
        fh.write('# valve_open_s=%.3f\n' % info['open_s'])
        fh.write('t_s,force_raw_N,baseline_N,force_corrected_N,valve_open\n')
        for i in range(len(t)):
            fh.write('%.3f,%.4f,%.4f,%.4f,%d\n'
                     % (t[i], raw[i], baseline[i], corrected[i], 1 if open_mask[i] else 0))


def make_plot(path, t, raw, baseline, corrected, open_mask, info, thr):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7.5), sharex=True)
    bursts = list(_runs(open_mask, True))

    ax1.plot(t, raw, lw=0.8, color='#777777', label='raw force_N')
    ax1.plot(t, baseline, lw=1.6, color='#c1272d', ls='--', label='mass-loss baseline')
    ax1.axhline(thr['enter'], lw=0.7, color='#888888', ls=':',
                label='open threshold %.2f N' % thr['enter'])
    for k, (a, b) in enumerate(bursts):
        ax1.axvspan(t[a], t[b], color='#ffd27f', alpha=0.35,
                    label='valve open' if k == 0 else None)
    ax1.set_ylabel('force (N)')
    ax1.set_title('Raw signal and mass-loss baseline  (step %+.3f N over %.1f s open)'
                  % (info['shift'], info['open_s']))
    ax1.legend(loc='best', fontsize=9)
    ax1.grid(alpha=0.3)

    ax2.plot(t, corrected, lw=0.8, color='#1f6fb4', label='corrected thrust')
    ax2.axhline(0, lw=0.8, color='black', alpha=0.5)
    for a, b in bursts:
        ax2.axvspan(t[a], t[b], color='#ffd27f', alpha=0.35)
    burn = corrected[open_mask]
    ax2.axhline(float(np.mean(burn)), lw=1.2, color='#1f6fb4', ls=':',
                label='mean while open %.3f N' % float(np.mean(burn)))
    ax2.set_xlabel('time (s)')
    ax2.set_ylabel('thrust (N)')
    ax2.set_title('Mass-loss trend removed')
    ax2.legend(loc='best', fontsize=9)
    ax2.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


# ----------------------------------------------------------------- main

def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__.split('\n\n')[0],
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', help='load-cell CSV from LoadCellLogging.py')
    ap.add_argument('--burn', nargs=2, type=float, metavar=('T0', 'T1'),
                    help='force the valve-open window, in seconds')
    ap.add_argument('--no-plot', action='store_true')
    ap.add_argument('--out', default=None,
                    help='output basename (default: <input>_detrended)')
    args = ap.parse_args(argv)

    t, f, header = read_run(args.csv)
    rate = len(t) / max(t[-1], 1e-9)

    if args.burn:
        open_mask = mask_from_window(t, args.burn[0], args.burn[1])
        thr = dict(closed_level=float('nan'), noise=float('nan'),
                   enter=float('nan'), exit=float('nan'))
        if not open_mask.any():
            sys.exit('--burn %.3f %.3f selects no samples (record is 0 - %.1f s).'
                     % (args.burn[0], args.burn[1], t[-1]))
    else:
        open_mask, thr = detect_open(t, f)
        if not open_mask.any():
            print('No valve-open period found: nothing rose clearly above the closed-valve')
            print('noise (threshold %.3f N, closed level %.3f N, noise %.4f N).'
                  % (thr['enter'], thr['closed_level'], thr['noise']))
            print('If this run does contain a burn, set it manually: --burn T0 T1')
            return 1

    idx = np.nonzero(open_mask)[0]
    first, last = int(idx[0]), int(idx[-1])
    if first == 0 or last == len(t) - 1:
        print('ERROR: the valve-open period touches %s of the record, so there is no'
              % ('the start' if first == 0 else 'the end'))
        print('       closed-valve segment on that side to weigh the system against.')
        print('       Re-record with the valve shut before AND after the burn, or pass')
        print('       --burn T0 T1 to exclude the edge.')
        return 1

    baseline, info = build_baseline(t, f, open_mask)
    corrected = f - baseline
    bursts = list(_runs(open_mask, True))

    print('file              : %s' % os.path.basename(args.csv))
    print('samples           : %d over %.1f s (%.0f Hz)' % (len(t), t[-1], rate))
    if np.isfinite(thr['enter']):
        print('closed level      : %+.4f N   (noise %.4f N)'
              % (thr['closed_level'], thr['noise']))
        print('open threshold    : %.4f N enter / %.4f N exit' % (thr['enter'], thr['exit']))
    print()
    print('valve open        : %d period%s, %.2f s total'
          % (len(bursts), '' if len(bursts) == 1 else 's', info['open_s']))
    for k, (a, b) in enumerate(bursts, 1):
        seg = corrected[a:b + 1]
        print('  %d: %7.2f - %7.2f s  (%6.2f s)  mean %8.4f N  peak %8.4f N  impulse %9.4f N-s'
              % (k, t[a], t[b], t[b] - t[a], float(np.mean(seg)), float(np.max(seg)),
                 float(_trapz(seg, t[a:b + 1]))))
    print()
    print('closed segments   : before %d samples, after %d samples'
          % (info['pre_n'], info['post_n']))
    print('  weight before   : %+.4f N   (noise %.4f N)' % (info['pre_level'], info['pre_noise']))
    print('  weight after    : %+.4f N   (noise %.4f N)' % (info['post_level'], info['post_noise']))
    print('  mass-loss step  : %+.4f N  -> %.2f g of propellant'
          % (info['shift'], abs(info['shift']) / G * 1000.0))
    if info['open_s'] > 0:
        print('  implied mdot    : %.3f g/s while open' % (abs(info['shift']) / G * 1000.0
                                                           / info['open_s']))
    if info['shift'] > 0:
        print('  NOTE: the system got HEAVIER. That is not mass loss -- suspect drift,')
        print('        creep, or a thermal shift. The correction below is not meaningful.')
    print()

    burn = corrected[open_mask]
    raw_burn = f[open_mask]
    print('CORRECTED THRUST (valve open)')
    print('  mean            : %.4f N' % float(np.mean(burn)))
    print('  peak            : %.4f N' % float(np.max(burn)))
    print('  total impulse   : %.4f N-s' % float(_trapz(burn, t[open_mask])))
    print('  std             : %.4f N' % float(np.std(burn)))
    print('  uncorrected mean: %.4f N  (difference %+.4f N, %+.1f%%)'
          % (float(np.mean(raw_burn)), float(np.mean(burn) - np.mean(raw_burn)),
             100.0 * (np.mean(burn) - np.mean(raw_burn)) / max(abs(np.mean(raw_burn)), 1e-9)))

    # The closed segments should sit at zero after correction. Whatever they do
    # instead is the error this model leaves behind -- mostly drift and creep.
    pre_res = corrected[:first]
    post_res = corrected[last + 1:]
    worst = max(abs(float(np.mean(pre_res))), abs(float(np.mean(post_res))))
    print()
    print('RESIDUAL (closed segments, should be ~0)')
    print('  before          : %+.4f N' % float(np.mean(pre_res)))
    print('  after           : %+.4f N' % float(np.mean(post_res)))
    print('  -> treat +/-%.3f N as the uncertainty floor on the thrust above (%.1f%% of mean)'
          % (worst, 100.0 * worst / max(abs(np.mean(burn)), 1e-9)))

    if info['pre_n'] < 50 or info['post_n'] < 50:
        print()
        print('WARNING: only %d / %d closed-valve samples (before / after). The weight step'
              % (info['pre_n'], info['post_n']))
        print('         is read straight off these, so short segments make it noisy.')
        print('         Aim for 30 s of settled closed-valve data on each side.')

    base = args.out or os.path.splitext(args.csv)[0] + '_detrended'
    write_csv(base + '.csv', t, f, baseline, corrected, open_mask, header, info)
    print()
    print('wrote %s.csv' % base)
    if not args.no_plot:
        make_plot(base + '.png', t, f, baseline, corrected, open_mask, info, thr)
        print('wrote %s.png' % base)
    return 0


if __name__ == '__main__':
    sys.exit(main())
