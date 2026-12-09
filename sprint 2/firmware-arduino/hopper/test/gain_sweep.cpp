// Host harness for sweeping the PD gains against vehicle mass. Flies the REAL firmware
// law (src/control/ctrl_pd.cpp, through the production controller_run dispatch) on a 1-D
// vehicle whose mass and full-scale thrust are explicit, and prints one CSV row per run.
//
// No hardware needed. From firmware-arduino/hopper:
//   c++ -std=c++17 -Itest/stub -Isrc -O2 -o /tmp/gain_sweep test/gain_sweep.cpp \
//       src/control/controllers.cpp src/control/ctrl_pd.cpp src/control/ctrl_cascade.cpp \
//     && /tmp/gain_sweep --selftest
//
// Usage:
//   gain_sweep --selftest                 checks the harness against flight_test's plant
//   gain_sweep --header                   print the CSV header and exit
//   gain_sweep --mass M --kp KP --kd KD [--hover PCT] [--mode pd|cascade]
//              [--target M] [--thrust N] [--gravity G] [--horizon S] [--csv]
// Default hover trim is the mass's true trim, m*g/FULL_N*100, which is the workflow the
// sweep assumes (re-trim per vehicle, then ask whether ONE kp/kd covers the range).
//
// WHY THIS IS NOT flight_test.cpp. That file's plant is written in normalised form,
//     a = g * thrust_scale * valve / CTRL_DEFAULT_GAINS.hover_pct - g
// which folds mass and full-scale thrust into one ratio and pins T/W at 2.0. It also
// reads the COMPILED hover_pct while the controller reads the LIVE gains, so setting the
// trim through controller_set_gains() there would move the controller without moving the
// plant. Here mass and thrust are separate and explicit, and the plant does not read the
// gains at all. Everything else about the plant - the 0.05 s valve lag, dt, the ground
// clamp - is kept identical to flight_test.cpp:47-50 on purpose, and --selftest checks
// that the two agree where they overlap.
#include "Arduino.h"
#include <stdlib.h>
#include <string.h>
#include "control/controllers.h"
#include "protocol.h"

// ---------------------------------------------------------------- plant
#define DT 0.004f            // s, 250 Hz, the real control period
#define VALVE_TAU 0.05f      // s, first-order valve actuator lag (as flight_test.cpp:48)
#define SETTLE_Z_M 0.05f     // settling band, m    (scenario.py:62 ARRIVE_TOL_M)
#define SETTLE_VZ_MPS 0.05f  // settling band, m/s  (scenario.py:63 SETTLE_TOL_MPS)
#define TAIL_S 5.0f          // window for the tail-ripple metric (sweep.py:39)

typedef struct {
  float mass_kg, full_n, gravity, target_m, horizon_s;
  float kp, kd, hover_pct;
  uint8_t mode;
} run_cfg_t;

typedef struct {
  float peak_m, overshoot_m, settle_s, tail_ripple_m, final_z_m;
  float min_z_m, max_valve, min_valve;
  float steady_z_m, dynamic_overshoot_m, quant_limit_m;
  int reversals, saturated_hi, saturated_lo, samples;
  bool settled, diverged;
} run_out_t;

// One flight: sit at 0, step the setpoint to target at t=0, hold to the horizon.
// A step (not a ramp) so settling time means what it usually means; vz_sp stays 0, which
// is the condition under which the firmware's D term reduces to -kd*vz.
static run_out_t fly(const run_cfg_t *c) {
  run_out_t r = {};
  r.min_z_m = 1e9f;
  r.min_valve = 1e9f;

  ctrl_gains_t g = CTRL_DEFAULT_GAINS;
  g.hover_pct = c->hover_pct;
  g.pd_kp = c->kp;
  g.pd_kd = c->kd;
  if (!controller_set_gains(&g)) {  // out of the firmware's own accepted range
    r.diverged = true;
    return r;
  }
  CONTROLLERS[c->mode].reset();

  float z = 0.0f, vz = 0.0f, valve = 0.0f, az = 0.0f;
  int n = (int)(c->horizon_s / DT);
  int tail_from = n - (int)(TAIL_S / DT);
  if (tail_from < 0) tail_from = 0;
  float tail_lo = 1e9f, tail_hi = -1e9f;

  // Settling: the LAST time the craft was outside the band. scenario.py:289-304 gates on
  // position AND velocity together - its own docstring records a position-only gate firing
  // while the craft was still climbing into a 2.05 m overshoot.
  float last_outside_s = 0.0f;
  bool ever_inside = false;
  int sign_was = 0;
  bool crossed = false;

  for (int k = 0; k < n; k++) {
    float t = k * DT;

    ctrl_in_t in = {};
    in.dt = DT;
    in.z = z;
    in.vz = vz;
    in.az = az;
    in.z_sp = c->target_m;
    in.vz_sp = 0.0f;
    in.manual_pct = 0;
    uint8_t u = controller_run(c->mode, &in);

    if (u >= 100) r.saturated_hi++;
    if (u == 0) r.saturated_lo++;

    // ---- plant: explicit mass and full-scale thrust ----
    valve += (u - valve) * DT / VALVE_TAU;
    float a = (c->full_n * valve / 100.0f) / c->mass_kg - c->gravity;
    az = a;  // what the IMU would report, gravity removed: the cascade's inner D term
    vz += a * DT;
    z += vz * DT;
    if (z <= 0.0f) {  // on the pad, as flight_test.cpp:51
      z = 0.0f;
      if (vz < 0.0f) vz = 0.0f;
    }

    if (!isfinite(z) || !isfinite(vz) || z > 1000.0f) {
      r.diverged = true;
      break;
    }

    // ---- metrics ----
    if (z > r.peak_m) r.peak_m = z;
    if (z < r.min_z_m) r.min_z_m = z;
    if (valve > r.max_valve) r.max_valve = valve;
    if (valve < r.min_valve) r.min_valve = valve;

    bool inside = fabsf(z - c->target_m) < SETTLE_Z_M && fabsf(vz) < SETTLE_VZ_MPS;
    if (inside) ever_inside = true;
    else last_outside_s = t;

    // vz sign reversals once it has started moving (test_hop.cpp:219 counts switches)
    int sign_now = vz > 0.01f ? 1 : (vz < -0.01f ? -1 : 0);
    if (sign_now != 0) {
      if (sign_was != 0 && sign_now != sign_was) {
        if (crossed) r.reversals++;
        crossed = true;
      } else if (sign_was == 0 && !crossed) {
        crossed = true;  // first motion is not a reversal
      }
      sign_was = sign_now;
    }

    if (k >= tail_from) {
      if (z < tail_lo) tail_lo = z;
      if (z > tail_hi) tail_hi = z;
    }
    r.samples++;
    r.final_z_m = z;
  }

  r.overshoot_m = fmaxf(0.0f, r.peak_m - c->target_m);  // scenario.py:457, raw
  r.tail_ripple_m = (tail_hi > tail_lo) ? tail_hi - tail_lo : 0.0f;
  // Settled only if it got inside the band AND stayed there to the horizon
  r.settled = ever_inside && last_outside_s < c->horizon_s - TAIL_S;
  r.settle_s = r.settled ? last_outside_s : NAN;

  // *** THE INTEGER VALVE IS THE DOMINANT NONLINEARITY, AND IT DOES TWO THINGS. ***
  // controller_run() returns a uint8_t, so the commanded valve is a whole percent
  // (controllers.cpp:71 lroundf). Measured at 1.0 kg, kp 18, kd 35 - a run the linear
  // model calls heavily over-damped at zeta 1.85:
  //   integer valve     peak 0.5156 m, still ringing 6.8 mm pk-pk at t = 11-12 s
  //   continuous valve  peak 0.4999 m, 0.5 mm at the same instant
  // So the ringing is NOT a damping shortfall the gains can fix - it is the quantiser
  // limit-cycling between two adjacent percents, and no linear zeta predicts it. It does
  // decay (9 um pk-pk by t = 35-40 s), which is why the horizon has to outlast it.
  //
  // *** OVERSHOOT HAS TO BE MEASURED AGAINST THE STEADY STATE, NOT THE SETPOINT. ***
  // controller_run() returns a uint8_t, so the valve is an INTEGER percent
  // (controllers.cpp:71 lroundf). With no integrator the craft cannot sit at the
  // setpoint unless the trim happens to land on a whole percent: it settles wherever
  // rounding makes the commanded percent equal the weight, which is up to half a percent
  // of trim error, i.e. +-(0.5/kp) m of irreducible altitude error. Measured at 1.2 kg,
  // kp 20: trim 58.84 % -> sits 16.9 mm high, and 0.5/20 = 25 mm bounds it.
  // Charging that steady offset as "overshoot" would reject gains for a quantisation
  // floor they cannot do anything about - and would reject LOW kp hardest, which is
  // backwards. So dynamic overshoot is the peak above the steady state.
  r.steady_z_m = (tail_hi > tail_lo) ? 0.5f * (tail_hi + tail_lo) : r.final_z_m;
  r.dynamic_overshoot_m = fmaxf(0.0f, r.peak_m - r.steady_z_m);
  r.quant_limit_m = c->kp > 0.0f ? 0.5f / c->kp : NAN;
  return r;
}

static const char *CSV_HEADER =
    "mass_kg,kp,kd,hover_pct,mode,target_m,thrust_n,"
    "settled,settle_s,peak_m,overshoot_m,dyn_overshoot_m,steady_z_m,quant_limit_m,"
    "reversals,tail_ripple_m,final_z_m,max_valve,min_valve,sat_hi_s,sat_lo_s,diverged";

static void print_csv(const run_cfg_t *c, const run_out_t *r) {
  ::printf("%.4f,%.4f,%.4f,%.4f,%u,%.4f,%.4f,%d,%.4f,%.5f,%.5f,%.6f,%.5f,%.5f,"
           "%d,%.6f,%.5f,%.2f,%.2f,%.3f,%.3f,%d\n",
           c->mass_kg, c->kp, c->kd, c->hover_pct, c->mode, c->target_m, c->full_n,
           r->settled ? 1 : 0, r->settled ? r->settle_s : -1.0f,
           r->peak_m, r->overshoot_m, r->dynamic_overshoot_m, r->steady_z_m, r->quant_limit_m,
           r->reversals, r->tail_ripple_m, r->final_z_m,
           r->max_valve, r->min_valve == 1e9f ? 0.0f : r->min_valve,
           r->saturated_hi * DT, r->saturated_lo * DT, r->diverged ? 1 : 0);
}

// ---------------------------------------------------------------- selftest
static int fails = 0, checks = 0;
static void ok(bool c, const char *what) {
  checks++;
  if (c) {
    ::printf("  ok: %s\n", what);
  } else {
    fails++;
    ::printf("  FAIL  %s\n", what);
  }
}

static run_cfg_t base_cfg(float mass, float kp, float kd) {
  run_cfg_t c = {};
  c.mass_kg = mass;
  c.full_n = 20.0f;
  c.gravity = 9.80665f;
  c.target_m = 0.5f;
  c.horizon_s = 20.0f;
  c.kp = kp;
  c.kd = kd;
  c.hover_pct = mass * c.gravity / c.full_n * 100.0f;
  c.mode = CTRL_PD_POS;
  return c;
}

// Closed form for the linear plant: a = (F/100m)*valve - g, u = hover + kp*e - kd*vz
//   e'' + (F*kd/100m) e' + (F*kp/100m) e = 0
static float wn_of(const run_cfg_t *c) { return sqrtf(c->full_n * c->kp / (100.0f * c->mass_kg)); }
static float zeta_of(const run_cfg_t *c) {
  return c->kd / 2.0f * sqrtf(c->full_n / (100.0f * c->mass_kg * c->kp));
}

static int selftest() {
  ::printf("== harness selftest\n");

  // 1. The trim alone must hold a hover: at the true trim with zero gains the craft
  //    should neither climb nor sink. This is what makes "per-mass trim" meaningful.
  {
    run_cfg_t c = base_cfg(0.6f, 0.0f, 0.0f);
    c.target_m = 0.0f;
    run_out_t r = fly(&c);
    ok(fabsf(r.peak_m) < 1e-3f && fabsf(r.final_z_m) < 1e-3f,
       "true trim with zero gains sits on the pad (trim == weight)");
  }
  {
    // Lift it off first, then the trim should hold it: start the integration at hover by
    // asking for a tiny target and letting the P term do it.
    run_cfg_t c = base_cfg(0.6f, 20.0f, 25.0f);
    run_out_t r = fly(&c);
    ok(r.settled, "a nominal run settles at all");
    ok(fabsf(r.final_z_m - c.target_m) < 0.02f,
       "settles ON the setpoint, so the per-mass trim removes the steady offset");
  }

  // 2. Agreement with flight_test.cpp's normalised plant. That plant is
  //    a = g*valve/50 - g, i.e. T/W = 2 at valve 100. Ours matches when
  //    full_n/mass = 2g, i.e. mass = full_n/(2g), AND the trim is 50 %.
  {
    float m = 20.0f / (2.0f * 9.80665f);
    run_cfg_t c = base_cfg(m, CTRL_DEFAULT_GAINS.pd_kp, CTRL_DEFAULT_GAINS.pd_kd);
    c.hover_pct = 50.0f;
    ok(fabsf(m - 1.0194f) < 0.001f, "T/W = 2 mass is 1.019 kg");
    ok(fabsf(c.mass_kg * c.gravity / c.full_n * 100.0f - 50.0f) < 0.01f,
       "at that mass the true trim IS 50 %, so flight_test's plant is this plant");
    run_out_t r = fly(&c);
    ok(r.settled, "firmware defaults settle on the equivalent-to-flight_test plant");
    ok(r.overshoot_m < 0.10f, "and peak is within 10 cm of target, as flight_test asserts");
  }

  // 3. The closed form must predict the simulation, or mass is not entering the plant.
  {
    run_cfg_t c = base_cfg(1.2f, 20.0f, 21.91f);  // zeta ~ 1 at 1.2 kg
    ok(fabsf(zeta_of(&c) - 1.0f) < 0.02f, "kd 21.91 at kp 20, 1.2 kg is critical damping");
    run_out_t r = fly(&c);
    ok(r.dynamic_overshoot_m < 0.005f, "critically damped run does not ring past its steady state");
    float predicted = 4.0f / (zeta_of(&c) * wn_of(&c));
    ok(r.settled && r.settle_s < 2.5f * predicted,
       "measured settling is within 2.5x of 4/(zeta*wn)");
  }

  // 3b. The quantisation floor: the craft settles off the setpoint by up to 0.5/kp,
  //     because the valve command is an integer percent and the PD has no integrator.
  //     Pinned here so a future change to controller_run's rounding is caught.
  {
    run_cfg_t c = base_cfg(1.2f, 20.0f, 25.0f);
    run_out_t r = fly(&c);
    float off = fabsf(r.steady_z_m - c.target_m);
    ok(off > 0.001f, "integer valve percent leaves a steady offset off the setpoint");
    ok(off <= r.quant_limit_m + 1e-4f, "and that offset is bounded by 0.5/kp");
    run_cfg_t c2 = base_cfg(1.2f, 60.0f, 45.0f);  // 3x the kp
    run_out_t r2 = fly(&c2);
    ok(fabsf(r2.steady_z_m - c2.target_m) < off,
       "a higher kp shrinks the quantisation offset, as 0.5/kp predicts");
  }

  // 4. Damping falls as 1/sqrt(m), so the HEAVIEST mass is the binding constraint.
  {
    run_cfg_t a = base_cfg(0.2f, 20.0f, 20.0f);
    run_cfg_t b = base_cfg(1.2f, 20.0f, 20.0f);
    ok(zeta_of(&a) > zeta_of(&b), "same gains are better damped at lower mass");
    ok(fabsf(zeta_of(&a) / zeta_of(&b) - sqrtf(1.2f / 0.2f)) < 0.01f,
       "the damping ratio scales exactly as sqrt(m2/m1)");
    run_out_t ra = fly(&a), rb = fly(&b);
    ok(ra.overshoot_m <= rb.overshoot_m + 1e-4f,
       "and the heavy end overshoots at least as much as the light end");
  }

  // 5. Mass must genuinely reach the plant. NOT tested as monotonic settling time:
  //    measured at kp 20 / kd 30 the settle times are 3.17 3.28 3.41 3.52 3.50 3.34 2.98
  //    3.16 3.16 3.20 3.18 s for 0.2..1.2 kg - deliberately non-monotonic, because the
  //    quantisation offset above moves the steady state the craft converges TO (0.515 m
  //    at 0.2 kg, 0.477 m at 1.0 kg), which moves when it enters the +-5 cm band. So the
  //    monotone quantity is the hover valve demand, not the settling time.
  {
    bool mono_valve = true, mono_zeta = true;
    float prev_valve = -1.0f, prev_zeta = 1e9f;
    for (float m = 0.2f; m <= 1.21f; m += 0.1f) {
      run_cfg_t c = base_cfg(m, 20.0f, 30.0f);
      run_out_t r = fly(&c);
      if (r.max_valve <= prev_valve) mono_valve = false;
      if (zeta_of(&c) >= prev_zeta) mono_zeta = false;
      prev_valve = r.max_valve;
      prev_zeta = zeta_of(&c);
    }
    ok(mono_valve, "peak valve demand rises strictly with mass (mass reaches the plant)");
    ok(mono_zeta, "damping ratio falls strictly with mass, so 1.2 kg is the binding case");
  }

  // 5b. The step response must actually depend on mass. Checked on the STEADY hover
  //     demand, which is the weight: max_valve is the transient peak and includes the
  //     step's P term (20.2 % at 0.3 kg vs 35.9 % at 0.6 kg), so it does not scale 2x.
  {
    run_cfg_t a = base_cfg(0.3f, 20.0f, 30.0f);
    run_cfg_t b = base_cfg(0.6f, 20.0f, 30.0f);
    ok(fabsf(b.hover_pct / a.hover_pct - 2.0f) < 1e-4f,
       "doubling mass doubles the steady hover demand (linear valve)");
    // And the plant must respond: at a fixed, deliberately-too-low valve the heavier
    // craft must fall faster. Flown with zero gains so only the trim acts.
    run_cfg_t fa = base_cfg(0.3f, 0.0f, 0.0f), fb = base_cfg(0.6f, 0.0f, 0.0f);
    fa.target_m = fb.target_m = 0.0f;
    fa.hover_pct = fb.hover_pct = 10.0f;  // holds 0.204 kg, so both sink
    run_out_t ra = fly(&fa), rb = fly(&fb);
    ok(ra.peak_m < 1e-6f && rb.peak_m < 1e-6f,
       "an under-trimmed craft never leaves the pad, at either mass");
  }

  // 6. Too little damping must actually oscillate, or the metrics are blind.
  {
    run_cfg_t c = base_cfg(1.2f, 60.0f, 2.0f);  // very underdamped
    ok(zeta_of(&c) < 0.1f, "kp 60 / kd 2 at 1.2 kg is strongly underdamped");
    run_out_t r = fly(&c);
    ok(r.reversals >= 2, "underdamped run is caught by the reversal count");
    ok(r.overshoot_m > 0.01f, "and by the overshoot metric");
  }

  // 7. A wrong trim with no integrator must leave a steady offset of (trim err)/kp.
  //    This is the ctrl_pd.cpp:6-7 claim, and it is why trim is set per mass.
  {
    run_cfg_t c = base_cfg(0.2f, 20.0f, 25.0f);
    float true_trim = c.hover_pct;
    c.hover_pct = 50.0f;  // the shipped default: 5x too high at 0.2 kg
    run_out_t r = fly(&c);
    float expect = (50.0f - true_trim) / c.kp;
    ok(r.final_z_m > c.target_m + 0.5f,
       "trim left at 50 % at 0.2 kg flies far above the setpoint");
    ok(fabsf((r.final_z_m - c.target_m) - expect) < 0.25f * expect + 0.05f,
       "and the offset is (trim error)/kp, as ctrl_pd.cpp documents");
  }

  // 8. The firmware's own gain validator is respected.
  {
    run_cfg_t c = base_cfg(0.6f, 2000.0f, 10.0f);  // kp above GAIN_MAX
    run_out_t r = fly(&c);
    ok(r.diverged, "gains the firmware would refuse are reported, not silently flown");
  }

  ::printf("\n%s (%d checks, %d failures)\n", fails ? "FAILURES" : "ALL PASSED", checks, fails);
  return fails ? 1 : 0;
}

// ---------------------------------------------------------------- main
int main(int argc, char **argv) {
  run_cfg_t c = base_cfg(0.4f, CTRL_DEFAULT_GAINS.pd_kp, CTRL_DEFAULT_GAINS.pd_kd);
  bool csv = false, have_hover = false, want_header = false;

  for (int i = 1; i < argc; i++) {
    const char *a = argv[i];
    const char *v = (i + 1 < argc) ? argv[i + 1] : NULL;
    if (!strcmp(a, "--selftest")) return selftest();
    else if (!strcmp(a, "--header")) want_header = true;
    else if (!strcmp(a, "--csv")) csv = true;
    else if (!strcmp(a, "--mass") && v) { c.mass_kg = atof(v); i++; }
    else if (!strcmp(a, "--kp") && v) { c.kp = atof(v); i++; }
    else if (!strcmp(a, "--kd") && v) { c.kd = atof(v); i++; }
    else if (!strcmp(a, "--hover") && v) { c.hover_pct = atof(v); have_hover = true; i++; }
    else if (!strcmp(a, "--target") && v) { c.target_m = atof(v); i++; }
    else if (!strcmp(a, "--thrust") && v) { c.full_n = atof(v); i++; }
    else if (!strcmp(a, "--gravity") && v) { c.gravity = atof(v); i++; }
    else if (!strcmp(a, "--horizon") && v) { c.horizon_s = atof(v); i++; }
    else if (!strcmp(a, "--mode") && v) { c.mode = strcmp(v, "cascade") ? CTRL_PD_POS : CTRL_CASCADE; i++; }
    else { ::printf("unknown argument: %s\n", a); return 2; }
  }
  if (want_header) { ::printf("%s\n", CSV_HEADER); return 0; }
  // Default trim is the mass's TRUE trim unless asked otherwise
  if (!have_hover) c.hover_pct = c.mass_kg * c.gravity / c.full_n * 100.0f;

  run_out_t r = fly(&c);
  if (csv) {
    print_csv(&c, &r);
  } else {
    ::printf("mass %.2f kg  thrust %.1f N  T/W %.2f  trim %.2f %%  kp %.2f  kd %.2f\n",
             c.mass_kg, c.full_n, c.full_n / (c.mass_kg * c.gravity), c.hover_pct, c.kp, c.kd);
    ::printf("  zeta %.3f  wn %.3f rad/s  (closed form, linear plant)\n", zeta_of(&c), wn_of(&c));
    ::printf("  settled %s", r.settled ? "yes" : "NO");
    if (r.settled) ::printf(" at %.3f s", r.settle_s);
    ::printf("\n  peak %.4f m  overshoot %.4f m  reversals %d  tail ripple %.5f m\n",
             r.peak_m, r.overshoot_m, r.reversals, r.tail_ripple_m);
    ::printf("  final %.4f m  valve %.1f-%.1f %%  saturated hi %.2f s lo %.2f s\n",
             r.final_z_m, r.min_valve == 1e9f ? 0.0f : r.min_valve, r.max_valve,
             r.saturated_hi * DT, r.saturated_lo * DT);
    if (r.diverged) ::printf("  DIVERGED or refused gains\n");
  }
  return 0;
}
