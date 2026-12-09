// Host test of the breakaway burst (control/kick.cpp). No hardware needed.
// From firmware-arduino/hopper:
//   c++ -std=c++17 -Itest/stub -Isrc -o /tmp/kick_test test/kick_test.cpp src/control/kick.cpp \
//     && /tmp/kick_test
#include "Arduino.h"
#include "control/kick.h"
#include "protocol.h"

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

#define KICK_S 0.20f   // a typical setting: 200 ms of headroom
#define STILL 0.0f     // vz while the rails still hold

// Runs the burst from a fresh hop and returns how many ms it stayed open, stepping time in
// 4 ms loops like the real control task. phase/vz may change partway through.
static uint32_t burst_ms(float kick_s, uint8_t phase, float vz, uint32_t change_at_ms = 0,
                         uint8_t phase2 = 0, float vz2 = 0.0f, uint32_t horizon_ms = 2000) {
  kick_reset();
  uint32_t open_ms = 0;
  for (uint32_t t = 0; t < horizon_ms; t += 4) {
    uint8_t p = (change_at_ms && t >= change_at_ms) ? phase2 : phase;
    float v = (change_at_ms && t >= change_at_ms) ? vz2 : vz;
    if (kick_active(1000 + t, p, v, kick_s)) open_ms += 4;
  }
  return open_ms;
}

int main() {
  ::printf("== breakaway burst\n");

  // ---- off by default, and off means off ----
  ok(burst_ms(0.0f, PHASE_ASCENT, STILL) == 0, "kick_s 0 never opens the valve (feature off)");
  ok(burst_ms(-1.0f, PHASE_ASCENT, STILL) == 0, "a negative kick_s never opens it");
  ok(burst_ms(NAN, PHASE_ASCENT, STILL) == 0, "a NaN kick_s never opens it");

  // ---- the normal case: it opens, then the timer stops it ----
  {
    uint32_t ms = burst_ms(KICK_S, PHASE_ASCENT, STILL);
    ok(ms > 0, "a stuck hopper in ASCENT does get the burst");
    ok(ms <= (uint32_t)(KICK_S * 1000.0f) + 4,
       "and it never lasts longer than kick_s (the limit is honoured)");
    ok(ms >= (uint32_t)(KICK_S * 1000.0f) - 8,
       "a hopper that never moves gets very nearly the full window");
  }

  // ---- *** THE DANGEROUS ONES: never outside a climb *** ----
  // PHASE_ABORT and PHASE_DESCENT also make flight.cpp return FLIGHT_TRACK, and ABORT does
  // not reset the controller, so a burst leaking into them would hold the valve wide open
  // while flight.cpp was trying to land the hopper.
  ok(burst_ms(KICK_S, PHASE_ABORT, STILL) == 0, "NEVER opens in ABORT");
  ok(burst_ms(KICK_S, PHASE_DESCENT, STILL) == 0, "NEVER opens in DESCENT");
  ok(burst_ms(KICK_S, PHASE_HOVER, STILL) == 0, "never opens in HOVER");
  ok(burst_ms(KICK_S, PHASE_LANDED, STILL) == 0, "never opens in LANDED");
  ok(burst_ms(KICK_S, PHASE_IDLE, STILL) == 0, "never opens in IDLE");

  // An abort DURING the burst must end it on that very loop
  {
    uint32_t ms = burst_ms(KICK_S, PHASE_ASCENT, STILL, 40, PHASE_ABORT, STILL);
    ok(ms <= 40, "an ABORT mid-burst ends it immediately");
    ok(!kick_active(9999, PHASE_ASCENT, STILL, KICK_S),
       "and it does not resume even if the phase goes back to ASCENT");
  }

  // ---- the velocity exit, which is what normally ends it ----
  {
    uint32_t ms = burst_ms(KICK_S, PHASE_ASCENT, STILL, 20, PHASE_ASCENT, 0.30f);
    ok(ms <= 24, "breaking free ends the burst at once, well before the timer");
    ok(ms > 0, "but it was open up to that point");
  }
  ok(burst_ms(KICK_S, PHASE_ASCENT, 0.30f) == 0,
     "a hopper already moving at the go edge gets no burst at all");
  ok(burst_ms(KICK_S, PHASE_ASCENT, KICK_VZ_BREAK * 0.5f) > 0,
     "drifting slower than the threshold still counts as stuck");
  ok(burst_ms(KICK_S, PHASE_ASCENT, -0.30f) == 0,
     "moving DOWN fast also ends it (the test is on speed, not direction)");

  // ---- one burst per hop ----
  {
    kick_reset();
    ok(kick_active(1000, PHASE_ASCENT, STILL, KICK_S), "burst starts");
    ok(!kick_active(1000 + 500, PHASE_ASCENT, STILL, KICK_S), "times out after 500 ms");
    ok(!kick_active(1000 + 504, PHASE_ASCENT, STILL, KICK_S), "and stays off once it has run");
    ok(kick_done(), "kick_done() reports it has had its turn");
    kick_reset();
    ok(kick_active(2000, PHASE_ASCENT, STILL, KICK_S), "a new hop re-arms it");
    ok(!kick_done(), "kick_done() is false again on the new hop");
  }

  // ---- the millis() property: a stalled loop must not extend the window ----
  // control.cpp clamps ctrl_in_t.dt to 20 ms, so summing dt would under-count a long stall
  // and hold the valve open for longer than kick_s of real time. Here one loop takes 300 ms
  // of wall clock: the burst must still end on schedule.
  {
    kick_reset();
    ok(kick_active(1000, PHASE_ASCENT, STILL, KICK_S), "opens at t=0");
    ok(kick_active(1000 + 100, PHASE_ASCENT, STILL, KICK_S), "still open at 100 ms");
    ok(!kick_active(1000 + 400, PHASE_ASCENT, STILL, KICK_S),
       "a 300 ms stall does not extend it past kick_s (millis, not summed dt)");
  }

  // ---- the firmware's own cap wins over a bigger request ----
  {
    uint32_t ms = burst_ms(1000.0f, PHASE_ASCENT, STILL, 0, 0, 0.0f, 5000);
    ok(ms <= (uint32_t)(KICK_MAX_S * 1000.0f) + 4,
       "a huge kick_s is clamped to KICK_MAX_S inside kick.cpp too");
  }

  // ---- millis() wrap ----
  {
    kick_reset();
    uint32_t near_wrap = 0xFFFFFF00u;
    ok(kick_active(near_wrap, PHASE_ASCENT, STILL, KICK_S), "opens just before millis() wraps");
    ok(kick_active(near_wrap + 100, PHASE_ASCENT, STILL, KICK_S), "still open across the wrap");
    ok(!kick_active(near_wrap + 300, PHASE_ASCENT, STILL, KICK_S),
       "and ends on time across the wrap (unsigned arithmetic)");
  }

  ::printf("\n%s (%d checks, %d failures)\n", fails ? "FAILURES" : "ALL PASSED", checks, fails);
  return fails ? 1 : 0;
}
