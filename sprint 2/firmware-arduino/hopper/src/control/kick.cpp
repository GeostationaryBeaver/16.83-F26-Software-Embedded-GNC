#include <math.h>
#include "kick.h"
#include "../protocol.h"

static bool s_armed = false;     // a burst may still run this hop
static bool s_started = false;   // it has begun: s_start_ms is valid
static uint32_t s_start_ms = 0;

void kick_reset() {
  s_armed = true;
  s_started = false;
  s_start_ms = 0;
}

bool kick_done() { return !s_armed; }

bool kick_active(uint32_t now_ms, uint8_t phase, float vz, float kick_s) {
  if (!s_armed) return false;                      // already had its turn this hop
  if (!(kick_s > 0.0f) || !isfinite(kick_s)) {     // off, or garbage
    s_armed = false;
    return false;
  }
  // *** ONLY WHILE CLIMBING. ***  PHASE_ABORT and PHASE_DESCENT both ask the controller to
  // track a setpoint too (flight.cpp returns FLIGHT_TRACK for them), and PHASE_ABORT does
  // NOT reset the controller, so without this test a burst still open when an abort fired
  // would hold the valve wide open while flight.cpp was ramping the setpoint down to land.
  // Anything that is not an ascent ends the burst for good rather than pausing it.
  if (phase != PHASE_ASCENT) {
    if (s_started) s_armed = false;
    return false;
  }
  // Broken free: hand straight back to the controller. This is the exit that normally
  // fires, since the rails let go in a fraction of a second.
  if (fabsf(vz) > KICK_VZ_BREAK) {
    s_armed = false;
    return false;
  }
  // Time measured from millis(), NOT by summing ctrl_in_t.dt. control.cpp clamps dt to
  // CTRL_DT_MAX (0.02 s), so a stalled loop contributes only 20 ms to a sum however long
  // it really took, and a summed window would hold the valve open for LONGER than kick_s
  // of real time. For something that pins the valve at 100 % that is the wrong direction
  // to be wrong in.
  if (!s_started) {
    s_started = true;
    s_start_ms = now_ms;
    return true;  // first loop of the climb: open it
  }
  uint32_t limit_ms = (uint32_t)(fminf(kick_s, KICK_MAX_S) * 1000.0f);
  if (now_ms - s_start_ms >= limit_ms) {
    s_armed = false;  // out of time, and it does not get a second go this hop
    return false;
  }
  return true;
}
