// Breakaway burst: full valve for the first fraction of a second of a climb, to break the
// vehicle free of the static friction in its rails.
//
// This is deliberately NOT part of any control law. ctrl_pd.cpp and ctrl_cascade.cpp are
// untouched: control.cpp runs the chosen controller as usual and then overrides its output
// while this module says the burst is on. So the feature can be switched off (kick_s = 0)
// and the laws behave exactly as they did before, and the laws stay readable as control
// laws rather than growing a start-up special case.
//
// Off by default. The ground sets kick_s (seconds) in ctrl_gains_t like any other gain;
// 0 means off, which is what the dashboard's checkbox sends when it is unticked.
//
// *** THE DURATION IS A LIMIT, NOT A BURN TIME. *** The burst also ends the moment the
// hopper is actually moving (vz past KICK_VZ_BREAK), and that is normally what ends it,
// because the rails let go in a fraction of a second. Running full valve for a fixed
// kick_s would be dangerous: full open clears flight.cpp's 0.30 m ceiling margin in
// 0.08-0.36 s depending on mass (0.082 s at 0.2 kg, 0.296 s at 1.2 kg on a 20 N
// thruster), so a timer alone would fly a freed hopper straight into ABORT_CEILING.
#pragma once

#include <stdint.h>

// Largest burst the ground may ask for. Not GAIN_MAX: this number pins the valve wide
// open, so it gets a tight bound of its own (see controllers.cpp).
#define KICK_MAX_S 0.5f

// Moving fast enough to count as broken free (m/s). Above the altitude filter's noise on
// the pad, well below any real climb rate (the slowest profile climbs at 0.05 m/s).
#define KICK_VZ_BREAK 0.05f

// Call once per hop, on the go edge (control.cpp calls it beside the controller's reset).
void kick_reset();

// True while the valve should be held wide open. Call every loop while tracking.
//   now_ms   millis(), not a sum of dt: see the note in kick.cpp
//   phase    flight_phase_t AFTER this loop's flight_update()
//   vz       altitude filter's vertical velocity (m/s)
//   kick_s   ctrl_gains_t.kick_s, 0 = off
bool kick_active(uint32_t now_ms, uint8_t phase, float vz, float kick_s);

// True if the burst has run and finished this hop (telemetry/tests)
bool kick_done();
