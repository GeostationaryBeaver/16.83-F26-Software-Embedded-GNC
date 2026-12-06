// LIDAR-Lite v4 LED rangefinder on I2C A4/A5 at 0x62 (TG-AV-004 rev K, connector J7).
// Register level, no library: it is four registers, and the Garmin library has no
// non-blocking read (its waitForBusy() spins with no timeout, which a 250 Hz control loop
// cannot afford).
//
// Same contract as drivers/laser.h on purpose, so drivers/range.h can pick either at
// compile time and nothing above the driver knows which one is fitted. Results are reported
// in MILLIMETRES, like the laser, even though the sensor counts centimetres.
//
// Wiring: J7 pin 1 5V, 2 GND, 3 SDA (A4), 4 SCL (A5). *** It runs on 5 V from the 5 V UBEC,
// not 3V3, so it does not answer on a USB-only bench - that is not a fault. ***
#pragma once

#include <stdint.h>
#include "laser.h"  // laser_result_t and LASER_OUT_OF_RANGE_MM: one vocabulary for both sensors

// Range limits, from the v4 manual: 5 cm to 10 m. Anything outside is reported as
// LASER_OUT_OF_RANGE_MM rather than as a reading.
#define LIDAR_MIN_CM 5
#define LIDAR_MAX_CM 1000

// No new reading for this long while being polled = LASER_STALLED. Generous next to the
// >200 Hz the sensor manages once configured (see lidar.cpp), because a weak or missing
// target legitimately takes longer: the manual's worst case is ~630 ms with the factory
// averaging, and lidar_init() turns that averaging off.
#define LIDAR_STALL_MS 800

// Probes 0x62, configures the sensor for speed (see lidar.cpp for why those two registers
// in that order) and starts the first measurement. Returns false if it does not answer.
// Does not block on a measurement.
bool lidar_init();

// If a new distance is ready, writes it to *mm and starts the next one. Returns straight
// away, always: the busy flag is polled, never waited on.
//   LASER_NEW      *mm holds a reading, or LASER_OUT_OF_RANGE_MM if nothing was in range
//   LASER_NO_DATA  still measuring
//   LASER_ERROR    I2C transaction failed
//   LASER_STALLED  answering, but no new reading for LIDAR_STALL_MS
laser_result_t lidar_read(uint16_t *mm);
