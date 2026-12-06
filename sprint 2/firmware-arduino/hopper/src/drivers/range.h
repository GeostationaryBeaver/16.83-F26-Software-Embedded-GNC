// The range sensor, whichever one is fitted. One place decides; nothing above this knows.
//
// RANGE_IS_LIDAR in pins.h picks between drivers/laser.h (VL53L0X) and drivers/lidar.h
// (LIDAR-Lite v4). Both are always compiled, and the choice is a plain `if` on a const bool
// rather than an #ifdef, so both paths are always type-checked and the optimiser drops the
// one that is not used.
//
// Results are MILLIMETRES from either sensor, so sensors.cpp, the calibration, the altitude
// filter and the flight phases are all unchanged by the swap.
#pragma once

#include <stdint.h>
#include "laser.h"  // laser_result_t, LASER_OUT_OF_RANGE_MM: shared by both drivers

// Starts the fitted sensor. May block briefly (the VL53L0X library calibrates on init), so
// control.cpp does not call it while ARMED.
bool range_init();

// Non-blocking. See laser.h / lidar.h for the result codes; they are the same set.
laser_result_t range_read(uint16_t *mm);

// "VL53L0X" or "LIDAR-Lite v4", for logs and the boot banner.
const char *range_name();

// True when the fitted sensor is the LIDAR. Telemetry uses it to set HEALTH_LIDAR so the
// dashboard can label what it is plotting.
bool range_is_lidar();
