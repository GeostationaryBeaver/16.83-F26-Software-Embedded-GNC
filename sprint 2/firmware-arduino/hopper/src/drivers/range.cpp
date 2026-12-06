// Compile-time choice of range sensor. The whole point of this file is that it is the only
// one that knows there is a choice.
#include "range.h"
#include "laser.h"
#include "lidar.h"
#include "pins.h"

bool range_init() {
  return RANGE_IS_LIDAR ? lidar_init() : laser_init();
}

laser_result_t range_read(uint16_t *mm) {
  return RANGE_IS_LIDAR ? lidar_read(mm) : laser_read(mm);
}

const char *range_name() {
  return RANGE_IS_LIDAR ? "LIDAR-Lite v4" : "VL53L0X";
}

bool range_is_lidar() {
  return RANGE_IS_LIDAR;
}
