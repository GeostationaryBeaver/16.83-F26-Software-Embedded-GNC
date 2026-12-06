// LIDAR-Lite v4 LED driver, non-blocking.
//
// The sensor is request/response: write ACQ_COMMAND, poll STATUS until the busy bit clears,
// read the distance. The board doctor (sprint 2/avionics-code/TG_AV004_doctor.ino) does that
// with a delay() loop, which is right for a diagnostic and wrong here - this control loop
// runs at 250 Hz. So the wait is turned inside out: this driver remembers that a measurement
// is outstanding and returns LASER_NO_DATA until the sensor says it is done.
//
// *** Speed. *** Out of the box the v4 averages 20 measurements per result
// (HIGH_ACCURACY_MODE = 0x14), which is where the doctor's "~630 ms worst case" comes from.
// That is a setting, not the sensor: with averaging off and the coprocessor left on, the
// manual quotes "greater than 200 Hz typical" over I2C - faster than the VL53L0X it
// replaces. lidar_init() therefore writes:
//     0xE2 POWER_MODE          = 0xFF  always on, "the fastest measurements possible"
//     0xEB HIGH_ACCURACY_MODE  = 0x00  no averaging
// in that order, because the manual requires POWER_MODE to be Always On before
// HIGH_ACCURACY_MODE is given a value, and requires accuracy mode off before POWER_MODE is
// moved off Always On. Getting the order wrong leaves the slow default in place and the only
// symptom is a sluggish altitude plot, so if that is what you see, look here first.
//
// Accuracy, from the manual: 1 cm resolution, repeatability +-1 cm to 2 m (1 sigma). That
// matches KF_LASER_NOISE in control/altitude_kf.cpp, which is why the filter needs no
// retuning to fly on this sensor.
#include <Arduino.h>
#include "lidar.h"
#include "i2c_bus.h"
#include "pins.h"

// Registers (v4 LED manual, "I2C registers")
#define LL_ACQ_COMMAND   0x00  // write 0x04: measure, with receiver bias correction
#define LL_STATUS        0x01  // bit 0 = busy
#define LL_DISTANCE_LO   0x10  // distance in cm, low byte; 0x11 is the high byte
#define LL_POWER_MODE    0xE2
#define LL_HIGH_ACCURACY 0xEB

#define LL_MEASURE       0x04  // the ACQ_COMMAND value
#define LL_STATUS_BUSY   0x01  // STATUS bit 0
#define LL_POWER_ALWAYS  0xFF  // POWER_MODE: coprocessor always on
#define LL_ACCURACY_OFF  0x00  // HIGH_ACCURACY_MODE: no averaging

// The sensor is on the same pins as the VL53L0X, so it uses the same bus identity. This
// matters: i2c_bus.cpp maps I2C_BUS_LASER to A4/A5 and anything else to the IMU's D2/D3, so
// inventing an I2C_BUS_LIDAR here would quietly talk on the wrong pins.
#define LIDAR_BUS I2C_BUS_LASER

static bool s_ok = false;
static bool s_pending = false;   // a measurement has been asked for and not yet read
static uint32_t s_new_ms = 0;    // last new reading, for the stall check
static uint32_t s_poll_ms = 0;   // last lidar_read() call

// Asks for a measurement. Failing here is an I2C fault, not a slow target.
static bool start_measurement() {
  s_pending = i2c_bus_write_reg(LIDAR_BUS, LIDAR_ADDR, LL_ACQ_COMMAND, LL_MEASURE);
  return s_pending;
}

bool lidar_init() {
  s_ok = false;
  s_pending = false;

  // Probe: STATUS is readable whenever the sensor is powered and on the bus
  uint8_t status;
  if (!i2c_bus_read_regs(LIDAR_BUS, LIDAR_ADDR, LL_STATUS, &status, 1)) return false;

  // Order matters, see the note at the top of this file
  if (!i2c_bus_write_reg(LIDAR_BUS, LIDAR_ADDR, LL_POWER_MODE, LL_POWER_ALWAYS)) return false;
  if (!i2c_bus_write_reg(LIDAR_BUS, LIDAR_ADDR, LL_HIGH_ACCURACY, LL_ACCURACY_OFF)) return false;

  s_new_ms = s_poll_ms = millis();
  if (!start_measurement()) return false;
  s_ok = true;
  return true;
}

laser_result_t lidar_read(uint16_t *mm) {
  if (!s_ok) return LASER_ERROR;
  uint32_t now = millis();
  // Polling was paused (a flash write, a sensor restart): not the sensor's fault, so the
  // stall clock restarts rather than counting the gap. Same rule as the laser driver.
  if (now - s_poll_ms > 100) s_new_ms = now;
  s_poll_ms = now;

  // Nothing outstanding: ask for one. Happens on the first call after a stall.
  if (!s_pending && !start_measurement()) return LASER_ERROR;

  uint8_t status;
  if (!i2c_bus_read_regs(LIDAR_BUS, LIDAR_ADDR, LL_STATUS, &status, 1)) return LASER_ERROR;

  if (status & LL_STATUS_BUSY) {
    // A sensor that lost power for a moment answers again but has stopped measuring
    if (now - s_new_ms > LIDAR_STALL_MS) {
      s_new_ms = now;
      s_pending = false;  // re-ask on the next call
      return LASER_STALLED;
    }
    return LASER_NO_DATA;
  }

  // Done. Both distance bytes in one transaction: the sensor auto-increments its register
  // pointer, and 0x10 is the LOW byte.
  uint8_t d[2];
  if (!i2c_bus_read_regs(LIDAR_BUS, LIDAR_ADDR, LL_DISTANCE_LO, d, 2)) return LASER_ERROR;
  uint16_t cm = (uint16_t)d[0] | ((uint16_t)d[1] << 8);

  s_pending = false;
  s_new_ms = now;
  start_measurement();  // keep the pipeline full; a failure is caught on the next call

  // Out of range is a real answer ("I looked and found nothing"), not an error, so it is
  // reported with the same sentinel the laser uses and sensors.cpp needs no new case.
  *mm = (cm < LIDAR_MIN_CM || cm > LIDAR_MAX_CM) ? LASER_OUT_OF_RANGE_MM : (uint16_t)(cm * 10);
  return LASER_NEW;
}
