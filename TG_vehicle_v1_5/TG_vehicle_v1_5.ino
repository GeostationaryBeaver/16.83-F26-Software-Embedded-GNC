/*
  TG-AV-003 rev G  VEHICLE FLIGHT CONTROL + THRUST / NOZZLE TESTS  (vehicle Nano ESP32)   v1.5  2026-12-01
  ===============================================================================================
  New in v1.5 (Sprint 2 system on the breadboard, for thrust and nozzle tests):
    * PRESSURE TRANSMITTER BACK, 0-5000 psi (McMaster 3196K611, 4-20 mA). Wired the way it was on rev F:
          battery + (after the fuse) -> transmitter +
          transmitter - (loop out)   -> R3 100 ohm -> GND        (4 mA = 0.40 V, 20 mA = 2.00 V)
          R3's top end               -> R4 10k   -> A0           (R4 protects A0 if R3 ever breaks)
      Its calibration uses NEW flash keys, so nothing from the old 1000 psi transmitter carries over.
      First time: vent the line, type  zero ; then, with a gauge on the same point,  pcal <gauge psi>.
    * NO TEMPERATURE PROBE: TEMP_FITTED = false. Shows "not fitted", never FAIL, never blocks anything.
    * TEST STAND COMMANDS (USB console, bench mode, NO ground station link):
          burn <pct> <s>             valve to <pct> for <s> seconds, then shut          e.g. burn 100 3
          steps <s> <pct> <pct> ...  up to 8 openings, <s> seconds each, then shut     e.g. steps 2 25 50 75 100
          ramp <s>                   0 -> 100 % over <s> s, back to 0 over <s> s
          go                         start the test you just set up (within 30 s)
          pmax <psi>                 pressure that aborts a test (default 4500, kept in flash)
      Each test logs CSV at 100 per second: 1 s before opening, the test, 2 s after shutting.
      t_ms = 0 is the moment the valve is told to open: line the load-cell log up on that.
      Press Enter at any time to SHUT the valve and stop. It also shuts by itself on: pressure over pmax,
      the pressure signal lost, servo power trouble, or the ground station connecting.
      At the end it prints a summary: baseline, peak, steady pressure per step, rise time, lowest servo V.
    * Telemetry is unchanged (packet format 4), so the ground station files don't change.

  Partner: TG_ground_v1_3.ino on the ground station (packet format 4: flash BOTH boards).
  Ground control: TG_Ground_Control.html (Chrome / Edge, Web Serial) on the ground station's USB.
  Library: "VL53L0X" by Pololu.  Board: Arduino Nano ESP32, Pin numbering "By Arduino pin
  (default)".  Serial Monitor 115200, line ending "New Line".

  New in v1.3: the autonomous hop runs HERE, on the vehicle, at 100 Hz
    * ARM (ground) -> START (ground "go") -> CLIMB -> HOVER -> DESCEND (flare near the pad)
      -> TOUCHDOWN -> valve shut -> DONE. No operator input is needed after START.
    * Controller = the Circuit Bench flight code: height error -> vertical speed (P) ->
      speed error (PI) -> acceleration -> thrust -> ball-valve opening, through the code's own
      valve + nozzle model. Height and speed come from the laser fused with the IMU.
    * Adapts to the real system: the live supply pressure (PT1) goes into the thrust model every
      loop, so the valve opens further as the tank blows down; after each good hover the code
      learns how much thrust the valve really gives (thrust_scale) and starts closer next time.
    * Pre-flight gates before START: laser fresh and on the pad, IMU sees 1 g, servo power,
      pressure sensor healthy, supply pressure above min_fly_psi, enough thrust to climb.
    * In flight:
        E-stop / ABORT button / servo power lost / no lift-off in liftoff_s  -> ABORT: valve SHUT
        radio link lost / disarm / LAND button / max flight time               -> DESCEND: lands itself
        thrust running out (measured margin, valve wide open, supply pressure
        falling as the tank empties), gas budget (impulse_ns, set from the
        canister pressure by the dashboard) down to the landing reserve        -> DESCEND: lands itself
        laser lost / over-height guard                                          -> LAND (straight down)
        stuck too long after max flight time                                     -> ABORT
      On the pad, link loss or E-stop still means FAILSAFE (valve shut), as in v1.1.
    * 36 flight settings (gains, profile, limits, thrust model, gas budget) are kept in flash, written from
      the ground and read back continuously so the dashboard can prove what the vehicle holds.

  New in v1.4: NO PRESSURE TRANSMITTER (removed from the vehicle for the final demo)
    * PT_FITTED = false: the thrust model always uses p_assumed (= the regulator outlet setting,
      flight setting 14). use_pt is forced off and can't be turned on.
    * Calibrate thrust on the load cell: valve 100 % at the regulator setting, read the steady
      thrust, then  thrustcal <N>  (sets thrust_scale so the model matches).  supply <psi> sets p_assumed.
    * Pressure commands (zero, pcal, ptrange, pt) answer "not fitted". TB4 (right screws 8 / 9) is gone
      from the board; A0 is unused. Telemetry still uses packet format 4: the supply pressure field
      now carries p_assumed.
    * If a transmitter is ever refitted: set PT_FITTED = true below and re-flash.

  New in v1.3a: POWER PROTECTION (protects the servo, valve and battery)
    * Trips when: servo supply below 5.4 V for 0.5 s (flat battery, UBEC or wiring can't keep up),
      above 6.9 V for 0.3 s (UBEC jumper not on 6.0 V), the supply switching off and on (4 changes
      in 10 s = brown-out loop), or the pressure loop current falling under 3.3 mA after it was
      healthy (12 V battery too low for the transmitter).
    * On the pad / bench: valve commanded shut, then the servo signal is switched OFF so the servo
      stops pulling current; bench mode off; arming and START refused (shows "no servo power").
      ARMED -> FAILSAFE.  In flight: the servo keeps working and the vehicle LANDS itself (DESCEND);
      the servo signal is switched off only after it is down.
    * Clears by itself after 5 s of steady 5.6-6.6 V (and a healthy pressure loop) while disarmed.
      After 3 trips since power-up it stays off until "power ok" is typed (or the Nano restarts).
    * Console: power (status), power ok (clear after fixing the battery).

  Kept from v1.2: honest sensor health, USB console (help), self-test (check), live views, CSV,
  bench servo control, valve end points (setshut / setopen), pressure range (ptrange).
  New console commands: fly (flight status + settings), pset <n> <value>, pdefaults.

  Pins: servo D5 (via R1), pressure A0, servo-supply sense A1, laser I2C A4/A5, IMU I2C D2/D3,
  DS18B20 D4.  On-board RGB: BLUE waiting, GREEN safe, YELLOW armed, WHITE flying,
  RED failsafe / abort / no link, PURPLE bench mode.
*/

#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <Preferences.h>
#include <VL53L0X.h>

const char    *VERSION = "v1.5";
const uint8_t  PROTO   = 4;              // packet format: must match the ground file (v1.3)

// ---------------- timing ----------------
const uint8_t  WIFI_CH    = 1;
const uint32_t TIMEOUT_MS = 150;         // no command for this long = FAILSAFE
const uint32_t I2C_HZ     = 100000;      // 100 kHz
const uint32_t BENCH_IDLE_MS = 120000;   // bench mode switches itself off after 2 min with no bench command

// ---------------- valve servo (end points adjustable: setshut / setopen) ----------------
const uint16_t SHUT_US_DEFAULT = 2500;   // valve shut (set on the bench 2026-11-10: servo re-indexed on the valve)
const uint16_t OPEN_US_DEFAULT = 1500;   // valve fully open
const float    SERVO_PWR_MIN_MV = 4500;  // servo rail above this = UBEC working

// ---------------- pressure transmitter ----------------
const bool    PT_FITTED = true;    // v1.5: 0-5000 psi transmitter back on A0 (R3 100 ohm shunt, R4 10k to A0)
const bool    TEMP_FITTED = false; // v1.5: no DS18B20 on this build

// ---------------- sensors ----------------
const uint8_t LASER_ADDR = 0x29, IMU_ADDR = 0x6A;
const float   SHUNT_OHM   = 100.0f;           // R3
const float   SERVO_DIV   = 147.0f / 47.0f;   // R5 100k + R6 47k
const float   PT_FULL_DEFAULT = 5000.0f;      // McMaster 3196K611, 0-5000 psi (ptrange to change)
const bool    MEASURE_RSSI = true;

// ---------------- pins ----------------
#if defined(ledcAttachPin) || defined(ledcAttach)
const uint8_t PIN_SERVO = D5;
#else
const uint8_t PIN_SERVO = 8;
#endif
#if defined(analogReadMilliVolts)
const uint8_t PIN_PRESSURE = A0, PIN_SERVO_V = A1;
#else
const uint8_t PIN_PRESSURE = 1, PIN_SERVO_V = 2;
#endif
const uint8_t PIN_OW = D4;

// ---------------- packets (same in both files, unchanged) ----------------
enum : uint8_t { CMD = 1, TLM = 2 };
enum : uint8_t { SAFE = 0, ARMED = 1, FAILSAFE = 2 };
enum : uint8_t { R_NONE = 0, R_LINK = 1, R_ESTOP = 2 };
enum : uint8_t { CAL_NONE = 0, CAL_ZERO = 1, CAL_SPAN = 2, CAL_LASER = 3, CAL_CLEAR = 4, CAL_PTRANGE = 5 };
enum : uint8_t { H_LASER = 1, H_IMU = 2, H_TEMP = 4, H_PT = 8, H_SERVO_PWR = 16 };
enum : uint8_t { F_DUAL_I2C = 1 };

struct __attribute__((packed)) Cmd {
  uint8_t  magic[2], type, ver;
  uint8_t  estop, armReq, valvePct, calOp;
  uint8_t  calSeq, txPow;
  int16_t  calValue;
  uint32_t seq, tSentUs;
  // v1.3 (packet format 4)
  uint8_t  mode;                         // 0 manual valve, 1 GO (fly the mission), 2 LAND now
  uint8_t  abortReq;                     // 1 = ABORT: valve shut now (latched until disarm)
  uint8_t  missionSeq;                   // a new value while ARMED + mode GO starts one mission
  uint8_t  parIdx, parSeq;               // flight-setting write: applied when parSeq changes (255 = defaults)
  float    parVal;
};
struct __attribute__((packed)) Tlm {
  uint8_t  magic[2], type, ver;
  uint8_t  state, reason, valvePct, health;
  uint32_t seq, tSentUs;
  uint16_t laserMm;
  int16_t  ax, ay, az;
  int16_t  gx, gy, gz;
  int16_t  tempC100;
  uint16_t loop_uA;
  int16_t  psi10;
  uint16_t servo_mV;
  uint16_t maxGapMs, failsafes;
  int16_t  laserOffMm;
  uint16_t zero_uA;
  int16_t  span1000;
  uint8_t  calAck;
  int8_t   rssi;
  uint8_t  txPow, flags;
  uint16_t i2cErr;
  uint32_t uptimeMs;
  // v1.3 (packet format 4)
  uint8_t  fstate, freason;              // flight state and why it last changed (or why GO was refused)
  int16_t  hEstMm, vEstMms, hRefMm;      // fused height above the pad, vertical speed, target height
  int16_t  aEstCms2;                     // vertical acceleration (IMU), cm/s^2
  uint16_t valveCmd10;                   // valve command, 0.1 %
  uint16_t flightMs;                     // time since START (frozen after landing)
  int16_t  FcmdN10, FavailN10;           // thrust asked for / thrust available at full open, 0.1 N
  uint16_t thrustScale1000;
  uint16_t padMm;                        // laser distance on the pad (tare)
  uint16_t preflight;                    // PF_* bits, 1 = ok
  uint8_t  parEchoIdx, parAck, missionAck, nParams;
  float    parEchoVal;                   // one flight setting per packet, round robin
  uint16_t laserAgeMs;
  uint16_t ptFullPsi;                    // pressure transmitter full scale in use
  uint16_t impUsed10, impNeed10;         // gas budget: impulse used / needed to land, 0.1 N s
};

// console types
enum : uint8_t { V_PASS = 0, V_WARN = 1, V_FAIL = 2 };
enum : uint8_t { LZ_OK = 0, LZ_NACK, LZ_TIMEOUT, LZ_STALL, LZ_NOINIT };
enum : uint8_t { TW_OK = 0, TW_NOPRES, TW_CRC, TW_ZEROS, TW_85 };
enum : uint8_t { W_NONE = 0, W_LASER, W_IMU, W_TEMP, W_PT, W_SERVO, W_ALL };

struct Stats {
  uint32_t lzReads, lzNack, lzTimeout, lzStall, lzDrops, lzStarts;
  uint32_t imuReads, imuErr, imuDrops;
  uint32_t tReads, tNoPres, tCrc, tZeros, t85, tDrops;
  uint32_t linkLoss, cmdsTotal;
};

// =====================================================================
// state
// =====================================================================
Preferences prefs;
VL53L0X tof;
uint8_t GROUND_MAC[6] = {0};
bool paired = false;

uint8_t state = SAFE, reason = R_NONE, valve = 0;
bool needDisarm = true, linkUp = false;
uint8_t armReq = 0, estopCmd = 0, cmdValve = 0, calAck = 0, txPowCmd = 0, txPowNow = 0;
uint16_t failsafes = 0, maxGap = 0, i2cErr = 0;
uint32_t lastCmdMs = 0, cmdCount = 0;
Stats st = {};

// calibrations and settings (flash)
float zero_uA = 4000.0f, span = 1.0f, ptFull = PT_FULL_DEFAULT;
int16_t laserOff = 0;
uint16_t shutUs = SHUT_US_DEFAULT, openUs = OPEN_US_DEFAULT;

// sensor values
bool laserOk = false, imuOk = false, tempOk = false, servoPwr = false, laserOOR = false;
uint16_t laserRaw = 0xFFFF;
float laserEma = -1;
int16_t acc[3] = {0}, gyr[3] = {0};
int16_t tempC100 = INT16_MIN;
float loop_uA = 0, servo_mV = 0, uA_ema = -1, uA_fast = -1;
uint8_t laserWhy = LZ_NOINIT, tWhy = TW_NOPRES;
bool tDqLow = false;

// console
bool benchMode = false, rawPulse = false, reportOn = true;
uint32_t benchLastMs = 0;
uint8_t watchWhat = W_NONE;
uint16_t csvHz = 0;
// ---- thrust / nozzle tests (v1.5) ----
const uint8_t  TEST_MAX_STEPS = 8;
const uint32_t TEST_PRE_MS = 1000, TEST_POST_MS = 2000, TEST_EVERY_MS = 10, TEST_MAX_MS = 30000;
const uint16_t TEST_BUF = 3600;                    // samples kept for the summary (36 s at 100/s)
uint8_t  tKind = 0, tN = 0, tPct[TEST_MAX_STEPS];  // 1 burn, 2 steps, 3 ramp
float    tHoldS = 0, tRampS = 0;
bool     tPending = false, testOn = false, tShut = false;
uint32_t tPendingAt = 0, tStart = 0, tLastLog = 0, tActiveMs = 0, tShutAt = 0, tLostSince = 0;
uint8_t  tOverN = 0;
uint16_t testNo = 0, tBufN = 0;
float    pmaxPsi = 4500.0f, tBase = 0, tPeak = -1e9, tPeakT = 0, tVmin = 99, tBaseSum = 0;
uint32_t tBaseN = 0;
float    tBuf[TEST_BUF];
char     tAbortWhy[80] = "";
uint32_t tWatch = 0, tCsv = 0;
uint16_t pulseUs = SHUT_US_DEFAULT;

// radio receive
volatile bool gotCmd = false, heardOther = false;
volatile uint8_t rxBuf[sizeof(Cmd)];
volatile uint8_t rxMac[6];
volatile int8_t rssiNow = 0;
uint8_t otherMac[6];

bool dualBus = true;
enum : uint8_t { BUS_LASER = 0, BUS_IMU = 1 };
uint8_t wireOn = 255;

uint32_t tAnalog = 0, tImu = 0, tLaser = 5, tRetry = 0, tReport = 0;

// =====================================================================
// AUTONOMOUS FLIGHT: declarations (logic is further down, above setup)
// =====================================================================
const float G = 9.80665f;
enum : uint8_t { F_IDLE = 0, F_ARMED, F_CLIMB, F_HOVER, F_DESCEND, F_LAND, F_TOUCHDOWN, F_DONE, F_ABORT, F_FAILSAFE, F_NSTATES };
const char *FSTATE_NAME[F_NSTATES] = {"SAFE", "ARMED", "CLIMB", "HOVER", "DESCEND", "LAND", "TOUCHDOWN", "DONE", "ABORT", "FAILSAFE"};
enum : uint8_t { MODE_MANUAL = 0, MODE_GO = 1, MODE_LAND = 2 };
enum : uint8_t {
  FR_NONE = 0, FR_ARMED, FR_DISARMED, FR_LINK_PAD, FR_ESTOP, FR_ABORT_CMD, FR_START, FR_AT_HOVER, FR_HOVER_DONE,
  FR_LAND_CMD, FR_LINK_AIR, FR_DISARM_AIR, FR_OVERHEIGHT, FR_LASER_LOST, FR_MAX_TIME, FR_LOW_THRUST, FR_NO_LIFTOFF,
  FR_NO_SERVO, FR_TOUCHDOWN, FR_LANDED, FR_HARD_TIMEOUT, FR_BLIND_LAND,
  FR_GO_LASER, FR_GO_PAD, FR_GO_IMU, FR_GO_SERVO, FR_GO_PT, FR_GO_PSI, FR_GO_THRUST, FR_ARM_SERVO, FR_GO_STATE, FR_RESET,
  FR_VALVE_SAT, FR_PDROP, FR_GAS_BUDGET, FR_COUNT };
const char *FR_TEXT[FR_COUNT] = {
  "", "armed on the pad", "disarmed", "radio link lost on the pad", "E-stop", "ABORT button", "START: autonomous hop",
  "reached hover height", "hover time done", "LAND button", "radio link lost: landing on its own",
  "disarmed in flight: landing", "over-height guard", "laser lost: landing straight down", "max flight time: landing",
  "not enough thrust left (low pressure): landing", "no lift-off: thrust too low or valve not opening",
  "servo power lost", "touchdown", "landed, valve shut", "still airborne long after max flight time", "landed blind (no laser), valve shut",
  "GO refused: laser not reading", "GO refused: not on the pad (laser too high)", "GO refused: IMU not seeing 1 g",
  "GO refused: no servo power", "GO refused: pressure sensor not healthy", "GO refused: supply pressure below min_fly_psi",
  "GO refused: not enough thrust to climb at this pressure", "arm refused: no servo power",
  "GO refused: not ARMED, E-stop, abort or no link", "vehicle restarted",
  "valve wide open and still not enough thrust: landing", "supply pressure dropping (tank running out): landing",
  "gas budget: landing with the reserve kept" };
enum : uint16_t { PF_LASER = 1, PF_PAD = 2, PF_IMU = 4, PF_SERVO = 8, PF_PT = 16, PF_PSI = 32, PF_THRUST = 64,
                  PF_LINK = 128, PF_ESTOP = 256, PF_VALVE = 512, PF_TEMP = 1024 };

// flight settings: index, name, default, min, max (the dashboard uses the same table)
struct ParDef { const char *name; float def, lo, hi; };
enum : uint8_t {
  P_HOVER_M = 0, P_CLIMB_MPS, P_HOVER_S, P_DESCEND_MPS, P_FLARE_M, P_FLARE_MPS, P_LAND_MPS, P_KP_H, P_KP_V, P_KI_V,
  P_MASS, P_K_THRUST, P_THROAT_MM, P_VALVE_CV, P_P_ASSUMED, P_MIN_FLY_PSI, P_LIFTOFF_S, P_OVER_M, P_MAX_FLIGHT_S,
  P_VMAX_UP, P_VMAX_DN, P_AMAX, P_AMIN, P_ILIM, P_FUSE_A, P_FUSE_B, P_USE_PT, P_LEARN, P_THRUST_SCALE, P_TD_H_M,
  P_PAD_MAX_MM, P_THRUST_MARGIN, P_AIR_MARGIN, P_PDROP, P_IMPULSE_NS, P_RESERVE, P_COUNT };
const ParDef PDEF[P_COUNT] = {
  {"hover_m", 0.30f, 0.05f, 1.0f},        {"climb_mps", 0.40f, 0.05f, 1.0f},     {"hover_s", 3.0f, 0.0f, 20.0f},
  {"descend_mps", 0.15f, 0.03f, 0.6f},    {"flare_m", 0.08f, 0.0f, 0.3f},        {"flare_mps", 0.05f, 0.01f, 0.3f},
  {"land_mps", 0.15f, 0.03f, 0.6f},       {"kp_h", 4.0f, 0.0f, 20.0f},           {"kp_v", 7.0f, 0.0f, 40.0f},
  {"ki_v", 6.0f, 0.0f, 40.0f},            {"mass_kg", 3.0f, 0.5f, 10.0f},        {"k_thrust", 0.068f, 0.005f, 1.0f},
  {"throat_mm", 3.0f, 0.5f, 10.0f},       {"valve_cv", 1.5f, 0.05f, 10.0f},      {"p_assumed", 800.0f, 50.0f, 5000.0f},
  {"min_fly_psi", 300.0f, 0.0f, 5000.0f}, {"liftoff_s", 1.5f, 0.3f, 5.0f},       {"over_m", 0.20f, 0.05f, 1.0f},
  {"max_flight_s", 12.0f, 1.0f, 60.0f},   {"vmax_up", 0.5f, 0.05f, 2.0f},        {"vmax_down", 0.4f, 0.05f, 2.0f},
  {"amax", 6.0f, 0.5f, 20.0f},            {"amin", -4.0f, -9.8f, -0.5f},         {"i_lim", 0.6f, 0.0f, 3.0f},
  {"fuse_alpha", 0.3f, 0.01f, 1.0f},      {"fuse_beta", 0.06f, 0.0f, 1.0f},      {"use_pt", 0.0f, 0.0f, 1.0f},
  {"learn", 1.0f, 0.0f, 1.0f},            {"thrust_scale", 1.0f, 0.1f, 3.0f},    {"td_h_m", 0.015f, 0.002f, 0.1f},
  {"pad_max_mm", 200.0f, 30.0f, 2000.0f}, {"thrust_margin", 1.15f, 1.0f, 2.0f}, {"air_margin", 1.2f, 1.0f, 2.0f},
  {"p_drop", 0.15f, 0.02f, 0.6f},         {"impulse_ns", 0.0f, 0.0f, 3000.0f},   {"reserve", 0.15f, 0.0f, 1.0f} };
float par[P_COUNT];

uint8_t fstate = F_IDLE, freason = FR_RESET, cmdMode = MODE_MANUAL, abortCmd = 0;
uint8_t missionSeqRx = 0, missionAck = 0, parAck = 0, parEcho = 0;
bool seqSynced = false;
uint32_t tState = 0, tMission = 0, tCtlUs = 0, blindMs = 0, lastFlightMs = 0;
float hEst = 0, vEst = 0, aEst = 0, href = 0, Iv = 0, vAvg = 0, hAvg = 0, tdT = 0, lowT = 0, lowLongT = 0;
float valveCmdF = 0, Fcmd = 0, Favail = 0, padMm = 0, hMeasF = -1, pStart = 0, satT = 0, kLive = 1, Iused = 0, Ineed = 0;
float f0[3] = {0, 0, -1000}; bool f0ok = false;           // gravity on the pad, mg (learned, frozen in flight)
uint32_t laserSeq = 0, laserSeqUsed = 0, tLaserGood = 0, tLaserPrev = 0;
double hovSumF = 0; uint32_t hovN = 0;
uint16_t preflight = 0;

void setF(uint8_t s, uint8_t why, uint32_t now);
bool isFlying(uint8_t s) { return s >= F_CLIMB && s <= F_LAND; }

void parDefaults() { for (int i = 0; i < P_COUNT; i++) par[i] = PDEF[i].def; }
void parLoad() {
  parDefaults();
  prefs.begin("tg-fly", true);
  if (prefs.getUChar("n", 0) == P_COUNT) {
    float tmp[P_COUNT];
    if (prefs.getBytes("p", tmp, sizeof tmp) == sizeof tmp)
      for (int i = 0; i < P_COUNT; i++) if (isfinite(tmp[i]) && tmp[i] >= PDEF[i].lo && tmp[i] <= PDEF[i].hi) par[i] = tmp[i];
  }
  prefs.end();
  if (!PT_FITTED) par[P_USE_PT] = 0.0f;   // no transmitter: always the p_assumed model
}
void parSave() {
  prefs.begin("tg-fly", false);
  prefs.putUChar("n", P_COUNT); prefs.putBytes("p", par, sizeof par);
  prefs.end();
}
// one flight setting from the ground or the console; refused in flight
bool applyPar(uint8_t idx, float v) {
  if (isFlying(fstate)) { Serial.println("! flight setting refused: flying"); return false; }
  if (idx == 255) { parDefaults(); parSave(); Serial.println("flight settings reset to defaults"); return true; }
  if (idx >= P_COUNT || !isfinite(v) || v < PDEF[idx].lo || v > PDEF[idx].hi) {
    if (idx < P_COUNT) Serial.printf("! %s = %g refused (allowed %g to %g)\n", PDEF[idx].name, v, PDEF[idx].lo, PDEF[idx].hi);
    else Serial.printf("! flight setting %u does not exist\n", idx);
    return false;
  }
  if (!PT_FITTED && idx == P_USE_PT && v > 0.5f) { Serial.println("! use_pt refused: no pressure transmitter fitted (v1.4). Set the regulator pressure with p_assumed (supply <psi>)"); return false; }
  par[idx] = v; parSave();
  Serial.printf("set %s = %g\n", PDEF[idx].name, v);
  return true;
}

// =====================================================================
// valve
// =====================================================================
// ---------------- POWER PROTECTION (v1.3a) ----------------
const float PG_LOW_MV = 5400, PG_HIGH_MV = 6900, PG_OK_LO_MV = 5600, PG_OK_HI_MV = 6600, PG_LOOP_UA = 3300;
bool pgTrip = false, pgCut = false, pgLatched = false, pgPtSeen = false, pgLastPwr = false;
uint8_t pgTrips = 0, pgFlipN = 0;
uint32_t pgAt = 0, pgLowSince = 0, pgHighSince = 0, pgLoopSince = 0, pgOkSince = 0, pgCanSince = 0, pgFlipT[4] = {0, 0, 0, 0};
char pgWhy[110] = "";

void servoBegin() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_SERVO, 50, 14);
#else
  ledcSetup(0, 50, 14);
  ledcAttachPin(PIN_SERVO, 0);
#endif
}
void writePulse(uint16_t us) {
  pulseUs = us;
  if (pgCut) return;                                   // power protection: servo signal is off
  uint32_t duty = (uint32_t)us * 16384UL / 20000UL;   // 50 Hz, 14 bit
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_SERVO, duty);
#else
  ledcWrite(0, duty);
#endif
}
// servo signal on/off (off = no pulses: the servo stops driving and stops pulling current)
void pgSetCut(bool cut) {
  if (cut == pgCut) return;
  pgCut = cut;
  if (cut) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PIN_SERVO, 0);
#else
    ledcWrite(0, 0);
#endif
    Serial.println(">>> servo signal OFF (power protection)");
  } else { writePulse(pulseUs); Serial.println(">>> servo signal back ON"); }
}
void setValve(uint8_t pct) {
  if (pct > 100) pct = 100;
  valve = pct; rawPulse = false; valveCmdF = pct;
  writePulse((uint16_t)((int32_t)shutUs + ((int32_t)openUs - (int32_t)shutUs) * pct / 100));
}
// fractional opening for the controller (0.1 % steps = about 1 us of servo pulse)
void setValveF(float pct) {
  pct = constrain(pct, 0.0f, 100.0f);
  valve = (uint8_t)lroundf(pct); rawPulse = false; valveCmdF = pct;
  writePulse((uint16_t)lroundf((float)shutUs + ((float)openUs - (float)shutUs) * pct / 100.0f));
}

// The flight controller is in the AUTONOMOUS FLIGHT section above setup().
int heightMm() { return (laserOk && laserRaw != 0xFFFF) ? max(0, (int)laserRaw + laserOff) : -1; }

// =====================================================================
// I2C
// =====================================================================
void busClear(uint8_t sda, uint8_t scl) {
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) { digitalWrite(scl, LOW); delayMicroseconds(5); digitalWrite(scl, HIGH); delayMicroseconds(5); }
  pinMode(sda, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda, LOW); delayMicroseconds(5); digitalWrite(scl, HIGH); delayMicroseconds(5); digitalWrite(sda, HIGH);
  pinMode(sda, INPUT); pinMode(scl, INPUT);
}
void startBus(TwoWire &bus, uint8_t sda, uint8_t scl, int warm) {
  busClear(sda, scl);
  bus.begin(sda, scl, I2C_HZ);
  bus.setTimeOut(5);
  for (int a = 0; a < warm; a++) { bus.beginTransmission(0x08 + a); bus.endTransmission(); }
}
TwoWire &laserBus() {
  if (!dualBus && wireOn != BUS_LASER) { Wire.end(); startBus(Wire, A4, A5, 2); wireOn = BUS_LASER; }
  return Wire;
}
TwoWire &imuBus() {
  if (dualBus) return Wire1;
  if (wireOn != BUS_IMU) { Wire.end(); startBus(Wire, D2, D3, 2); wireOn = BUS_IMU; }
  return Wire;
}
void useSharedBus(const char *why) {
  if (!dualBus) return;
  Wire1.end();
  dualBus = false; wireOn = 255;
  Serial.printf("I2C: %s, switching to one shared controller\n", why);
}
void restartLaserBus() { if (dualBus) { Wire.end(); startBus(Wire, A4, A5, 8); } else wireOn = 255; }
void restartImuBus()   { if (dualBus) { Wire1.end(); startBus(Wire1, D2, D3, 8); } else wireOn = 255; }
bool regWrite(TwoWire &b, uint8_t addr, uint8_t reg, uint8_t v) {
  b.beginTransmission(addr); b.write(reg); b.write(v);
  return b.endTransmission() == 0;
}
bool regRead(TwoWire &b, uint8_t addr, uint8_t reg, uint8_t *buf, int n) {
  b.beginTransmission(addr); b.write(reg);
  if (b.endTransmission(false) != 0) return false;
  if (b.requestFrom((int)addr, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = b.read();
  return true;
}
bool ping(TwoWire &b, uint8_t addr) { b.beginTransmission(addr); return b.endTransmission() == 0; }

// ---- IMU (LSM6DS3, raw registers) ----
uint8_t imuWho = 0;
bool imuInit() {
  TwoWire &b = imuBus();
  uint8_t who = 0;
  for (int i = 0; i < 3 && !(who == 0x69 || who == 0x6A || who == 0x6C); i++) { regRead(b, IMU_ADDR, 0x0F, &who, 1); delay(2); }
  imuWho = who;
  if (!(who == 0x69 || who == 0x6A || who == 0x6C)) return false;
  return regWrite(b, IMU_ADDR, 0x10, 0x6C)       // CTRL1_XL: 416 Hz, +-8 g  (0.244 mg/LSB)
      && regWrite(b, IMU_ADDR, 0x11, 0x68)       // CTRL2_G : 416 Hz, 1000 dps (35 mdps/LSB)
      && regWrite(b, IMU_ADDR, 0x12, 0x44);      // CTRL3_C : block data update, auto-increment
}
bool imuSteady(int reads) {
  uint8_t d[12];
  for (int i = 0; i < reads; i++) { if (!regRead(imuBus(), IMU_ADDR, 0x22, d, 12)) return false; delay(5); }
  return true;
}
bool imuSample(int16_t *a, int16_t *g) {           // one reading in mg and 0.1 dps
  uint8_t d[12];
  if (!regRead(imuBus(), IMU_ADDR, 0x22, d, 12)) return false;
  for (int i = 0; i < 3; i++) {
    int16_t gr = (int16_t)(d[2 * i] | (d[2 * i + 1] << 8));
    int16_t ar = (int16_t)(d[6 + 2 * i] | (d[7 + 2 * i] << 8));
    g[i] = (int16_t)(gr * 0.35f);
    a[i] = (int16_t)(ar * 0.244f);
  }
  return true;
}
uint8_t imuFails = 0;
void imuRead() {
  if (!imuSample(acc, gyr)) {
    i2cErr++; st.imuErr++;
    if (++imuFails > 10) {
      imuFails = 0;
      if (dualBus) { useSharedBus("IMU stopped answering on its own controller"); imuOk = imuInit(); }
      else imuOk = false;
      if (!imuOk) { st.imuDrops++; Serial.println(">>> IMU LOST: not answering. Check it is fully in its socket, VIN nearest TB1"); }
    }
    return;
  }
  imuFails = 0; st.imuReads++;
}

// ---- laser (VL53L0X) ----
// v1.2: the laser only counts as ok while it really answers. An unplugged laser makes the I2C
// reads fail (last_status != 0) or return 65535, and a laser that rebooted (power blip) stops
// producing readings: all three are caught here.
const char *lzWhyText(uint8_t w) {
  switch (w) {
    case LZ_NACK:    return "not answering on I2C";
    case LZ_TIMEOUT: return "reading timed out";
    case LZ_STALL:   return "no new readings (laser rebooted or froze)";
    case LZ_NOINIT:  return "could not start";
    default:         return "ok";
  }
}
uint8_t laserFails = 0;
uint32_t tLaserNew = 0;
bool laserInit() {
  laserBus();
  tof.setBus(&Wire);
  tof.setTimeout(60);
  if (!tof.init()) { laserWhy = LZ_NOINIT; return false; }
  tof.setMeasurementTimingBudget(33000);   // ~30 readings/s
  tof.startContinuous();
  laserFails = 0; tLaserNew = millis(); laserWhy = LZ_OK; st.lzStarts++;
  return true;
}
void laserFail(uint8_t why) {
  laserWhy = why; i2cErr++; laserRaw = 0xFFFF;
  if (why == LZ_NACK) st.lzNack++; else if (why == LZ_TIMEOUT) st.lzTimeout++; else if (why == LZ_STALL) st.lzStall++;
  if (++laserFails >= 5 && laserOk) {
    laserOk = false; laserFails = 0; st.lzDrops++;
    Serial.printf(">>> LASER LOST (%s). Check its 4 wires in right screws 1-4 and the solder on the laser's own pins\n", lzWhyText(why));
  }
}
void laserPoll(uint32_t now) {
  static uint32_t lastPoll = 0;
  if (now - lastPoll > 100) tLaserNew = now;                  // polling was paused (console test): restart the frozen-check clock
  lastPoll = now;
  laserBus();
  uint8_t s = tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  if (tof.last_status != 0) { laserFail(LZ_NACK); return; }
  if ((s & 0x07) == 0) {                                      // no new reading yet
    if (now - tLaserNew > 250) { tLaserNew = now; laserFail(LZ_STALL); }
    return;
  }
  uint16_t mm = tof.readRangeContinuousMillimeters();
  if (tof.timeoutOccurred()) { laserFail(LZ_TIMEOUT); return; }
  if (tof.last_status != 0 || mm == 0xFFFF) { laserFail(LZ_NACK); return; }
  tLaserNew = now; laserFails = 0; laserWhy = LZ_OK; st.lzReads++;
  laserOOR = mm >= 8190;                                      // 8190+ = nothing in range
  laserRaw = laserOOR ? 0xFFFF : mm;
  if (!laserOOR) { laserEma = laserEma < 0 ? mm : laserEma + 0.1f * (mm - laserEma); laserSeq++; tLaserGood = now; }
}

// =====================================================================
// DS18B20 on D4 (1-Wire in software). Non-blocking in flight.
// =====================================================================
portMUX_TYPE owMux = portMUX_INITIALIZER_UNLOCKED;
inline void owLow()     { digitalWrite(PIN_OW, LOW); }
inline void owRelease() { digitalWrite(PIN_OW, HIGH); }
bool owReset() {
  owRelease(); delayMicroseconds(10);
  owLow(); delayMicroseconds(480);
  portENTER_CRITICAL(&owMux);
  owRelease(); delayMicroseconds(70);
  bool present = digitalRead(PIN_OW) == LOW;
  portEXIT_CRITICAL(&owMux);
  delayMicroseconds(410);
  return present;
}
void owWriteBit(bool b) {
  portENTER_CRITICAL(&owMux);
  owLow(); delayMicroseconds(b ? 6 : 60);
  owRelease(); delayMicroseconds(b ? 64 : 10);
  portEXIT_CRITICAL(&owMux);
}
bool owReadBit() {
  portENTER_CRITICAL(&owMux);
  owLow(); delayMicroseconds(3);
  owRelease(); delayMicroseconds(10);
  bool b = digitalRead(PIN_OW);
  portEXIT_CRITICAL(&owMux);
  delayMicroseconds(53);
  return b;
}
void owWrite(uint8_t v) { for (int i = 0; i < 8; i++) owWriteBit((v >> i) & 1); }
uint8_t owRead() { uint8_t v = 0; for (int i = 0; i < 8; i++) if (owReadBit()) v |= 1 << i; return v; }
uint8_t crc8(const uint8_t *d, int n) {
  uint8_t c = 0;
  for (int i = 0; i < n; i++) { uint8_t x = d[i]; for (int b = 0; b < 8; b++) { uint8_t m = (c ^ x) & 1; c >>= 1; if (m) c ^= 0x8C; x >>= 1; } }
  return c;
}
bool dqIdleHigh() { owRelease(); delayMicroseconds(50); return digitalRead(PIN_OW) == HIGH; }
const char *tWhyText(uint8_t w) {
  switch (w) {
    case TW_NOPRES: return "no sensor answering";
    case TW_CRC:    return "garbled data (checksum)";
    case TW_ZEROS:  return "answers with zeros/garbage (bad sensor or bad leg joint)";
    case TW_85:     return "85.00 C power-on value (sensor lost power: screw 5 / leg joints)";
    default:        return "ok";
  }
}
// returns TW_OK and fills c100, or the reason the scratchpad is no good
uint8_t checkScratch(const uint8_t *s, int16_t &c100) {
  if (crc8(s, 8) != s[8]) return TW_CRC;
  if ((s[4] & 0x9F) != 0x1F || s[5] != 0xFF) return TW_ZEROS;   // config register / reserved byte: all-zero answer fails here
  int16_t raw = (int16_t)(s[0] | (s[1] << 8));
  if (raw == 0x0550) return TW_85;
  c100 = (int16_t)((int32_t)raw * 100 / 16);
  return TW_OK;
}
enum : uint8_t { T_IDLE, T_CONVERT, T_READ };
uint8_t tPhase = T_IDLE, tFails = 0, sp[9], spIdx = 0;
uint32_t tStartMs = 0, tLastMs = 0;
void tempFail(uint8_t why) {
  tWhy = why;
  if (why == TW_NOPRES) { st.tNoPres++; tDqLow = !dqIdleHigh(); }
  else if (why == TW_CRC) st.tCrc++; else if (why == TW_ZEROS) st.tZeros++; else if (why == TW_85) st.t85++;
  if (++tFails > 3) {
    if (tempOk) { st.tDrops++; Serial.printf(">>> TEMPERATURE LOST (%s). Type temp for a full test\n", tWhyText(why)); }
    tempOk = false; tempC100 = INT16_MIN;
  }
  tPhase = T_IDLE;
}
void tempGood(int16_t c100) {
  if (!tempOk && st.tReads) Serial.printf(">>> TEMPERATURE back: %.2f C\n", c100 / 100.0f);
  tempC100 = c100; tempOk = true; tFails = 0; tWhy = TW_OK; st.tReads++;
}
void tempTask(uint32_t now) {
  if (tPhase == T_IDLE) {
    if (now - tLastMs < 50) return;
    tLastMs = now;
    if (owReset()) { owWrite(0xCC); owWrite(0x44); tPhase = T_CONVERT; tStartMs = now; }
    else tempFail(TW_NOPRES);
  } else if (tPhase == T_CONVERT) {
    if (now - tStartMs < 800) return;
    if (!owReset()) { tempFail(TW_NOPRES); return; }
    owWrite(0xCC); owWrite(0xBE);
    tPhase = T_READ; spIdx = 0;
  } else {
    sp[spIdx++] = owRead();
    if (spIdx < 9) return;
    tPhase = T_IDLE; tLastMs = now;
    int16_t c = 0;
    uint8_t w = checkScratch(sp, c);
    if (w != TW_OK) { tempFail(w); return; }
    tempGood(c);
  }
}

// =====================================================================
// analog: pressure loop and servo supply
// =====================================================================
void guardUpdate();
void analogTask() {
  uint32_t p = 0, s = 0;
  for (int i = 0; i < 4; i++) { p += analogReadMilliVolts(PIN_PRESSURE); s += analogReadMilliVolts(PIN_SERVO_V); }
  loop_uA = (p / 4.0f) / SHUNT_OHM * 1000.0f;
  servo_mV = (s / 4.0f) * SERVO_DIV;
  uA_ema = uA_ema < 0 ? loop_uA : uA_ema + 0.05f * (loop_uA - uA_ema);
  uA_fast = uA_fast < 0 ? loop_uA : uA_fast + 0.3f * (loop_uA - uA_fast);
  guardUpdate();
}
bool ptHealthy(float uA);
void pgTripNow(uint32_t now, const char *why) {
  if (pgTrip) return;
  pgTrip = true; pgAt = now; pgOkSince = 0; pgTrips++;
  snprintf(pgWhy, sizeof pgWhy, "%s", why);
  if (pgTrips >= 3) pgLatched = true;
  bool fly = isFlying(fstate);
  benchMode = false;
  if (!fly) setValve(0);                               // shut it while the servo still has some power
  Serial.printf("\n>>> POWER PROTECTION TRIPPED: %s\n", why);
  Serial.println(fly ? "    flying: landing now; the servo signal goes off once it is down"
                     : "    valve shut, servo signal OFF in 0.6 s, arming and START blocked");
  Serial.println(pgLatched ? "    3rd trip since power-up: stays off until you fix it and type  power ok"
                           : "    clears by itself after 5 s of steady 5.6-6.6 V while disarmed. Check: battery charged (12.0-12.6 V)?");
}
void pgClear(const char *how) {
  pgTrip = false; pgLatched = false; pgOkSince = 0; pgLowSince = pgHighSince = pgLoopSince = 0; pgFlipN = 0;
  setValve(0);                                         // comes back pointing at shut
  pgSetCut(false);
  Serial.printf(">>> power protection cleared (%s). Servo enabled, valve shut\n", how);
}
void guardUpdate() {
  uint32_t now = millis();
  float v = servo_mV;
  // brown-out loop: the supply switching off and on
  bool pwr = v > SERVO_PWR_MIN_MV;
  if (pwr != pgLastPwr) {
    pgLastPwr = pwr;
    pgFlipT[pgFlipN & 3] = now; pgFlipN++;
    if (pgFlipN >= 4 && now - pgFlipT[pgFlipN & 3] <= 10000)   // oldest of the last 4 changes within 10 s
      pgTripNow(now, "servo supply switching off and on (brown-out): battery flat or a loose power wire");
  }
  // low rail (only when the board has servo power at all: USB-only bench is not a fault)
  if (v >= 1000 && v < PG_LOW_MV) { if (!pgLowSince) pgLowSince = now; } else pgLowSince = 0;
  if (pgLowSince && now - pgLowSince > 500) {
    char b[110]; snprintf(b, sizeof b, "servo supply low (%.2f V): battery flat, or UBEC / wiring can't keep up", v / 1000.0f);
    pgTripNow(now, b);
  }
  // high rail: UBEC jumper on 7.4 V would cook the servo
  if (v > PG_HIGH_MV) { if (!pgHighSince) pgHighSince = now; } else pgHighSince = 0;
  if (pgHighSince && now - pgHighSince > 300) {
    char b[110]; snprintf(b, sizeof b, "servo supply too high (%.2f V): UBEC jumper must be on 6.0 V", v / 1000.0f);
    pgTripNow(now, b);
  }
  // 12 V battery too low for the pressure transmitter (only if the loop was healthy since power-up)
  bool usePt = par[P_USE_PT] > 0.5f;
  if (ptHealthy(uA_ema)) pgPtSeen = true;
  bool starve = usePt && pgPtSeen && v > 1000 && uA_ema < PG_LOOP_UA;
  if (starve) { if (!pgLoopSince) pgLoopSince = now; } else pgLoopSince = 0;
  if (pgLoopSince && now - pgLoopSince > 2000) {
    char b[110]; snprintf(b, sizeof b, "pressure loop fell to %.2f mA: battery too low (charge it) or transmitter unplugged", uA_ema / 1000.0f);
    pgTripNow(now, b);
  }
  if (!pgTrip) return;
  // servo signal off once it is safe to do so (not flying, touchdown finished)
  bool canCut = !isFlying(fstate) && fstate != F_TOUCHDOWN;
  if (canCut) { if (!pgCanSince) pgCanSince = now; } else pgCanSince = 0;
  if (!pgCut && pgCanSince && now - pgCanSince > 600 && now - pgAt > 600) pgSetCut(true);
  // automatic clear: steady supply for 5 s, disarmed, not latched
  bool ok = v >= PG_OK_LO_MV && v <= PG_OK_HI_MV && !(usePt && pgPtSeen && uA_ema < 3500);
  if (ok) { if (!pgOkSince) pgOkSince = now; } else pgOkSince = 0;
  if (!pgLatched && pgOkSince && now - pgOkSince > 5000 && !(linkUp && armReq) && canCut) pgClear("supply steady for 5 s");
}
float psiFrom(float uA) { return (uA - zero_uA) / 16000.0f * ptFull * span; }
float psiNow() { return psiFrom(uA_ema); }
bool ptHealthy(float uA) { return uA > 3500 && uA < 21000; }

uint8_t ptVerdict(float uA, const char *&msg) {
  if (uA < 500)   { msg = "NO LOOP CURRENT: no 12 V on right screw 8 (USB alone gives no 12 V), transmitter unplugged, or red/green swapped"; return V_FAIL; }
  if (uA < 3500)  { msg = "BELOW 4 mA: loose wire at right screw 8 or 9, leak on the A0 line, or damaged transmitter"; return V_FAIL; }
  if (uA <= 4500) { msg = "OK: about 4 mA, line vented / near 0 psi"; return V_PASS; }
  if (uA <= 20500){ msg = "OK: reading pressure (if the line is vented, type zero)"; return V_PASS; }
  if (uA <= 22000){ msg = "OVER RANGE: pressure above the transmitter's full scale"; return V_WARN; }
  msg = "FAULT (> 22 mA): short between right screws 8 and 9 puts 12 V across R3. POWER OFF and look for stray strands";
  return V_FAIL;
}
uint8_t servoVerdict(float mV, const char *&msg) {
  if (mV < 1000) { msg = "NO SERVO POWER: UBEC not powered (TB1 screws 1 and 4) or its plug is not on J2"; return V_FAIL; }
  if (mV < 5800) { msg = "LOW: check the UBEC jumper (6.0 V), its input wires, and the supply current limit"; return V_WARN; }
  if (mV <= 6200){ msg = "OK"; return V_PASS; }
  if (mV <= 6800){ msg = "HIGH: check the UBEC jumper is on 6.0 V"; return V_WARN; }
  msg = "TOO HIGH: UBEC jumper on 7.4/8.4 V will damage the servo. Fix the jumper";
  return V_FAIL;
}

// =====================================================================
// calibration and settings, kept in flash
// =====================================================================
void calLoad() {
  prefs.begin("tg-cal", true);
  zero_uA = prefs.getFloat("zero5k", 4000.0f);
  span = prefs.getFloat("span5k", 1.0f);
  laserOff = prefs.getShort("laserOff", 0);
  ptFull = prefs.getFloat("ptFull5k", PT_FULL_DEFAULT);
  prefs.end();
  prefs.begin("tg-servo", true);
  shutUs = prefs.getUShort("shutUs", SHUT_US_DEFAULT);
  openUs = prefs.getUShort("openUs", OPEN_US_DEFAULT);
  prefs.end();
}
void calSave() {
  prefs.begin("tg-cal", false);
  prefs.putFloat("zero5k", zero_uA); prefs.putFloat("span5k", span); prefs.putShort("laserOff", laserOff);
  prefs.putFloat("ptFull5k", ptFull);
  prefs.end();
}
void servoSave() {
  prefs.begin("tg-servo", false);
  prefs.putUShort("shutUs", shutUs); prefs.putUShort("openUs", openUs);
  prefs.end();
}
void calApply(uint8_t op, int16_t value) {
  if (!PT_FITTED && (op == CAL_ZERO || op == CAL_SPAN || op == CAL_PTRANGE)) {
    Serial.printf("CAL: no pressure transmitter fitted (v1.4). The thrust model uses p_assumed = %.0f psi (supply <psi> to change)\n", par[P_P_ASSUMED]);
    return;
  }
  if (op == CAL_ZERO) {
    if (uA_ema < 3000 || uA_ema > 5000) { Serial.printf("CAL: zero refused, loop reads %.2f mA (expect ~4 mA vented). Type pt to diagnose\n", uA_ema / 1000.0f); return; }
    if (uA_ema > 4150) { Serial.printf("CAL: zero refused, loop reads %.3f mA: the line still has pressure on it (vented reads 3.75-4.05 mA). Bleed it to 0 psi and try again\n", uA_ema / 1000.0f); return; }
    zero_uA = uA_ema;
    Serial.printf("CAL: pressure zero set at %.3f mA\n", zero_uA / 1000.0f);
  } else if (op == CAL_SPAN) {
    float measured = (uA_ema - zero_uA) / 16000.0f * ptFull;
    if (measured < 20) { Serial.println("CAL: span needs at least 20 psi on the line"); return; }
    float sp = value / measured;
    if (sp < 0.8f || sp > 1.25f) {
      Serial.printf("CAL: span refused: gauge %d psi but the sensor reads %.1f psi (x%.2f). A good transmitter is within 20 %%.\n", value, measured, sp);
      Serial.println("     Check: range matches the label (ptrange), zero was taken fully vented, and the gauge reads the SAME point as the transmitter (regulator outlet, not the tank side)");
      return;
    }
    span = sp;
    Serial.printf("CAL: span %.4f (gauge %d psi, sensor %.1f psi)\n", span, value, measured);
  } else if (op == CAL_LASER) {
    if (!(laserEma > 0) || !laserOk) { Serial.println("CAL: laser has no reading, point it at a surface"); return; }
    laserOff = (int16_t)lroundf(value - laserEma);
    Serial.printf("CAL: laser offset %+d mm (true %d, raw %.0f)\n", laserOff, value, laserEma);
  } else if (op == CAL_PTRANGE) {
    if (value < 100) { Serial.println("CAL: pressure range refused (100 psi or more)"); return; }
    ptFull = value; span = 1.0f;
    Serial.printf("CAL: pressure transmitter range 0-%.0f psi, span reset to 1: vent and zero, then pcal\n", ptFull);
  } else if (op == CAL_CLEAR) {
    zero_uA = 4000.0f; span = 1.0f; laserOff = 0;
    Serial.println("CAL: cleared to defaults (pressure range kept): vent and zero, then pcal");
  }
  calSave();
}

// =====================================================================
// radio
// =====================================================================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  const uint8_t *mac = info->src_addr;
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len != (int)sizeof(Cmd) || data[0] != 'T' || data[1] != 'G' || data[2] != CMD) return;
  if (paired && memcmp(mac, GROUND_MAC, 6) != 0) { memcpy(otherMac, mac, 6); heardOther = true; return; }
  if (gotCmd) return;
  memcpy((void *)rxMac, mac, 6);
  memcpy((void *)rxBuf, data, sizeof(Cmd));
  gotCmd = true;
}
void onSniff(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT || !paired) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  if (memcmp(p->payload + 10, GROUND_MAC, 6) == 0) rssiNow = (int8_t)p->rx_ctrl.rssi;
}
void addPeer(const uint8_t *mac) {
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = WIFI_CH; peer.ifidx = WIFI_IF_STA; peer.encrypt = false;
  if (!esp_now_is_peer_exist(mac)) esp_now_add_peer(&peer);
}
void setTxPower(uint8_t dBm) {
  uint8_t q = dBm ? constrain(dBm, 2, 20) * 4 : 84;
  esp_wifi_set_max_tx_power(q);
  txPowNow = dBm;
}
void radioBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(WIFI_CH, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init FAILED"); while (true) delay(1000); }
  esp_now_register_recv_cb(onRecv);
  if (paired) addPeer(GROUND_MAC);
  setTxPower(0);
  if (MEASURE_RSSI) {
    wifi_promiscuous_filter_t f = {};
    f.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
    esp_wifi_set_promiscuous_filter(&f);
    esp_wifi_set_promiscuous_rx_cb(onSniff);
    esp_wifi_set_promiscuous(true);
  }
}
void savePair() {
  prefs.begin("tg-pair", false);
  if (paired) prefs.putBytes("mac", GROUND_MAC, 6); else prefs.remove("mac");
  prefs.end();
}
void loadPair() {
  prefs.begin("tg-pair", true);
  paired = prefs.getBytes("mac", GROUND_MAC, 6) == 6;
  prefs.end();
}
void printMac(const char *pre, const uint8_t *m, const char *post) {
  Serial.printf("%s%02X:%02X:%02X:%02X:%02X:%02X%s\n", pre, m[0], m[1], m[2], m[3], m[4], m[5], post);
}
void unpair() {
  if (paired) esp_now_del_peer(GROUND_MAC);
  paired = false; memset(GROUND_MAC, 0, 6); savePair();
  Serial.println("Unpaired. The vehicle will pair with the next TG ground station it hears.");
}

void sendTlm(const Cmd &c, uint32_t now) {
  uint8_t h = (laserOk ? H_LASER : 0) | (imuOk ? H_IMU : 0) | (tempOk ? H_TEMP : 0) |
              (ptHealthy(uA_ema) ? H_PT : 0) | ((servoPwr && !pgTrip) ? H_SERVO_PWR : 0);
  Tlm t = {};
  t.magic[0] = 'T'; t.magic[1] = 'G'; t.type = TLM; t.ver = PROTO;
  t.state = state; t.reason = reason; t.valvePct = valve; t.health = h;
  t.seq = c.seq; t.tSentUs = c.tSentUs;
  int hm = heightMm();
  t.laserMm = hm < 0 ? 0xFFFF : (uint16_t)hm;
  for (int i = 0; i < 3; i++) { (&t.ax)[i] = acc[i]; (&t.gx)[i] = gyr[i]; }
  t.tempC100 = tempOk ? tempC100 : INT16_MIN;
  t.loop_uA = PT_FITTED ? (uint16_t)constrain(uA_ema, 0.0f, 65000.0f) : 0;
  t.psi10 = (int16_t)constrain((PT_FITTED ? psiNow() : par[P_P_ASSUMED]) * 10.0f, -32000.0f, 32000.0f);
  t.servo_mV = (uint16_t)constrain(servo_mV, 0.0f, 65000.0f);
  t.maxGapMs = maxGap; t.failsafes = failsafes;
  t.laserOffMm = laserOff; t.zero_uA = (uint16_t)zero_uA; t.span1000 = (int16_t)(span * 1000);
  t.calAck = calAck; t.rssi = rssiNow; t.txPow = txPowNow; t.flags = dualBus ? F_DUAL_I2C : 0;
  t.i2cErr = i2cErr; t.uptimeMs = now;
  t.fstate = fstate; t.freason = freason;
  t.hEstMm = (int16_t)constrain(hEst * 1000.0f, -32000.0f, 32000.0f);
  t.vEstMms = (int16_t)constrain(vEst * 1000.0f, -32000.0f, 32000.0f);
  t.hRefMm = (int16_t)constrain(href * 1000.0f, -32000.0f, 32000.0f);
  t.aEstCms2 = (int16_t)constrain(aEst * 100.0f, -32000.0f, 32000.0f);
  t.valveCmd10 = (uint16_t)lroundf(valveCmdF * 10.0f);
  uint32_t fm = (fstate >= F_CLIMB && fstate <= F_LAND) ? now - tMission : lastFlightMs;
  t.flightMs = (uint16_t)min<uint32_t>(fm, 65535);
  t.FcmdN10 = (int16_t)constrain(Fcmd * 10.0f, -32000.0f, 32000.0f);
  t.FavailN10 = (int16_t)constrain(Favail * 10.0f, -32000.0f, 32000.0f);
  t.thrustScale1000 = (uint16_t)lroundf(par[P_THRUST_SCALE] * 1000.0f);
  t.padMm = (uint16_t)constrain(padMm, 0.0f, 65000.0f);
  t.preflight = preflight;
  t.parEchoIdx = parEcho; t.parEchoVal = par[parEcho]; parEcho = (parEcho + 1) % P_COUNT;
  t.parAck = parAck; t.missionAck = missionAck; t.nParams = P_COUNT;
  t.laserAgeMs = (uint16_t)min<uint32_t>(now - tLaserGood, 65535);
  t.ptFullPsi = (uint16_t)constrain(ptFull, 0.0f, 65000.0f);
  t.impUsed10 = (uint16_t)constrain(Iused * 10.0f, 0.0f, 65000.0f);
  t.impNeed10 = (uint16_t)constrain(Ineed * 10.0f, 0.0f, 65000.0f);
  esp_now_send(GROUND_MAC, (const uint8_t *)&t, sizeof t);
}

// ground commands; also called while a console test is running so the link stays up
void handleRadio(uint32_t now) {
  if (gotCmd) {
    Cmd c; memcpy(&c, (const void *)rxBuf, sizeof c); gotCmd = false;
    if (c.ver != PROTO) {
      static uint32_t warned = 0;
      if (now - warned > 3000) { warned = now; Serial.println("! ground uses a different packet format: flash TG_ground_v1_3 on the ground station"); }
    } else {
      if (!paired) {
        memcpy(GROUND_MAC, (const void *)rxMac, 6); paired = true; addPeer(GROUND_MAC); savePair();
        printMac(">>> PAIRED with ground ", GROUND_MAC, " (saved)");
      }
      if (lastCmdMs) { uint32_t gap = now - lastCmdMs; if (gap > maxGap) maxGap = gap > 65535 ? 65535 : gap; }
      lastCmdMs = now; cmdCount++; st.cmdsTotal++;
      armReq = c.armReq; estopCmd = c.estop; cmdValve = c.valvePct;
      if (c.txPow != txPowCmd) { txPowCmd = c.txPow; setTxPower(c.txPow); Serial.printf("radio power %s\n", c.txPow ? String(String(c.txPow) + " dBm").c_str() : "full"); }
      if (c.calOp != CAL_NONE && c.calSeq != calAck) { calApply(c.calOp, c.calValue); calAck = c.calSeq; }
      if (!seqSynced) { missionAck = c.missionSeq; parAck = c.parSeq; seqSynced = true; }   // never act on an old request after a reboot
      missionSeqRx = c.missionSeq; cmdMode = c.mode; abortCmd = c.abortReq;
      if (c.parSeq != parAck) { parAck = c.parSeq; applyPar(c.parIdx, c.parVal); }
      sendTlm(c, now);
    }
  }
  if (heardOther) {
    heardOther = false;
    static uint32_t warned = 0;
    if (now - warned > 5000) { warned = now; printMac("! ignoring another TG ground board ", otherMac, ". If that one is ours now, type unpair"); }
  }
}
// wait without dropping the radio link (used by the console tests)
void waitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    uint32_t n = millis();
    if (n - tAnalog >= 10) { tAnalog = n; analogTask(); }
    handleRadio(n);
    delay(1);
  }
}

// =====================================================================
void rgb(bool r, bool g, bool b) {
  digitalWrite(LED_RED, r ? LOW : HIGH); digitalWrite(LED_GREEN, g ? LOW : HIGH); digitalWrite(LED_BLUE, b ? LOW : HIGH);
}
void goFailsafe(uint8_t why) {
  setF(isFlying(fstate) || fstate == F_ARMED ? F_ABORT : F_FAILSAFE, why == R_LINK ? FR_LINK_PAD : FR_ABORT_CMD, millis());
  setValve(0);
  Serial.printf(">>> FAILSAFE (%s): valve driven shut\n", why == R_LINK ? "link lost" : "E-stop");
}
const char *resetText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "power on";
    case ESP_RST_EXT:      return "reset pin";
    case ESP_RST_SW:       return "software restart / new upload";
    case ESP_RST_PANIC:    return "CRASH (software panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "WATCHDOG (code got stuck)";
    case ESP_RST_BROWNOUT: return "BROWN-OUT: the supply dipped (servo surge or a loose power wire)";
    default:               return "other (USB reset or reset button)";
  }
}
const char *stateName() { return state == ARMED ? "ARMED" : state == FAILSAFE ? "FAILSAFE" : "SAFE"; }
const char *vName(uint8_t v) { return v == V_PASS ? "PASS" : v == V_WARN ? "WARN" : "FAIL"; }

// =====================================================================
// CONSOLE: tests
// =====================================================================
bool refuseIfArmed() { if (state == ARMED) { Serial.println("refused: vehicle is ARMED. Disarm from the ground first"); return true; } return false; }

uint8_t testLaser(int n) {
  Serial.println("-- LASER (VL53L0X on right screws 1 GND, 2 SCL, 3 SDA, 4 3V3) --");
  if (!laserOk) {
    // look at the idle bus lines first (board pull-ups R8/R9 hold them HIGH whether or not the laser has power)
    if (dualBus) Wire.end();
    pinMode(A4, INPUT); pinMode(A5, INPUT); delay(2);
    bool sdaH = digitalRead(A4), sclH = digitalRead(A5);
    restartLaserBus(); if (!dualBus) wireOn = 255;
    laserOk = laserInit();
    if (!laserOk) {
      bool ack = ping(laserBus(), LASER_ADDR);
      if (!sdaH || !sclH) Serial.printf("  %s line held LOW: short to GND, or a stray strand between right screws %s\n", !sdaH ? "SDA" : "SCL", !sdaH ? "3 and 1/4" : "2 and 1/3");
      else if (ack) Serial.println("  laser answers at 0x29 but will not start: power-cycle the board; if it repeats, swap the laser board");
      else Serial.println("  nothing answers at 0x29. The data lines are HIGH, but that comes from the board's own resistors, so it does NOT prove the laser has power.\n  Meter right screw 4 to right screw 1 (expect 3.3 V), then the laser's own VIN to GND pins. Tug each wire. Check SDA/SCL not swapped (screw 2 = SCL, 3 = SDA)");
      Serial.println("  LASER: FAIL");
      return V_FAIL;
    }
    Serial.println("  laser was down, re-started it");
  }
  int ok = 0, oor = 0, nack = 0, to = 0, mn = 99999, mx = 0;
  double sum = 0, sq = 0;
  for (int i = 0; i < n; i++) {
    laserBus();
    uint16_t mm = tof.readRangeContinuousMillimeters();
    if (tof.timeoutOccurred()) to++;
    else if (tof.last_status != 0 || mm == 0xFFFF) nack++;
    else if (mm >= 8190) oor++;
    else { ok++; sum += mm; sq += (double)mm * mm; if (mm < mn) mn = mm; if (mm > mx) mx = mm; }
    waitMs(2);
  }
  Serial.printf("  %d reads: %d good, %d nothing-in-range, %d not answering, %d timed out\n", n, ok, oor, nack, to);
  if (ok) {
    double mean = sum / ok, sd = sqrt(max(0.0, sq / ok - mean * mean));
    Serial.printf("  raw %.1f mm (min %d, max %d, spread +-%.1f) -> calibrated %.1f mm (offset %+d)\n", mean, mn, mx, sd, mean + laserOff, laserOff);
  }
  Serial.printf("  since boot: %lu reads, %lu not answering, %lu timeouts, %lu frozen, %lu drop-outs, started %lu times\n",
                (unsigned long)st.lzReads, (unsigned long)st.lzNack, (unsigned long)st.lzTimeout, (unsigned long)st.lzStall, (unsigned long)st.lzDrops, (unsigned long)st.lzStarts);
  uint8_t v;
  if (ok + oor == 0) { v = V_FAIL; Serial.println("  laser started but gives no readings: power blip or damaged laser. Check right screws 1 and 4"); laserOk = false; }
  else if (nack || to) { v = V_WARN; Serial.println("  INTERMITTENT: it keeps dropping out. Almost always a loose wire: re-strip and re-clamp right screws 1-4,\n  check the solder on the laser board's header pins, and look for stray strands. Then: watch laser, and wiggle each wire"); }
  else if (ok == 0) { v = V_WARN; Serial.println("  working, but nothing in range: point it at a flat surface 5-100 cm away"); }
  else v = V_PASS;
  Serial.printf("  LASER: %s\n", vName(v));
  return v;
}

uint8_t testImu(int n) {
  Serial.println("-- IMU (LSM6DS3 in its socket, VIN nearest TB1) --");
  if (!imuOk) { restartImuBus(); imuOk = imuInit(); }
  if (!imuOk) {
    Serial.printf("  no answer (WHO_AM_I 0x%02X). Check it is pushed fully into its socket, the right way round, foam under its edge\n  IMU: FAIL\n", imuWho);
    return V_FAIL;
  }
  int good = 0, bad = 0; double a[3] = {0}, g[3] = {0};
  int16_t sa[3], sg[3];
  for (int i = 0; i < n; i++) {
    if (imuSample(sa, sg)) { good++; for (int k = 0; k < 3; k++) { a[k] += sa[k]; g[k] += sg[k]; } } else bad++;
    waitMs(5);
  }
  if (!good) { Serial.println("  IMU answers its ID but no data reads work\n  IMU: FAIL"); imuOk = false; return V_FAIL; }
  for (int k = 0; k < 3; k++) { a[k] /= good * 1000.0; g[k] /= good * 10.0; }
  double mag = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  double gyroMax = max(fabs(g[0]), max(fabs(g[1]), fabs(g[2])));
  Serial.printf("  WHO_AM_I 0x%02X, I2C %s, %d/%d reads ok\n", imuWho, dualBus ? "own controller" : "shared controller", good, n);
  Serial.printf("  accel  x %+.3f  y %+.3f  z %+.3f g   |g| = %.3f g\n", a[0], a[1], a[2], mag);
  Serial.printf("  gyro   x %+.2f  y %+.2f  z %+.2f deg/s (should be near 0 at rest)\n", g[0], g[1], g[2]);
  Serial.printf("  tilt   roll %+.1f  pitch %+.1f deg\n", atan2(a[1], a[2]) * 57.2958, atan2(-a[0], sqrt(a[1] * a[1] + a[2] * a[2])) * 57.2958);
  uint8_t v = V_PASS;
  if (mag < 0.01) { v = V_FAIL; Serial.println("  all zeros: the IMU is not measuring"); }
  else if (bad) { v = V_WARN; Serial.println("  some reads failed: check the IMU is seated firmly"); }
  else if (mag < 0.9 || mag > 1.1) { v = V_WARN; Serial.println("  |g| should be 0.9-1.1 g with the board still. Keep it still and retry"); }
  else if (gyroMax > 5) { v = V_WARN; Serial.println("  gyro not near 0: keep the board still and retry"); }
  Serial.printf("  IMU: %s\n", vName(v));
  return v;
}

uint8_t testTemp() {
  Serial.println("-- TEMPERATURE (DS18B20, flat face toward you: left leg -> right screw 7, middle -> 6, right -> 5) --");
  tPhase = T_IDLE;
  if (!dqIdleHigh()) {
    Serial.println("  data line (right screw 6) is held LOW: a short to GND (stray strand between screws 6 and 7),\n  or the sensor is in BACKWARDS. If it feels hot, power off now.\n  TEMPERATURE: FAIL");
    tempFail(TW_NOPRES); return V_FAIL;
  }
  if (!owReset()) {
    Serial.println("  data line idles HIGH (pull-up OK) but NO sensor answers. Usual causes:\n"
                   "   - the wrong part: a 2N2222 transistor looks identical (read the print: it must say 18B20)\n"
                   "   - legs in the wrong screws (flat face toward you: left 7, middle 6, right 5)\n"
                   "   - a leg not clamped / broken joint: tug each leg; meter right screw 5 to 7 = 3.3 V\n"
                   "  TEMPERATURE: FAIL");
    tempFail(TW_NOPRES); return V_FAIL;
  }
  uint8_t rom[8];
  owWrite(0x33); for (int i = 0; i < 8; i++) rom[i] = owRead();
  bool romOk = crc8(rom, 7) == rom[7];
  Serial.printf("  sensor ID %02X-%02X%02X%02X%02X%02X%02X-%02X (%s)", rom[0], rom[6], rom[5], rom[4], rom[3], rom[2], rom[1], rom[7], romOk ? "checksum ok" : "CHECKSUM BAD");
  Serial.println(rom[0] == 0x28 ? ", type DS18B20" : rom[0] == 0x10 ? ", type DS18S20" : rom[0] == 0x22 ? ", type DS1822" : ", UNKNOWN type");
  owReset(); owWrite(0xCC); owWrite(0x44);
  waitMs(800);
  if (!owReset()) { Serial.println("  sensor stopped answering during the reading: loose leg or power\n  TEMPERATURE: FAIL"); tempFail(TW_NOPRES); return V_FAIL; }
  owWrite(0xCC); owWrite(0xBE);
  uint8_t s[9]; for (int i = 0; i < 9; i++) s[i] = owRead();
  Serial.printf("  raw data %02X %02X %02X %02X %02X %02X %02X %02X %02X\n", s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], s[8]);
  int16_t c = 0;
  uint8_t w = checkScratch(s, c);
  tLastMs = millis(); tPhase = T_IDLE;
  if (w != TW_OK) {
    Serial.printf("  %s\n", tWhyText(w));
    if (w == TW_ZEROS) Serial.println("  This is the 0 C fault: the sensor answers but sends nothing useful. Swap the sensor (or re-do its leg joints)");
    if (w == TW_CRC) Serial.println("  Garbled: loose data wire (screw 6) or a long unshielded run. Re-clamp and retry");
    Serial.println("  TEMPERATURE: FAIL");
    tempFail(w); return V_FAIL;
  }
  tempGood(c);
  uint8_t v = (romOk && rom[0] == 0x28) ? V_PASS : V_WARN;
  Serial.printf("  %.2f C%s\n", c / 100.0f, (c < -1000 || c > 6000) ? "  (outside -10..60 C: check against a thermometer)" : "");
  Serial.printf("  since boot: %lu good reads, %lu no answer, %lu garbled, %lu zeros, %lu 85C, %lu drop-outs\n",
                (unsigned long)st.tReads, (unsigned long)st.tNoPres, (unsigned long)st.tCrc, (unsigned long)st.tZeros, (unsigned long)st.t85, (unsigned long)st.tDrops);
  Serial.printf("  TEMPERATURE: %s\n", vName(v));
  return v;
}

uint8_t testPt() {
  if (!PT_FITTED) {
    Serial.printf("-- PRESSURE: no transmitter fitted (v1.4). Thrust model uses p_assumed = %.0f psi, thrust scale %.3f --\n", par[P_P_ASSUMED], par[P_THRUST_SCALE]);
    return V_PASS;
  }
  Serial.println("-- PRESSURE (transmitter: red + to right screw 8, green - to right screw 9) --");
  double sum = 0; int n = 0;
  for (int i = 0; i < 20; i++) { for (int k = 0; k < 10; k++) { sum += analogReadMilliVolts(PIN_PRESSURE); n++; } waitMs(5); }
  float mV = sum / n, uA = mV / SHUNT_OHM * 1000.0f;
  const char *msg; uint8_t v = ptVerdict(uA, msg);
  Serial.printf("  A0 %.0f mV -> loop %.3f mA -> %.1f psi\n", mV, uA / 1000.0f, psiFrom(uA));
  Serial.printf("  %s\n", msg);
  Serial.printf("  transmitter range 0-%.0f psi (ptrange to change), zero %.3f mA, span %.4f\n", ptFull, zero_uA / 1000.0f, span);
  if (v == V_PASS && uA <= 4500 && fabs(psiFrom(uA)) > 5) Serial.println("  vented but not reading 0: type zero");
  Serial.printf("  PRESSURE: %s\n", vName(v));
  return v;
}

uint8_t testServo() {
  Serial.println("-- SERVO SUPPLY (UBEC: input TB1 screws 1/4, output on J2; servo on J1) --");
  const char *msg; uint8_t v = servoVerdict(servo_mV, msg);
  Serial.printf("  servo rail %.2f V: %s\n", servo_mV / 1000.0f, msg);
  Serial.printf("  pulse %u us (valve %u%%), end points: shut %u us, open %u us. Bench mode %s\n", pulseUs, valve, shutUs, openUs, benchMode ? "ON" : "off");
  Serial.printf("  SERVO SUPPLY: %s\n", vName(v));
  return v;
}

uint8_t testRadio() {
  Serial.println("-- RADIO --");
  Serial.printf("  this vehicle %s, channel %u\n", WiFi.macAddress().c_str(), WIFI_CH);
  if (paired) printMac("  paired with ground ", GROUND_MAC, ""); else Serial.println("  not paired: turn the ground station on");
  Serial.printf("  link %s, signal %d dBm, radio power %s, link losses since boot %lu, failsafes %u\n",
                linkUp ? "UP" : "DOWN", rssiNow, txPowNow ? String(String(txPowNow) + " dBm").c_str() : "full", (unsigned long)st.linkLoss, failsafes);
  uint8_t v = linkUp ? V_PASS : V_WARN;
  if (!linkUp) Serial.println("  no ground commands right now (fine on the bench; needed to arm)");
  Serial.printf("  RADIO: %s\n", vName(v));
  return v;
}

void cmdCheck() {
  if (refuseIfArmed()) return;
  watchWhat = W_NONE; csvHz = 0;
  Serial.printf("\n=========== SELF-TEST  %s  (about 3 s) ===========\n", VERSION);
  Serial.printf("last reset: %s\n", resetText());
  uint8_t r[6];
  r[0] = testLaser(30); r[1] = testImu(50); r[2] = TEMP_FITTED ? testTemp() : (uint8_t)V_PASS; r[3] = testPt(); r[4] = testServo(); r[5] = testRadio();
  const char *names[6] = {"laser", "IMU", "temperature", "pressure", "servo supply", "radio"};
  int f = 0, w = 0;
  Serial.println("=========== SUMMARY ===========");
  for (int i = 0; i < 6; i++) {
    if (i == 3 && !PT_FITTED) { Serial.printf("  %-13s not fitted (p_assumed %.0f psi)\n", names[i], par[P_P_ASSUMED]); continue; }
    if (i == 2 && !TEMP_FITTED) { Serial.printf("  %-13s not fitted\n", names[i]); continue; }
    Serial.printf("  %-13s %s\n", names[i], vName(r[i])); if (r[i] == V_FAIL) f++; else if (r[i] == V_WARN) w++;
  }
  Serial.printf("  OVERALL: %s (%d fail, %d warn)\n", f ? "FAIL" : w ? "PASS WITH WARNINGS" : "PASS", f, w);
  if (PT_FITTED && servo_mV < 1000 && uA_ema < 500) Serial.println("  note: no servo power AND no pressure loop: the board probably has no 12 V (USB only?)");
  Serial.println("===============================");
}

void scanBus(TwoWire &b, const char *name) {
  int n = 0;
  Serial.printf("  %s:", name);
  for (uint8_t a = 0x08; a < 0x78; a++) {
    if (ping(b, a)) {
      n++;
      Serial.printf(" 0x%02X%s", a, a == 0x29 ? "(laser)" : (a == 0x6A || a == 0x6B) ? "(IMU)" : "(?)");
    }
  }
  Serial.println(n ? "" : " nothing");
}
void cmdScan() {
  if (refuseIfArmed()) return;
  Serial.println("I2C scan:");
  scanBus(laserBus(), "laser bus A4/A5");
  scanBus(imuBus(), "IMU bus   D2/D3");
  Serial.println("  expect 0x29 on the laser bus and 0x6A on the IMU bus");
}

void cmdSweep() {
  if (!benchMode) { Serial.println("bench mode is off: type bench on first"); return; }
  Serial.println("sweep 0 -> 100 -> 0 %, watching the servo supply...");
  float vmin = 99999; int pts[] = {0, 25, 50, 75, 100, 75, 50, 25, 0};
  for (int p : pts) {
    setValve(p);
    for (int k = 0; k < 40; k++) { waitMs(10); if (servo_mV < vmin) vmin = servo_mV; }
    if (pgTrip) { Serial.println("sweep STOPPED: power protection tripped (see above)"); return; }
    Serial.printf("  valve %3d%%  pulse %u us  rail %.2f V\n", p, pulseUs, servo_mV / 1000.0f);
  }
  benchLastMs = millis();
  Serial.printf("lowest rail during the sweep: %.2f V %s\n", vmin / 1000.0f,
                vmin < 5000 ? "-> SAGGING: UBEC or its wiring can't keep up (check TB1 screws 1/4, supply current limit 3 A)" : "-> OK");
}

void printStats() {
  Serial.printf("uptime %lu s, last reset: %s\n", (unsigned long)(millis() / 1000), resetText());
  Serial.printf("laser : %lu reads | %lu not answering | %lu timeouts | %lu frozen | %lu drop-outs | started %lu times\n",
                (unsigned long)st.lzReads, (unsigned long)st.lzNack, (unsigned long)st.lzTimeout, (unsigned long)st.lzStall, (unsigned long)st.lzDrops, (unsigned long)st.lzStarts);
  Serial.printf("IMU   : %lu reads | %lu errors | %lu drop-outs\n", (unsigned long)st.imuReads, (unsigned long)st.imuErr, (unsigned long)st.imuDrops);
  Serial.printf("temp  : %lu reads | %lu no answer | %lu garbled | %lu zeros | %lu 85C | %lu drop-outs\n",
                (unsigned long)st.tReads, (unsigned long)st.tNoPres, (unsigned long)st.tCrc, (unsigned long)st.tZeros, (unsigned long)st.t85, (unsigned long)st.tDrops);
  Serial.printf("radio : %lu commands | %lu link losses | %u failsafes | I2C errors (telemetry) %u\n",
                (unsigned long)st.cmdsTotal, (unsigned long)st.linkLoss, failsafes, i2cErr);
}

void printStatus() {
  const char *pm, *sm; ptVerdict(uA_ema, pm); servoVerdict(servo_mV, sm);
  int hm = heightMm();
  Serial.printf("--- %s  %s  valve %u%% (%u us)%s | link %s, %d dBm | up %lu s ---\n", VERSION, stateName(), valve, pulseUs,
                benchMode ? " BENCH" : "", linkUp ? "UP" : "DOWN", rssiNow, (unsigned long)(millis() / 1000));
  if (laserOk) Serial.printf("laser   : ok, %s (raw %s), drop-outs %lu\n", hm < 0 ? "nothing in range" : (String(hm) + " mm").c_str(),
                             laserRaw == 0xFFFF ? "--" : String(laserRaw).c_str(), (unsigned long)st.lzDrops);
  else         Serial.printf("laser   : FAIL (%s), drop-outs %lu\n", lzWhyText(laserWhy), (unsigned long)st.lzDrops);
  if (imuOk)   Serial.printf("IMU     : ok, a %+.2f %+.2f %+.2f g, gyro %+.1f %+.1f %+.1f deg/s\n", acc[0] / 1000.0f, acc[1] / 1000.0f, acc[2] / 1000.0f, gyr[0] / 10.0f, gyr[1] / 10.0f, gyr[2] / 10.0f);
  else         Serial.println("IMU     : FAIL (not answering)");
  if (!TEMP_FITTED) Serial.println("temp    : not fitted");
  else if (tempOk) Serial.printf("temp    : ok, %.2f C\n", tempC100 / 100.0f);
  else         Serial.printf("temp    : FAIL (%s%s)\n", tWhyText(tWhy), (tWhy == TW_NOPRES && tDqLow) ? ", data line held LOW" : "");
  if (PT_FITTED) Serial.printf("pressure: %.1f psi, %.3f mA: %s\n", psiNow(), uA_ema / 1000.0f, pm);
  else Serial.printf("supply  : no transmitter, model uses p_assumed %.0f psi -> %.1f N max thrust (scale %.3f)\n", par[P_P_ASSUMED], thrustMax(par[P_P_ASSUMED]), par[P_THRUST_SCALE]);
  Serial.printf("servo   : %.2f V: %s\n", servo_mV / 1000.0f, sm);
  Serial.printf("flight  : %s (%s), preflight 0x%03X, hover %.2f m for %.1f s, thrust scale %.3f\n", FSTATE_NAME[fstate], FR_TEXT[freason],
                preflight, par[P_HOVER_M], par[P_HOVER_S], par[P_THRUST_SCALE]);
  if (PT_FITTED) Serial.printf("cal     : zero %.3f mA, span %.4f, range 0-%.0f psi, laser offset %+d mm, valve shut %u / open %u us\n",
                zero_uA / 1000.0f, span, ptFull, laserOff, shutUs, openUs);
  else Serial.printf("cal     : laser offset %+d mm, valve shut %u / open %u us\n", laserOff, shutUs, openUs);
}

void printMap() {
  Serial.println("Board parts side up, TB1 (4-screw block) on the far edge:");
  Serial.println("  TB1 screws L->R : 1 UBEC+  2 BATT+ (12 V)  3 BATT- (GND)  4 UBEC-");
  Serial.println("  right edge, numbered from the far end:");
  Serial.println("    1 GND  2 SCL  3 SDA  4 3V3        -> laser (TB6)");
  Serial.println("    5 3V3  6 DQ   7 GND               -> temperature (TB5)");
  if (PT_FITTED) Serial.println("    pressure: battery + -> transmitter + ; transmitter - -> R3 100 ohm -> GND ; R3 top -> R4 10k -> A0");
  else Serial.println("    8, 9: TB4 removed in v1.4 (no pressure transmitter)");
  Serial.println("  J2 inner header: UBEC output.  J1 edge header: servo.  Pin nearest TB1 = -, middle = +, nearest you = signal");
  Serial.println(PT_FITTED ? "  Nano pins: servo D5, pressure A0, servo sense A1," : "  Nano pins: servo D5, A0 unused, servo sense A1, laser A4 SDA / A5 SCL, IMU D2/D3, temperature D4");
}

void printHelp() {
  Serial.println(
    "=== VEHICLE CONSOLE (type in this window, line ending New Line) ===\n"
    "CHECKS\n"
    "  check              full self-test of everything, PASS/WARN/FAIL with what to fix\n"
    "  status  (s)        one-screen health of every sensor right now\n"
    "  laser | imu | temp | servo | radio    deep test of one part\n"
    "  scan               I2C scan of both buses\n"
    "  stats   / clear    error and drop-out counters since boot / reset them\n"
    "LIVE\n"
    "  watch laser|imu|temp|pt|servo|all   live view, 10 per second (Enter stops it). Wiggle wires while watching\n"
    "  csv <hz> / csv off timestamped CSV log (1-50 per second), copy it into a .csv file\n"
    "  report on|off      the summary line every 2 s\n"
    "CALIBRATION (kept in flash)\n"
    "  supply <psi>       regulator outlet pressure the thrust model uses (p_assumed)\n"
    "  thrustcal <N>      steady load-cell thrust at valve 100 % -> sets thrust_scale\n"
    "  lcal <mm>          laser offset, target at a measured distance\n"

    "  cal / calclear     show / reset zero, span and laser offset\n"
    "SERVO (bench mode only works with NO ground station link)\n"
    "  bench on|off       let this window move the valve (auto-off after 2 min idle or when the ground connects)\n"
    "  valve <0-100>      valve opening in %\n"
    "  us <100-2900>      raw servo pulse, to find the true shut / open positions (step 50 at a time, stop if it buzzes)\n"
    "  setshut <us> / setopen <us>   save the valve end points (default shut 2500 / open 1500)\n"
    "  sweep              0-100-0 % and report the lowest servo supply voltage\n"
    "  power / power ok   power protection status / clear it after fixing the battery\n"
    "  stop  (x)          valve shut NOW. While ARMED this is an E-stop (ground must disarm and arm again)\n"
    "THRUST / NOZZLE TESTS (bench on first, NO ground link; Enter during a test = valve SHUT)\n"
    "  burn <pct> <s>     one opening, e.g. burn 100 3\n"
    "  steps <s> <pct>..  up to 8 openings, <s> s each, e.g. steps 2 25 50 75 100\n"
    "  ramp <s>           0 -> 100 % over <s> s and back\n"
    "  go                 start the test you just set up      pmax <psi>   abort pressure (default 4500)\n"
    "  zero / pcal <psi>  pressure zero (line vented) / span against a gauge     ptrange <psi>  sensor range\n"
    "FLIGHT (the hop itself is started from the ground station: arm, then go)\n"
    "  fly                flight state, pre-flight gates and all 36 flight settings\n"
    "  pset <n> <value>   change flight setting n (also from the dashboard), kept in flash\n"
    "  pdefaults          all flight settings back to defaults\n"
    "OTHER\n"
    "  map                screw and pin finder        unpair   forget the ground station\n"
    "  version            firmware version            reboot   restart the Nano\n"
    "Flight commands (arm, disarm, valve, log, laser, zero, pcal) still come from the ground station.");
}

// =====================================================================
// CONSOLE: live views
// =====================================================================
void printWatch() {
  int hm = heightMm();
  const char *m;
  switch (watchWhat) {
    case W_LASER:
      if (laserOk) Serial.printf("laser %s mm (raw %s) | reads %lu, not answering %lu, timeouts %lu, frozen %lu, drop-outs %lu\n",
                                 hm < 0 ? "--" : String(hm).c_str(), laserRaw == 0xFFFF ? "--" : String(laserRaw).c_str(),
                                 (unsigned long)st.lzReads, (unsigned long)st.lzNack, (unsigned long)st.lzTimeout, (unsigned long)st.lzStall, (unsigned long)st.lzDrops);
      else Serial.printf("laser LOST (%s) | drop-outs %lu, re-trying every 2 s\n", lzWhyText(laserWhy), (unsigned long)st.lzDrops);
      break;
    case W_IMU:
      if (imuOk) Serial.printf("a %+.3f %+.3f %+.3f g | gyro %+6.1f %+6.1f %+6.1f deg/s | errors %lu\n", acc[0] / 1000.0f, acc[1] / 1000.0f, acc[2] / 1000.0f,
                               gyr[0] / 10.0f, gyr[1] / 10.0f, gyr[2] / 10.0f, (unsigned long)st.imuErr);
      else Serial.println("IMU LOST");
      break;
    case W_TEMP:
      if (!TEMP_FITTED) { Serial.println("no temperature probe on this build"); watchWhat = W_NONE; break; }
      if (tempOk) Serial.printf("temp %.2f C | good %lu, no answer %lu, garbled %lu, zeros %lu\n", tempC100 / 100.0f,
                                (unsigned long)st.tReads, (unsigned long)st.tNoPres, (unsigned long)st.tCrc, (unsigned long)st.tZeros);
      else Serial.printf("temp FAIL (%s) | good %lu, no answer %lu, garbled %lu, zeros %lu\n", tWhyText(tWhy),
                         (unsigned long)st.tReads, (unsigned long)st.tNoPres, (unsigned long)st.tCrc, (unsigned long)st.tZeros);
      break;
    case W_PT:
      if (!PT_FITTED) { Serial.println("no pressure transmitter fitted (v1.4)"); watchWhat = W_NONE; break; }
      ptVerdict(uA_ema, m);
      Serial.printf("%.1f psi | %.3f mA (instant %.3f) | %s\n", psiNow(), uA_ema / 1000.0f, loop_uA / 1000.0f, m);
      break;
    case W_SERVO:
      servoVerdict(servo_mV, m);
      Serial.printf("servo rail %.2f V | pulse %u us | valve %u%% | %s\n", servo_mV / 1000.0f, pulseUs, valve, m);
      break;
    case W_ALL:
      Serial.printf("%s v%u | laser %s | az %+.2f g | temp %s | %s | servo %.2f V | link %s\n", stateName(), valve,
                    laserOk ? (hm < 0 ? "--" : String(hm).c_str()) : "LOST", acc[2] / 1000.0f,
                    tempOk ? String(tempC100 / 100.0f, 2).c_str() : "FAIL", supplyText().c_str(), servo_mV / 1000.0f, linkUp ? "up" : "DOWN");
      break;
  }
}
void printCsvHeader() {
  Serial.println("t_ms,state,valve_pct,laser_mm,laser_ok,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_C,temp_ok,loop_mA,psi,servo_V,link,rssi_dBm,i2c_err");
}
void printCsv(uint32_t now) {
  int hm = heightMm();
  Serial.printf("%lu,%s,%u,%s,%d,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%s,%d,%.3f,%.1f,%.2f,%d,%d,%u\n",
                (unsigned long)now, stateName(), valve, hm < 0 ? "" : String(hm).c_str(), laserOk ? 1 : 0,
                acc[0] / 1000.0f, acc[1] / 1000.0f, acc[2] / 1000.0f, gyr[0] / 10.0f, gyr[1] / 10.0f, gyr[2] / 10.0f,
                tempOk ? String(tempC100 / 100.0f, 2).c_str() : "", tempOk ? 1 : 0,
                PT_FITTED ? uA_ema / 1000.0f : 0.0f, PT_FITTED ? psiNow() : par[P_P_ASSUMED], servo_mV / 1000.0f, linkUp ? 1 : 0, rssiNow, i2cErr);
}

void printFly() {
  Serial.printf("flight state %s (%s) | h %.3f m, v %+.3f m/s, target %.3f m | valve %.1f%% | thrust asked %.1f N, available %.1f N\n",
                FSTATE_NAME[fstate], FR_TEXT[freason], hEst, vEst, href, valveCmdF, Fcmd, Favail);
  const char *pfn[11] = {"laser", "on pad", "IMU 1 g", "servo power", "pressure sensor", "supply psi", "thrust margin", "link", "E-stop clear", "valve shut", "temperature"};
  Serial.print("pre-flight:");
  for (int i = 0; i < 11; i++) { if (!PT_FITTED && (i == 4 || i == 5)) continue; Serial.printf(" %s %s |", pfn[i], (preflight & (1 << i)) ? "ok" : "NO"); }
  Serial.println();
  for (int i = 0; i < P_COUNT; i++) Serial.printf("  %2d %-14s %10.4g  (default %g, %g..%g)\n", i, PDEF[i].name, par[i], PDEF[i].def, PDEF[i].lo, PDEF[i].hi);
}


// =====================================================================
// THRUST / NOZZLE TESTS (v1.5): scripted valve openings with a 100/s CSV log
// =====================================================================
void testPrefsLoad() { prefs.begin("tg-test", true); pmaxPsi = prefs.getFloat("pmax", 4500.0f); prefs.end(); }
void testPrefsSave() { prefs.begin("tg-test", false); prefs.putFloat("pmax", pmaxPsi); prefs.end(); }
float psiFast() { return psiFrom(uA_fast); }
uint32_t testActiveMs() {
  if (tKind == 1) return (uint32_t)(tHoldS * 1000);
  if (tKind == 2) return (uint32_t)(tHoldS * 1000) * tN;
  if (tKind == 3) return (uint32_t)(tRampS * 2000);
  return 0;
}
void testPrintPlan() {
  if (tKind == 1) Serial.printf("TEST %u: BURN, valve %u%% for %.1f s, then shut", testNo + 1, tPct[0], tHoldS);
  else if (tKind == 2) {
    Serial.printf("TEST %u: STEPS, %.1f s each at", testNo + 1, tHoldS);
    for (int i = 0; i < tN; i++) Serial.printf(" %u%%", tPct[i]);
    Serial.print(", then shut");
  } else if (tKind == 3) Serial.printf("TEST %u: RAMP, 0 -> 100 %% over %.1f s, back to 0 over %.1f s", testNo + 1, tRampS, tRampS);
  Serial.printf(". Aborts above %.0f psi.\n", pmaxPsi);
}
bool testCanRun(bool quiet) {
  const char *why = nullptr;
  if (state != SAFE || linkUp) why = "only SAFE with NO ground station link (turn the ground station off)";
  else if (pgTrip) why = "power protection is on (type power)";
  else if (!benchMode) why = "bench mode is off: type  bench on  first";
  else if (!servoPwr) why = "no servo power: battery in? UBEC on?";
  else if (!ptHealthy(uA_ema)) why = "pressure sensor not reading 4-20 mA (type pt)";
  if (why && !quiet) Serial.printf("refused: %s\n", why);
  return !why;
}
void testSetup(uint8_t kind, String arg) {
  float a = 0; int v[TEST_MAX_STEPS + 1]; int n = 0;
  const char *c = arg.c_str();
  if (kind == 1) {
    int pct = -1; float sec = 0;
    if (sscanf(c, "%d %f", &pct, &sec) != 2 || pct < 1 || pct > 100 || sec < 0.2f || sec > 20) { Serial.println("burn <1-100 %> <0.2-20 s>, e.g. burn 100 3"); return; }
    tPct[0] = pct; tN = 1; tHoldS = sec;
  } else if (kind == 2) {
    char *end; a = strtof(c, &end);
    while (n < TEST_MAX_STEPS + 1) { while (*end == ' ') end++; if (!*end) break; char *e2; long x = strtol(end, &e2, 10); if (e2 == end) break; v[n++] = x; end = e2; }
    bool ok = a >= 0.2f && a <= 10 && n >= 1 && n <= TEST_MAX_STEPS;
    for (int i = 0; i < n && ok; i++) ok = v[i] >= 0 && v[i] <= 100;
    if (!ok) { Serial.println("steps <0.2-10 s each> <pct> <pct> ... (1-8 openings), e.g. steps 2 25 50 75 100"); return; }
    tHoldS = a; tN = n; for (int i = 0; i < n; i++) tPct[i] = v[i];
  } else {
    a = arg.toFloat();
    if (a < 1 || a > 15) { Serial.println("ramp <1-15 s>, e.g. ramp 5"); return; }
    tRampS = a; tN = 0;
  }
  tKind = kind;
  if (testActiveMs() > TEST_MAX_MS) { Serial.printf("refused: longer than %lu s in total\n", (unsigned long)(TEST_MAX_MS / 1000)); tKind = 0; return; }
  testPrintPlan();
  if (!testCanRun(false)) { tPending = false; return; }
  tPending = true; tPendingAt = millis();
  Serial.println("Tank / line ready, test stand clear, load cell logging? Type  go  to start (within 30 s). Enter during the test = SHUT.");
}
void testCsvHeader() { Serial.println("t_ms,phase,valve_pct,pulse_us,loop_mA,psi_fast,psi_smooth,servo_V,az_g,laser_mm"); }
void testStart() {
  if (!tPending || millis() - tPendingAt > 30000) { tPending = false; Serial.println("nothing to start: set up a test first (burn / steps / ramp)"); return; }
  if (!testCanRun(false)) { tPending = false; return; }
  tPending = false; testOn = true; tShut = false; testNo++;
  watchWhat = W_NONE; csvHz = 0;
  tActiveMs = testActiveMs();
  tStart = millis() + TEST_PRE_MS;                    // t = 0 at the open command
  tLastLog = 0; tBufN = 0; tPeak = -1e9; tPeakT = 0; tVmin = 99; tBaseSum = 0; tBaseN = 0; tOverN = 0; tLostSince = 0; tAbortWhy[0] = 0;
  setValve(0);
  Serial.printf("\n=== TEST %u START ===  ", testNo); testPrintPlan();
  testCsvHeader();
}
void testAbort(const char *why) {
  if (!testOn || tAbortWhy[0]) return;                         // report each test's abort once
  setValve(0);
  if (!tAbortWhy[0]) snprintf(tAbortWhy, sizeof tAbortWhy, "%s", why);
  if (!tShut) { tShut = true; tShutAt = millis(); }
  Serial.printf("# ABORT: %s. Valve SHUT, logging 2 s more\n", why);
}
float testValveAt(int32_t t, const char *&phase) {
  if (t < 0) { phase = "pre"; return 0; }
  if (tShut || (uint32_t)t >= tActiveMs) { phase = "post"; return 0; }
  if (tKind == 1) { phase = "open"; return tPct[0]; }
  if (tKind == 2) {
    static char ph[14];
    int i = min((int)(t / (int32_t)(tHoldS * 1000)), tN - 1);
    snprintf(ph, sizeof ph, "s%d", i + 1); phase = ph;
    return tPct[i];
  }
  float half = tRampS * 1000;
  if (t < half) { phase = "up"; return 100.0f * t / half; }
  phase = "down"; return 100.0f * (2 * half - t) / half;
}
void testSummary() {
  float hz = 1000.0f / TEST_EVERY_MS;
  Serial.printf("\n=== TEST %u SUMMARY ===\n", testNo);
  testPrintPlan();
  Serial.printf("  result      : %s\n", tAbortWhy[0] ? tAbortWhy : "completed");
  Serial.printf("  baseline    : %.0f psi (valve shut, the 1 s before opening)\n", tBase);
  Serial.printf("  peak        : %.0f psi at t = %.2f s\n", tPeak, tPeakT);
  if (tKind == 1 || tKind == 2) {
    uint32_t segN = (uint32_t)(tHoldS * hz);
    int segs = tKind == 1 ? 1 : tN;
    for (int i = 0; i < segs; i++) {
      uint32_t a = i * segN + segN / 2, b = (i + 1) * segN;      // second half of each step = steady part
      if (b > tBufN) break;
      double sum = 0; float lo = 1e9, hi = -1e9;
      for (uint32_t k = a; k < b; k++) { sum += tBuf[k]; lo = min(lo, tBuf[k]); hi = max(hi, tBuf[k]); }
      float mean = sum / (b - a);
      Serial.printf("  step %d (%3u%%): steady %.0f psi (range %.0f-%.0f over its 2nd half)", i + 1, tPct[i], mean, lo, hi);
      if (i == 0) {                                             // rise time on the first opening
        float rise = mean - tBase, t10 = -1, t90 = -1;
        if (rise > 20) for (uint32_t k = 0; k < b; k++) {
          if (t10 < 0 && tBuf[k] >= tBase + 0.1f * rise) t10 = k / hz;
          if (t90 < 0 && tBuf[k] >= tBase + 0.9f * rise) { t90 = k / hz; break; }
        }
        if (t10 >= 0 && t90 >= 0) Serial.printf(", rise 10-90 %% in %.2f s (starts %.2f s after the open command)", t90 - t10, t10);
      }
      Serial.println();
    }
    if (tKind == 1 && segN > 20 && segN <= tBufN) {            // blow-down over the burn
      float s0 = 0, s1 = 0; uint32_t w = segN / 10, a = segN / 2;
      for (uint32_t k = a; k < a + w; k++) s0 += tBuf[k];
      for (uint32_t k = segN - w; k < segN; k++) s1 += tBuf[k];
      s0 /= w; s1 /= w;
      Serial.printf("  blow-down   : %.0f -> %.0f psi over the 2nd half of the burn (%.0f psi/s)\n", s0, s1, (s1 - s0) / ((segN - w - a) / hz));
    }
  }
  Serial.printf("  servo supply: lowest %.2f V %s\n", tVmin, tVmin < 5.4f ? "(UNDER 5.4 V: battery or UBEC struggling)" : "(ok)");
  Serial.printf("  samples     : %u kept at %.0f per second. Copy the CSV lines between START and SUMMARY into a .csv file\n", tBufN, hz);
  Serial.println("===========================\n");
}
void testTask(uint32_t now) {
  if (tPending && now - tPendingAt > 30000) { tPending = false; Serial.println("(test set-up expired: set it up again)"); }
  if (!testOn) return;
  benchLastMs = now;                                           // the test counts as bench activity
  if (pgTrip) testAbort("power protection tripped (servo supply)");
  if (!benchMode || linkUp || state != SAFE) testAbort("bench mode ended (ground station connected?)");
  if (now - tLastLog < TEST_EVERY_MS) return;
  tLastLog = now;
  int32_t t = (int32_t)(now - tStart);
  const char *phase;
  float pct = testValveAt(t, phase);
  if (!tShut && t >= 0 && (uint32_t)t >= tActiveMs) { tShut = true; tShutAt = now; }
  if (!pgTrip) { if (tKind == 3) setValveF(pct); else setValve((uint8_t)lroundf(pct)); }
  float pf = psiFast();
  if (t < 0) { tBaseSum += pf; tBaseN++; tBase = tBaseSum / tBaseN; }
  else {
    if (tBufN < TEST_BUF) tBuf[tBufN++] = pf;
    if (pf > tPeak) { tPeak = pf; tPeakT = t / 1000.0f; }
    float sv = servo_mV / 1000.0f; if (sv < tVmin) tVmin = sv;
    if (!tShut) {
      tOverN = pf > pmaxPsi ? tOverN + 1 : 0;
      if (tOverN >= 3) { char b[80]; snprintf(b, sizeof b, "pressure %.0f psi over pmax %.0f", pf, pmaxPsi); testAbort(b); }
      if (uA_fast < 3300) { if (!tLostSince) tLostSince = now; } else tLostSince = 0;
      if (tLostSince && now - tLostSince > 200) testAbort("pressure signal lost (under 3.3 mA)");
    }
  }
  int hm = heightMm();
  Serial.printf("%ld,%s,%.1f,%u,%.3f,%.0f,%.0f,%.2f,%.3f,%s\n", (long)t, phase, tKind == 3 ? valveCmdF : (float)valve, pulseUs,
                uA_fast / 1000.0f, pf, psiNow(), servo_mV / 1000.0f, acc[2] / 1000.0f, hm < 0 ? "" : String(hm).c_str());
  if (tShut && now - tShutAt >= TEST_POST_MS) { testOn = false; setValve(0); testSummary(); }
}

// =====================================================================
// CONSOLE: command parser
// =====================================================================
void doCommand(String line) {
  line.trim(); line.toLowerCase();
  if (!line.length()) return;
  String cmd = line, arg = "";
  int gapAt = line.indexOf(' ');
  if (gapAt > 0) { cmd = line.substring(0, gapAt); arg = line.substring(gapAt + 1); arg.trim(); }
  long n = arg.toInt();
  bool hasNum = arg.length() && (isDigit(arg[0]) || arg[0] == '-');

  if (cmd == "help" || cmd == "?" || cmd == "h") printHelp();
  else if (cmd == "stop" || cmd == "x" || cmd == "shut") {
    if (state == ARMED) { goFailsafe(R_ESTOP); Serial.println("local E-stop: disarm and arm again from the ground to clear"); }
    else { setValve(0); if (benchMode) benchLastMs = millis(); Serial.println("valve SHUT"); }
  }
  else if (cmd == "check" || cmd == "test" || cmd == "selftest") cmdCheck();
  else if (cmd == "status" || cmd == "s") printStatus();
  else if (cmd == "laser") { if (!refuseIfArmed()) testLaser(30); }
  else if (cmd == "imu") { if (!refuseIfArmed()) testImu(50); }
  else if (cmd == "temp") { if (!TEMP_FITTED) Serial.println("no temperature probe on this build (TEMP_FITTED = false)"); else if (!refuseIfArmed()) testTemp(); }
  else if (cmd == "pt" || cmd == "pressure") { if (!refuseIfArmed()) testPt(); }
  else if (cmd == "servo") testServo();
  else if (cmd == "radio" || cmd == "link") testRadio();
  else if (cmd == "scan") cmdScan();
  else if (cmd == "stats") printStats();
  else if (cmd == "clear") { st = Stats{}; i2cErr = 0; Serial.println("counters cleared"); }
  else if (cmd == "map" || cmd == "pins") printMap();
  else if (cmd == "version") Serial.printf("TG vehicle %s, packet format %u, built %s %s\n", VERSION, PROTO, __DATE__, __TIME__);
  else if (cmd == "report") { reportOn = arg != "off"; Serial.printf("2 s report %s\n", reportOn ? "on" : "off"); }
  else if (cmd == "watch" || cmd == "w") {
    watchWhat = arg == "laser" ? W_LASER : arg == "imu" ? W_IMU : arg == "temp" ? W_TEMP : (arg == "pt" || arg == "pressure") ? W_PT :
                arg == "servo" ? W_SERVO : (arg == "all" || arg == "") ? W_ALL : W_NONE;
    if (watchWhat == W_NONE) Serial.println("watch laser | imu | temp | pt | servo | all");
    else { csvHz = 0; Serial.println("live view: press Enter to stop"); }
  }
  else if (cmd == "csv") {
    if (arg == "off" || (hasNum && n == 0)) { csvHz = 0; Serial.println("csv off"); }
    else { csvHz = hasNum ? constrain(n, 1, 50) : 10; watchWhat = W_NONE; printCsvHeader(); }
  }
  else if (cmd == "zero") calApply(CAL_ZERO, 0);
  else if (cmd == "pcal") { if (hasNum) calApply(CAL_SPAN, (int16_t)n); else Serial.println("pcal <gauge psi>, e.g. pcal 300"); }
  else if (cmd == "lcal") { if (hasNum) calApply(CAL_LASER, (int16_t)n); else Serial.println("lcal <true mm>, e.g. lcal 300"); }
  else if (cmd == "calclear") calApply(CAL_CLEAR, 0);
  else if (cmd == "cal") Serial.printf("pressure zero %.3f mA, span %.4f, range 0-%.0f psi | laser offset %+d mm (raw %.0f mm) | valve shut %u us, open %u us\n",
                                      zero_uA / 1000.0f, span, ptFull, laserOff, laserEma, shutUs, openUs);
  else if (cmd == "ptrange") {
    if (!hasNum || n < 100 || n > 20000) Serial.printf("ptrange <full-scale psi>, now %.0f. Use 5000 for McMaster 3196K611\n", ptFull);
    else { ptFull = n; span = 1.0f; calSave(); Serial.printf("transmitter range 0-%.0f psi saved, span reset to 1. Now: vent and type zero, then pcal against a gauge\n", ptFull); }
  }
  else if (cmd == "bench") {
    if (arg == "off") { benchMode = false; setValve(0); Serial.println("bench mode OFF, valve shut"); }
    else if (pgTrip) Serial.printf("refused: power protection is on (%s). Fix it, then: power ok\n", pgWhy);
    else if (state != SAFE || linkUp) Serial.println("refused: bench mode only works SAFE with no ground station link (turn the ground off)");
    else { benchMode = true; benchLastMs = millis(); Serial.println("BENCH MODE ON: horn off the valve (or Prop's OK, line NOT pressurised). valve <0-100>, us <pulse>, sweep, stop"); }
  }
  else if (cmd == "valve" || cmd == "v") {
    if (pgTrip) Serial.printf("refused: power protection is on (%s). Type power\n", pgWhy);
    else if (!benchMode) Serial.println("bench mode is off (bench on). In flight the valve is commanded from the ground station");
    else if (!hasNum) Serial.println("valve <0-100>");
    else { setValve((uint8_t)constrain(n, 0, 100)); benchLastMs = millis(); Serial.printf("valve %u%% (pulse %u us)\n", valve, pulseUs); }
  }
  else if (cmd == "us") {
    if (pgTrip) Serial.printf("refused: power protection is on (%s). Type power\n", pgWhy);
    else if (!benchMode) Serial.println("bench mode is off (bench on)");
    else if (!hasNum || n < 100 || n > 2900) Serial.println("us <100-2900>");
    else { writePulse((uint16_t)n); rawPulse = true; benchLastMs = millis(); Serial.printf("pulse %u us%s. When it sits exactly shut/open: setshut %u / setopen %u\n", pulseUs, (n < 500 || n > 2500) ? " (beyond the servo's rated 500-2500: if it buzzes or strains, go back now)" : "", pulseUs, pulseUs); }
  }
  else if (cmd == "setshut" || cmd == "setopen") {
    if (state == ARMED) Serial.println("disarm first");
    else if (!hasNum || n < 100 || n > 2900) Serial.printf("%s <100-2900 us>\n", cmd.c_str());
    else {
      if (cmd == "setshut") shutUs = n; else openUs = n;
      if (shutUs == openUs) { Serial.println("shut and open can't be the same, not saved"); calLoad(); }
      else { servoSave(); Serial.printf("saved: shut %u us, open %u us\n", shutUs, openUs); if (!rawPulse) setValve(valve); }
    }
  }
  else if (cmd == "sweep") cmdSweep();
  else if (cmd == "burn")  testSetup(1, arg);
  else if (cmd == "steps") testSetup(2, arg);
  else if (cmd == "ramp")  testSetup(3, arg);
  else if (cmd == "go")    testStart();
  else if (cmd == "pmax") {
    if (!hasNum || n < 50 || n > 5000) Serial.printf("pmax <50-5000 psi>: a test shuts the valve above this (now %.0f psi)\n", pmaxPsi);
    else { pmaxPsi = n; testPrefsSave(); Serial.printf("tests abort above %.0f psi (saved)\n", pmaxPsi); }
  }
  else if (cmd == "supply") {
    if (!hasNum) Serial.printf("supply <psi>: regulator outlet pressure for the thrust model (now %.0f psi)\n", par[P_P_ASSUMED]);
    else if (applyPar(P_P_ASSUMED, (float)n)) Serial.printf("  max thrust at full open now %.1f N (vehicle weight %.1f N)\n", thrustMax(par[P_P_ASSUMED]), par[P_MASS] * G);
  }
  else if (cmd == "thrustcal") {
    float meas = arg.toFloat();
    float model1 = thrustMax(par[P_P_ASSUMED]) / max(1e-6f, par[P_THRUST_SCALE]);   // model at scale 1
    if (!(meas > 0.5f)) Serial.printf("thrustcal <N>: steady load-cell thrust with the valve 100 %% open at p_assumed %.0f psi. Model at scale 1 gives %.1f N\n", par[P_P_ASSUMED], model1);
    else {
      float sc = meas / model1;
      Serial.printf("measured %.1f N / model %.1f N at %.0f psi -> thrust_scale %.3f\n", meas, model1, par[P_P_ASSUMED], sc);
      if (applyPar(P_THRUST_SCALE, sc)) {
        float need = par[P_THRUST_MARGIN] * par[P_MASS] * G;
        Serial.printf("  max thrust %.1f N, START needs %.1f N (%.2f x weight): %s\n", thrustMax(par[P_P_ASSUMED]), need, par[P_THRUST_MARGIN],
                      thrustMax(par[P_P_ASSUMED]) >= need ? "OK" : "NOT ENOUGH: raise the regulator pressure or lighten the vehicle");
      }
    }
  }
  else if (cmd == "power") {
    if (arg == "ok") {
      if (!pgTrip) Serial.println("power protection is not tripped");
      else if (servo_mV < PG_OK_LO_MV || servo_mV > PG_OK_HI_MV) Serial.printf("refused: servo supply %.2f V is not 5.6-6.6 V yet\n", servo_mV / 1000.0f);
      else if (par[P_USE_PT] > 0.5f && pgPtSeen && uA_ema < 3500) Serial.printf("refused: pressure loop %.2f mA, still too low (battery?)\n", uA_ema / 1000.0f);
      else if (linkUp && armReq) Serial.println("refused: disarm first");
      else { pgTrips = 0; pgClear("power ok typed"); }
    } else {
      Serial.printf("power protection: %s%s\n", pgTrip ? "TRIPPED: " : "ok, watching", pgTrip ? pgWhy : "");
      if (PT_FITTED) Serial.printf("  servo supply %.2f V (trips < 5.40 V or > 6.90 V), pressure loop %.2f mA (trips < 3.30 mA once it was healthy)\n",
                    servo_mV / 1000.0f, uA_ema / 1000.0f);
      else Serial.printf("  servo supply %.2f V (trips < 5.40 V or > 6.90 V, or 4 off/on changes in 10 s)\n", servo_mV / 1000.0f);
      Serial.printf("  servo signal %s, trips since power-up %u%s\n", pgCut ? "OFF" : "on", pgTrips, pgLatched ? " (latched: type power ok after fixing)" : "");
    }
  }
  else if (cmd == "fly") printFly();
  else if (cmd == "pset") {
    int sp2 = arg.indexOf(' ');
    if (sp2 < 0) Serial.println("pset <n> <value>   (type fly for the list)");
    else applyPar((uint8_t)arg.substring(0, sp2).toInt(), arg.substring(sp2 + 1).toFloat());
  }
  else if (cmd == "pdefaults") applyPar(255, 0);
  else if (cmd == "unpair") { if (state == ARMED) Serial.println("disarm first"); else unpair(); }
  else if (cmd == "reboot" || cmd == "restart") { if (!refuseIfArmed()) { Serial.println("rebooting..."); Serial.flush(); delay(100); ESP.restart(); } }
  else Serial.printf("unknown command '%s': type help\n", cmd.c_str());
}

// =====================================================================
// AUTONOMOUS FLIGHT: the logic (port of the Circuit Bench flight code)
// =====================================================================
// ball-valve flow-area curve, area fraction at 0, 10, ... 90 degrees (same as the Circuit Bench)
const float BALL[10] = {0.0f, 0.02f, 0.06f, 0.13f, 0.22f, 0.35f, 0.5f, 0.68f, 0.86f, 1.0f};
float ballInv(float f) {
  f = constrain(f, 0.0f, 1.0f);
  for (int i = 0; i < 9; i++) if (f <= BALL[i + 1]) return (i + (f - BALL[i]) / max(1e-6f, BALL[i + 1] - BALL[i])) / 9.0f;
  return 1.0f;
}
const float CV_M2 = 6.4516e-4f / 38.0f;   // m^2 of effective orifice per unit Cv (Circuit Bench assumption)
float areaThroat() { float d = par[P_THROAT_MM] / 1000.0f; return 0.78539816f * d * d; }
float pSupply() { return (par[P_USE_PT] > 0.5f && ptHealthy(uA_ema)) ? max(0.0f, psiNow()) : par[P_P_ASSUMED]; }
float kEff() { return par[P_K_THRUST] * par[P_THRUST_SCALE]; }
float rMax() { return par[P_VALVE_CV] * CV_M2 / areaThroat(); }
float thrustMax(float p) { float r = rMax(); return kEff() * p * r / sqrtf(1.0f + r * r); }
String supplyText() {
  char b[48];
  if (PT_FITTED) snprintf(b, sizeof b, "%.1f psi (%.2f mA)", psiNow(), uA_ema / 1000.0f);
  else snprintf(b, sizeof b, "supply %.0f psi set, max %.1f N", par[P_P_ASSUMED], thrustMax(par[P_P_ASSUMED]));
  return String(b);
}
// valve opening (%) that gives thrust F at supply pressure p; sat = the valve can't give that much
float valveForThrust(float F, float p, bool &sat) {
  float qraw = F / max(1.0f, kEff() * p);
  float q = constrain(qraw, 0.0f, 0.97f), r = q / sqrtf(1.0f - q * q);
  float f = r / rMax();
  sat = qraw >= 0.97f || f >= 1.0f;
  return 100.0f * ballInv(f);
}

void setF(uint8_t s, uint8_t why, uint32_t now) {
  if (fstate == s && freason == why) return;
  bool wasFlying = isFlying(fstate);
  fstate = s; freason = why; tState = now;
  state = (s == F_IDLE) ? SAFE : (s == F_ABORT || s == F_FAILSAFE) ? FAILSAFE : ARMED;
  if (s == F_ABORT || s == F_FAILSAFE) { needDisarm = true; failsafes++; reason = (why == FR_LINK_PAD) ? R_LINK : R_ESTOP; }
  else if (s == F_IDLE) reason = R_NONE;
  if (s == F_ARMED) missionAck = missionSeqRx;
  if (s == F_DESCEND || s == F_LAND) { href = min(href, hEst); tdT = 0; lowLongT = 0; }
  if (s == F_LAND) blindMs = (uint32_t)((max(0.0f, hEst) / par[P_LAND_MPS] + 2.0f) * 1000.0f);
  if (wasFlying && !isFlying(s)) lastFlightMs = now - tMission;
  if (s == F_ABORT || s == F_FAILSAFE || s == F_TOUCHDOWN || s == F_DONE || s == F_IDLE) setValve(0);
  Serial.printf(">>> %s (%s)\n", FSTATE_NAME[s], FR_TEXT[why]);
}

// height and vertical speed: IMU predicts, laser corrects (complementary filter, Circuit Bench gains)
void estimate(float dt, uint32_t now, bool flying) {
  int hm = heightMm();
  bool newLaser = laserSeq != laserSeqUsed && hm >= 0;
  if (newLaser) hMeasF = hMeasF < 0 ? hm : hMeasF + 0.3f * (hm - hMeasF);
  if (!flying && imuOk) {                                  // learn gravity on the pad
    for (int k = 0; k < 3; k++) f0[k] += 0.02f * (acc[k] - f0[k]);
    float m = sqrtf(f0[0] * f0[0] + f0[1] * f0[1] + f0[2] * f0[2]);
    f0ok = m > 850.0f && m < 1150.0f;
  }
  float aUp = 0;
  if (imuOk && f0ok) {
    float m2 = f0[0] * f0[0] + f0[1] * f0[1] + f0[2] * f0[2];
    aUp = G * ((acc[0] * f0[0] + acc[1] * f0[1] + acc[2] * f0[2]) / m2 - 1.0f);
  }
  if (!flying) {                                           // on the pad the laser is the truth
    if ((fstate == F_IDLE || fstate == F_ARMED) && hMeasF >= 0) padMm = hMeasF;
    hEst = hMeasF >= 0 ? (hMeasF - padMm) / 1000.0f : 0.0f;
    vEst = 0; aEst = 0; vAvg = 0; hAvg = hEst;
    laserSeqUsed = laserSeq; tLaserPrev = tLaserGood;
    return;
  }
  aEst = aUp;
  vEst += aEst * dt; hEst += vEst * dt;
  if (newLaser) {
    float hmeas = (hm - padMm) / 1000.0f, r = hmeas - hEst, dtm = (tLaserGood - tLaserPrev) / 1000.0f;
    float al = imuOk ? par[P_FUSE_A] : min(1.0f, par[P_FUSE_A] * 1.4f), be = imuOk ? par[P_FUSE_B] : par[P_FUSE_B] * 2.0f;
    hEst += al * r;
    if (dtm > 0.005f && dtm < 0.3f) vEst += be * r / dtm;
    tLaserPrev = tLaserGood; laserSeqUsed = laserSeq;
  }
  vAvg += (vEst - vAvg) * min(1.0f, dt / 0.2f);
  hAvg += (hEst - hAvg) * min(1.0f, dt / 0.1f);
}

uint16_t preflightBits(uint32_t now) {
  uint16_t b = 0;
  int hm = heightMm();
  bool fresh = laserOk && hm >= 0 && now - tLaserGood < 150;
  if (fresh) b |= PF_LASER;
  if (fresh && hm < par[P_PAD_MAX_MM]) b |= PF_PAD;
  float am = sqrtf((float)acc[0] * acc[0] + (float)acc[1] * acc[1] + (float)acc[2] * acc[2]);
  if (imuOk && f0ok && am > 850.0f && am < 1150.0f) b |= PF_IMU;
  if (servoPwr && !pgTrip) b |= PF_SERVO;
  bool pt = ptHealthy(uA_ema);
  if (pt) b |= PF_PT;
  if (pt && psiNow() >= par[P_MIN_FLY_PSI]) b |= PF_PSI;
  if (thrustMax(pSupply()) >= par[P_THRUST_MARGIN] * par[P_MASS] * G) b |= PF_THRUST;
  if (linkUp) b |= PF_LINK;
  if (!estopCmd && !abortCmd) b |= PF_ESTOP;
  if (valveCmdF < 0.5f) b |= PF_VALVE;
  if (tempOk) b |= PF_TEMP;
  return b;
}
uint8_t goRefusal(uint16_t b) {
  if (fstate != F_ARMED || !(b & PF_ESTOP) || !(b & PF_LINK)) return FR_GO_STATE;
  if (!(b & PF_SERVO)) return FR_GO_SERVO;
  if (!(b & PF_LASER)) return FR_GO_LASER;
  if (!(b & PF_PAD)) return FR_GO_PAD;
  if (!(b & PF_IMU)) return FR_GO_IMU;
  if (par[P_USE_PT] > 0.5f) { if (!(b & PF_PT)) return FR_GO_PT; if (!(b & PF_PSI)) return FR_GO_PSI; }
  if (!(b & PF_THRUST)) return FR_GO_THRUST;
  return FR_NONE;
}
void startMission(uint32_t now) {
  if (hMeasF >= 0) padMm = hMeasF;                         // tare: the pad is height 0
  hEst = 0; vEst = 0; Iv = 0; href = 0; tdT = 0; lowT = 0; hovSumF = 0; hovN = 0; Fcmd = 0; satT = 0; kLive = 1; Iused = 0; Ineed = 0;
  pStart = pSupply();
  laserSeqUsed = laserSeq; tLaserPrev = tLaserGood;
  tMission = now;
  setF(F_CLIMB, FR_START, now);
}
// after a good hover: how much thrust did the valve really give? (move half way to the measured answer)
void learnThrust() {
  if (par[P_LEARN] < 0.5f || hovN < 50) return;
  float Favg = (float)(hovSumF / hovN), W = par[P_MASS] * G;
  if (Favg < 0.3f * W) return;
  float s = par[P_THRUST_SCALE] * (1.0f + 0.5f * (W / Favg - 1.0f));
  s = constrain(s, PDEF[P_THRUST_SCALE].lo, PDEF[P_THRUST_SCALE].hi);
  Serial.printf("learned: thrust scale %.3f -> %.3f (hover asked for %.1f N, weight is %.1f N)\n", par[P_THRUST_SCALE], s, Favg, W);
  par[P_THRUST_SCALE] = s; parSave();
}

// the whole flight: called every 10 ms from loop()
void flightStep(uint32_t now) {
  uint32_t us = micros();
  float dt = tCtlUs ? (us - tCtlUs) / 1e6f : 0.01f;
  tCtlUs = us;
  dt = constrain(dt, 0.002f, 0.05f);
  if (fstate != F_ARMED) missionAck = missionSeqRx;        // a START only counts while ARMED
  bool flying = isFlying(fstate);
  estimate(dt, now, flying);
  preflight = preflightBits(now);
  float W = par[P_MASS] * G, p = pSupply();
  // thrust available at full open: the model, corrected by what this hover has measured (real / model)
  if (fstate == F_HOVER && hovN >= 25) kLive = constrain(W / (float)(hovSumF / hovN), 0.4f, 2.0f);
  else if (!isFlying(fstate)) kLive = 1.0f;
  Favail = thrustMax(p) * kLive;

  switch (fstate) {
    case F_IDLE:
      Fcmd = 0;
      if (!benchMode && (valve || rawPulse)) setValve(0);
      if (linkUp && armReq && !estopCmd && !abortCmd && !needDisarm) {
        if (armReq == 1 && (!servoPwr || pgTrip)) { if (freason != FR_ARM_SERVO) { freason = FR_ARM_SERVO; Serial.println(pgTrip ? "arm refused: power protection is on (type power)" : "arm refused: no servo power"); } }
        else setF(F_ARMED, FR_ARMED, now);
      }
      return;
    case F_ARMED:
      Fcmd = 0;
      if (!linkUp)   { setF(F_FAILSAFE, FR_LINK_PAD, now); return; }
      if (estopCmd)  { setF(F_FAILSAFE, FR_ESTOP, now); return; }
      if (abortCmd)  { setF(F_FAILSAFE, FR_ABORT_CMD, now); return; }
      if (!armReq)   { setF(F_IDLE, FR_DISARMED, now); return; }
      if (pgTrip && armReq == 1) { setF(F_FAILSAFE, FR_NO_SERVO, now); return; }   // power protection
      if (missionSeqRx != missionAck) {
        missionAck = missionSeqRx;
        if (cmdMode == MODE_GO) {
          uint8_t r = goRefusal(preflight);
          if (r) { freason = r; Serial.printf("GO refused: %s\n", FR_TEXT[r]); }
          else { startMission(now); return; }
        }
      }
      { float v = (cmdMode == MODE_MANUAL) ? (float)cmdValve : 0.0f; if (fabsf(v - valveCmdF) > 0.01f || rawPulse) setValveF(v); }
      return;
    case F_TOUCHDOWN:
      Fcmd = 0;
      if (valve || rawPulse) setValve(0);
      if (now - tState >= 500) { learnThrust(); setF(F_DONE, FR_LANDED, now); }
      return;
    case F_DONE: case F_ABORT: case F_FAILSAFE:
      Fcmd = 0;
      if (valve || rawPulse) setValve(0);
      if (linkUp && !armReq) setF(F_IDLE, FR_DISARMED, now);
      return;
    default: break;                                        // CLIMB, HOVER, DESCEND, LAND
  }

  float mt = (now - tMission) / 1000.0f, hov = par[P_HOVER_M];
  bool stale = (now - tLaserGood) > 150;
  // ---- stop now: valve shut
  if (linkUp && estopCmd) { setF(F_ABORT, FR_ESTOP, now); return; }
  if (linkUp && abortCmd) { setF(F_ABORT, FR_ABORT_CMD, now); return; }
  if (!servoPwr) { setF(F_ABORT, FR_NO_SERVO, now); return; }
  if (fstate == F_CLIMB && now - tState > (uint32_t)(par[P_LIFTOFF_S] * 1000.0f) && hEst < 0.02f) { setF(F_ABORT, FR_NO_LIFTOFF, now); return; }
  if (mt > par[P_MAX_FLIGHT_S] + 8.0f) { setF(F_ABORT, FR_HARD_TIMEOUT, now); return; }
  // ---- come down
  bool up = fstate == F_CLIMB || fstate == F_HOVER;
  if (fstate != F_LAND) {
    if (stale) setF(F_LAND, FR_LASER_LOST, now);
    else if (hEst > hov + par[P_OVER_M]) setF(F_LAND, FR_OVERHEIGHT, now);
    else if (up) {
      lowT = (Favail < par[P_AIR_MARGIN] * W) ? lowT + dt : 0.0f;
      satT = (valveCmdF >= 95.0f) ? satT + dt : 0.0f;
      float pDrop = (par[P_USE_PT] > 0.5f && ptHealthy(uA_ema) && pStart > 50.0f) ? (pStart - p) / pStart : 0.0f;
      bool budgetLow = par[P_IMPULSE_NS] > 0.0f && par[P_IMPULSE_NS] - Iused < Ineed;
      if (pgTrip) setF(F_DESCEND, FR_NO_SERVO, now);           // power protection: land while the servo still works
      else if (!linkUp) setF(F_DESCEND, FR_LINK_AIR, now);
      else if (!armReq) setF(F_DESCEND, FR_DISARM_AIR, now);
      else if (cmdMode == MODE_LAND) setF(F_DESCEND, FR_LAND_CMD, now);
      else if (mt > par[P_MAX_FLIGHT_S]) setF(F_DESCEND, FR_MAX_TIME, now);
      else if (budgetLow) setF(F_DESCEND, FR_GAS_BUDGET, now);
      else if (pDrop > par[P_PDROP]) setF(F_DESCEND, FR_PDROP, now);
      else if (lowT > 0.3f) setF(F_DESCEND, FR_LOW_THRUST, now);
      else if (satT > 0.5f) setF(F_DESCEND, FR_VALVE_SAT, now);
    }
  }
  if (fstate == F_LAND && stale && now - tState > blindMs) { setF(F_TOUCHDOWN, FR_BLIND_LAND, now); return; }
  // ---- profile
  if (fstate == F_CLIMB) {
    href = min(hov, href + par[P_CLIMB_MPS] * dt);
    if (href >= hov - 1e-4f && hEst > hov - 0.05f) setF(F_HOVER, FR_AT_HOVER, now);
  } else if (fstate == F_HOVER) {
    href = hov;
    if (now - tState > 500 && fabsf(vAvg) < 0.05f && fabsf(hEst - hov) < 0.03f) { hovSumF += Fcmd; hovN++; }
    if (now - tState >= (uint32_t)(par[P_HOVER_S] * 1000.0f)) setF(F_DESCEND, FR_HOVER_DONE, now);
  }
  if (fstate == F_DESCEND || fstate == F_LAND) {
    float rate = (fstate == F_LAND) ? par[P_LAND_MPS] : (hEst > par[P_FLARE_M] ? par[P_DESCEND_MPS] : par[P_FLARE_MPS]);
    href = max(-0.05f, href - rate * dt);
    // touchdown = low AND really stopped for 0.3 s (not just descending slowly), or parked low with the target
    // already below the pad for 1 s (stuck on the rails just above it)
    bool stopped = hAvg < par[P_TD_H_M] && fabsf(vAvg) < 0.02f;
    bool floorLong = hAvg < par[P_TD_H_M] && href <= -0.049f;
    tdT = stopped ? tdT + dt : 0.0f;
    lowLongT = floorLong ? lowLongT + dt : 0.0f;
    if (tdT >= 0.3f || lowLongT >= 1.0f) { setF(F_TOUCHDOWN, FR_TOUCHDOWN, now); return; }
  }
  // ---- controller: height -> speed (P) -> acceleration (PI) -> thrust -> valve
  float vff = 0;
  if (fstate == F_CLIMB && href < hov) vff = par[P_CLIMB_MPS];
  else if (fstate == F_DESCEND) vff = -(hEst > par[P_FLARE_M] ? par[P_DESCEND_MPS] : par[P_FLARE_MPS]);
  else if (fstate == F_LAND) vff = -par[P_LAND_MPS];
  float vref = constrain(vff + par[P_KP_H] * (href - hEst), -par[P_VMAX_DN], par[P_VMAX_UP]);
  float e = vref - vEst;
  float aref = constrain(par[P_KP_V] * e + par[P_KI_V] * Iv, par[P_AMIN], par[P_AMAX]);
  Fcmd = par[P_MASS] * (G + aref);
  bool sat = false;
  float pct = Fcmd <= 0 ? 0.0f : valveForThrust(Fcmd, p, sat);
  if (!((sat && e > 0) || (pct <= 0.0f && e < 0))) Iv = constrain(Iv + e * dt, -par[P_ILIM], par[P_ILIM]);   // anti-windup
  setValveF(pct);
  // gas budget: impulse used so far (the larger of model thrust and measured-corrected thrust: errs on the safe side),
  // and the impulse a controlled landing from here needs, with the reserve
  float Fnow = sat ? Favail : max(Fcmd, Fcmd * kLive);
  Iused += max(0.0f, Fnow) * dt;
  float tl = max(0.0f, hEst - par[P_FLARE_M]) / par[P_DESCEND_MPS] + min(max(hEst, 0.0f), par[P_FLARE_M]) / par[P_FLARE_MPS] + 0.5f;
  float Fhov = max(W, hovN ? (float)(hovSumF / hovN) : W);
  Ineed = Fhov * tl * (1.0f + par[P_RESERVE]);
}

// =====================================================================
void setup() {
  servoBegin();
  calLoad();
  parLoad();
  testPrefsLoad();
  setValve(0);
  pinMode(LED_RED, OUTPUT); pinMode(LED_GREEN, OUTPUT); pinMode(LED_BLUE, OUTPUT);
  rgb(false, false, true);
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}

  loadPair();
  startBus(Wire, A4, A5, 8);
  startBus(Wire1, D2, D3, 8);
  imuOk = imuInit() && imuSteady(40);
  if (!imuOk) { useSharedBus("IMU not steady on its own controller"); imuOk = imuInit() && imuSteady(20); }
  laserOk = laserInit();
  pinMode(PIN_OW, OUTPUT_OPEN_DRAIN); owRelease();
  bool tPresent = owReset();
  if (!tPresent) { tWhy = TW_NOPRES; tDqLow = !dqIdleHigh(); }
  for (int i = 0; i < 10; i++) { analogTask(); delay(2); }
  servoPwr = servo_mV > SERVO_PWR_MIN_MV;
  radioBegin();

  const char *pm, *sm; ptVerdict(uA_ema, pm); servoVerdict(servo_mV, sm);
  Serial.printf("\n=== TG-AV-003 VEHICLE  %s ===   (type help for commands, check for a full self-test)\n", VERSION);
  Serial.printf("last reset: %s\n", resetText());
  Serial.printf("this vehicle: %s\n", WiFi.macAddress().c_str());
  if (paired) printMac("paired with ground ", GROUND_MAC, "  (type unpair to forget it)");
  else Serial.println("not paired yet: will pair with the first TG ground station it hears");
  Serial.printf("laser       : %s\n", laserOk ? "ok" : "FAIL: not answering (type laser)");
  Serial.printf("IMU         : %s (%s)\n", imuOk ? "ok" : "FAIL (type imu)", dualBus ? "own I2C controller" : "shared controller");
  if (!TEMP_FITTED) Serial.println("temperature : not fitted on this build (TEMP_FITTED = false)");
  else Serial.printf("temperature : %s\n", tPresent ? "sensor answering, first reading in 1 s" : (tDqLow ? "FAIL: data line held LOW (type temp)" : "FAIL: no sensor answering (type temp)"));
  if (PT_FITTED) Serial.printf("pressure    : %.2f mA, %s\n", uA_ema / 1000.0f, pm);
  else Serial.printf("pressure    : no transmitter (v1.4). Model: p_assumed %.0f psi, thrust scale %.3f -> %.1f N max (weight %.1f N)\n",
                     par[P_P_ASSUMED], par[P_THRUST_SCALE], thrustMax(par[P_P_ASSUMED]), par[P_MASS] * G);
  Serial.printf("servo supply: %.2f V, %s\n", servo_mV / 1000.0f, sm);
  Serial.println(PT_FITTED ? "protection  : on (servo stops if its supply is < 5.4 V, > 6.9 V, flickers, or the pressure loop starves; type power)"
                            : "protection  : on (servo stops if its supply is < 5.4 V, > 6.9 V or flickers; type power)");
  if (PT_FITTED) Serial.printf("calibration : zero %.3f mA, span %.4f, range 0-%.0f psi, laser offset %+d mm, valve shut %u / open %u us\n",
                               zero_uA / 1000.0f, span, ptFull, laserOff, shutUs, openUs);
  else Serial.printf("calibration : laser offset %+d mm, valve shut %u / open %u us\n", laserOff, shutUs, openUs);
  Serial.printf("flight      : hover %.2f m for %.1f s, max flight %.0f s, mass %.2f kg, thrust scale %.3f (type fly for all settings)\n",
                par[P_HOVER_M], par[P_HOVER_S], par[P_MAX_FLIGHT_S], par[P_MASS], par[P_THRUST_SCALE]);
  Serial.printf("tests       : burn / steps / ramp, then go (bench on, no ground link). Abort above %.0f psi (pmax). Type help\n", pmaxPsi);
  if (PT_FITTED && zero_uA == 4000.0f && span == 1.0f) Serial.println("pressure cal: NOT DONE for this transmitter yet. Vent the line and type zero, then pcal <gauge psi>");
  Serial.println("valve SHUT, state SAFE. Waiting for the ground station...");
}

void loop() {
  uint32_t now = millis();

  // ---- sensors ----
  uint32_t imuEvery = dualBus ? 10 : 20, laserEvery = dualBus ? 10 : 33;
  if (now - tAnalog >= 10) { tAnalog = now; analogTask(); }
  if (imuOk && now - tImu >= imuEvery) { tImu = now; imuRead(); }
  if (laserOk && now - tLaser >= laserEvery) { tLaser = now; laserPoll(now); }
  if (TEMP_FITTED) tempTask(now);
  if (now - tRetry >= 2000) {                     // re-try anything that dropped out
    tRetry = now;
    if (!imuOk)   { restartImuBus(); imuOk = imuInit(); if (imuOk) Serial.println(">>> IMU back"); }
    if (!laserOk) { restartLaserBus(); laserOk = laserInit(); if (laserOk) Serial.printf(">>> LASER back (started %lu times since boot)\n", (unsigned long)st.lzStarts); }
  }
  bool pwr = servo_mV > SERVO_PWR_MIN_MV;
  if (pwr != servoPwr) {
    servoPwr = pwr;
    Serial.printf(">>> servo supply %s (%.2f V)%s\n", pwr ? "ON" : "OFF", servo_mV / 1000.0f,
                  (!pwr && state == ARMED) ? ": the valve can't move until it is back" : "");
  }

  // ---- ground commands ----
  handleRadio(now);

  // ---- USB console ----
  static String line;
  static char lastCh = 0;
  bool lineReady = false;
  while (Serial.available() && !lineReady) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (!(ch == '\n' && lastCh == '\r')) lineReady = true;     // CR+LF counts as one Enter
    } else if (line.length() < 64) line += ch;
    lastCh = ch;
  }
  if (lineReady && testOn) {                                     // Enter during a test = SHUT and stop
    testAbort("stopped from the keyboard");
    line = ""; lineReady = false;
  }
  if (lineReady) {
    if (watchWhat != W_NONE || csvHz) {                           // any Enter stops a live view
      watchWhat = W_NONE; csvHz = 0;
      Serial.println("(stopped)");
    }
    doCommand(line);
    line = "";
  }

  // ---- state machine ----
  bool l = lastCmdMs && now - lastCmdMs < TIMEOUT_MS;
  if (l != linkUp) {
    linkUp = l;
    if (!linkUp) st.linkLoss++;
    Serial.println(linkUp ? ">>> LINK UP" : ">>> LINK LOST");
    if (!linkUp && txPowNow) { setTxPower(0); txPowCmd = 0; Serial.println("radio back to full power"); }
  }
  if (benchMode && (linkUp || state != SAFE)) { benchMode = false; setValve(0); Serial.println(">>> BENCH MODE OFF: ground station connected, valve shut"); }
  if (benchMode && (int32_t)(millis() - benchLastMs) > (int32_t)BENCH_IDLE_MS) { benchMode = false; setValve(0); Serial.println(">>> BENCH MODE OFF (2 min idle), valve shut"); }
  if (!armReq && linkUp) needDisarm = false;
  static uint32_t tCtl = 0;
  if (now - tCtl >= 10) { tCtl = now; flightStep(now); }   // 100 Hz flight loop
  testTask(now);

  if (benchMode)                         rgb(true, false, true);
  else if (isFlying(fstate))             rgb(true, true, true);
  else if (!lastCmdMs)                   rgb(false, false, true);
  else if (state == FAILSAFE || !linkUp) rgb(true, false, false);
  else if (state == ARMED)               rgb(true, true, false);
  else                                   rgb(false, true, false);

  // ---- output ----
  if (watchWhat != W_NONE && now - tWatch >= 100) { tWatch = now; printWatch(); }
  if (csvHz && now - tCsv >= 1000UL / csvHz) { tCsv = now; printCsv(now); }
  if (reportOn && watchWhat == W_NONE && !csvHz && !testOn && now - tReport >= 2000) {
    tReport = now;
    int hm = heightMm();
    Serial.printf("%s%s valve %u%% | cmds %lu/2s, gap %u ms, %d dBm | laser %s | az %+.2f g | temp %s | %s | servo %.2f V | i2c err %u\n",
                  FSTATE_NAME[fstate], benchMode ? " BENCH" : "", valve, (unsigned long)cmdCount, maxGap, rssiNow,
                  !laserOk ? "LOST" : hm < 0 ? "--" : String(hm).c_str(), acc[2] / 1000.0f,
                  tempOk ? String(tempC100 / 100.0f, 1).c_str() : (TEMP_FITTED ? "FAIL" : "--"), supplyText().c_str(), servo_mV / 1000.0f, i2cErr);
    cmdCount = 0; maxGap = 0;
  }
}
