/*
 * Nullvember 2.0 — mBot base framework
 *
 * Hardware: mCore + two motors + ultrasonic sensor + line follower (base kit only)
 * Library:  Makeblock (MeMCore.h)
 *
 * Usage:
 *   1. Pick a test mode with MODE below and upload
 *   2. Press the on-board button to start
 *   3. Press the button again while running = emergency stop (in a scored run, touching
 *      the robot already counts as a reset; this is only a safety net)
 *
 * Choosing the start point in a competition run (MODE_RUN):
 *   1 press = start; 2 presses = checkpoint 1; 3 presses = checkpoint 2 ...
 *   The choice is confirmed 1.5 s after the last press: N beeps, then it starts 1 s later.
 *   This way, after a reset puts the robot back at a checkpoint, the program continues
 *   from the matching step.
 *
 * Maze (measured): right lane 41 cm wide (35 cm at the top); gap from the end of the
 * centre wall to the top wall 24 cm
 */
#include <MeMCore.h>

// ======================================================================
// 1. Test switches
// ======================================================================
#define MODE_RUN       0  // competition run of ROUTE
#define MODE_SENSORS   1  // only print sensor readings over serial (9600); motors off
#define MODE_STRAIGHT  2  // drive straight for TEST_STRAIGHT_MS: drift -> tune TRIM, distance -> CM_PER_SEC
#define MODE_TURN      3  // turn left 4×90°, pause, turn right 4×90° -> tune TURN_90_MS
#define MODE_WALL      4  // ultrasonic facing left: follow the left wall to a cross line; facing front: drive to the front wall
#define MODE_LINE      5  // follow the line, stop at a cross line (or line end) -> tune line parameters
#define MODE_STEPS     6  // run only ROUTE[TEST_FROM] to ROUTE[TEST_TO], to tune one section
#define MODE_SPIN      7  // Challenge 1: place before a cross line -> drive to it -> spin 1080° -> check it ends facing forward
#define MODE_ARC       8  // arc test on open floor: turn left 180° -> tune ARC_180_MS, check the turn radius
#define MODE_UTURN     9  // Challenge 2: place before the right lane's top line -> follow wall to it -> drive on -> U-turn round the wall end

#ifndef MODE
#define MODE          MODE_RUN  // <<< switch mode here
#endif
#define SERIAL_DEBUG  1          // 1 = print debug output over serial
#define MOTORS_ON     1          // 0 = motors off (for testing logic on a desk)

#define TEST_STRAIGHT_MS 3000
#define TEST_FROM 0
#define TEST_TO   3

// Which way the ultrasonic sensor faces
//   1 = facing left (recommended): follow the centre wall on the left, so the robot does not
//       drift and the U-turn radius is controlled
//   0 = facing front: wall-following steps fall back to driving straight, relying on TRIM only
#define US_ON_LEFT 1

// ======================================================================
// 2. Wiring (mBot factory default: ultrasonic on Port 3, line follower on Port 2)
// ======================================================================
MeDCMotor          leftMotor(M1);
MeDCMotor          rightMotor(M2);
MeUltrasonicSensor ultra(PORT_3);
MeLineFollower     lineSensor(PORT_2);
MeRGBLed           led(0, 30);
MeBuzzer           buzzer;

// ======================================================================
// 3. Dimensions (cm, measured with a ruler)
// ======================================================================
// Robot: axle to front 13, width 13 (outside of the wheels); ultrasonic faces left, its front about 3 from the centreline
constexpr float SENSOR_TO_AXLE_CM  = 9.5;   // line probes to the axle (line through both drive wheel centres), front-to-back (measured)
constexpr float LINE_TO_WALLEND_CM = 17.5;  // right lane's top line to the end of the centre wall (measured 17-18)
constexpr float UTURN_EARLY_CM     = 5.0;   // how far before the wall end the axle starts the U-turn (larger = further from the top wall, but the inside is more likely to clip the wall end)

// ======================================================================
// 4. Calibration (always measure on the competition floor)
// ======================================================================
const int   SPEED_FWD    = 200;   // straight speed (0-255)
const float CM_PER_SEC   = 29.0;  // cm per second at SPEED_FWD: run MODE_STRAIGHT for 3 s, distance ÷ 3 (measured 87 cm)
const int   SPEED_TURN   = 160;   // in-place turn speed
const float LEFT_TRIM    = 1.00;  // robot drifts right -> lower LEFT_TRIM
const float RIGHT_TRIM   = 0.82;  // robot drifts left -> lower RIGHT_TRIM
const int   TURN_90_MS   = 550;   // ms for a 90° in-place turn at SPEED_TURN (measure with MODE_TURN)
const int   SETTLE_MS    = 150;   // pause after each step to reduce momentum

// Left wall following (US_ON_LEFT = 1)
// Centreline-to-wall distance = ultrasonic reading + 3 cm (sensor to centreline); before the U-turn this must equal the U-turn radius
const int   SPEED_WALL     = 180;
const int   WALL_DIST_CM   = 13;    // default target reading: centreline 16 cm from the wall, left side of the body about 9.5 cm (10 was too close)
const int   LANE1_WALL_CM  = 17;    // target reading in the first straight: centreline 20 cm from the wall, the middle of the 41 cm lane, so the 1080° spin does not hit a wall
const int   WALL_LOST_CM   = 30;    // reading above this = no wall beside us, drive straight
const float WALL_SLEW_CM   = 0.6;   // max change per reading in cm (filters jumps from the cardboard wall feet and panel joints)
const float WALL_KP        = 8.0;   // wheel speed difference per 1 cm of error
const float WALL_KD        = 30.0;  // damps side-to-side swing (raise if it oscillates, lower if it reacts too slowly)
const int   WALL_MAX_STEER = 70;
const unsigned long WALL_TIMEOUT_MS = 15000;

// Ultrasonic facing front (US_ON_LEFT = 0)
const int   WALL_STOP_CM = 8;     // default distance at which FWD_WALL stops
const int   GUARD_CM     = 4;     // force a stop if anything is closer than this while driving or line following (collision guard)
const int   US_MAX_CM    = 150;   // ultrasonic max range (smaller = faster readings)

// Line following
const bool  LINE_IS_THIN = false; // the tape is wider than the gap between the two probes (thin-line mode mistook the whole line for the T and stopped early). With the robot square and centred on the line: both probes white = true, both black = false
const bool  LINE_SWAP    = false; // set to true if line corrections steer the wrong way
const int   LINE_FAST    = 140;   // outer wheel speed while line following (slower helps on sharp turns)
const int   LINE_SLOW    = -40;   // inner wheel speed: negative = inner wheel reverses for a sharper turn (if it still cannot make the turn, go lower, e.g. -70)
const int   LINE_MIN_MS  = 300;   // ignore cross lines for this many ms after the step starts (in case it starts on a line)
const int   LINE_END_MS  = 400;   // thick-line mode: both probes on the line, then both off for longer than this = reached the T
const int   LINE_SEARCH_SPEED = 120;   // in-place turn speed when searching for a lost line
const int   LINE_SEARCH_MS    = 1000;  // how long to search towards the side the line was last seen (about 100°) before giving up on line following
const unsigned long LINE_ACQUIRE_MS = 3000;  // give up on line following if the line has not been reached this long after starting
const unsigned long LINE_TIMEOUT_MS = 20000;

// Arc turn (Challenge 2 U-turn)
// Turn radius (at the axle centre) ≈ half track × (outer + inner) ÷ (outer − inner).
// Half track estimated as (13 − tyre width 2) ÷ 2 = 5.5 cm; with outer 200, inner 80 the radius is about 12.8 cm.
// Motors are not very linear at low speed, so measure with MODE_ARC on open floor: after 180° the centreline should shift sideways by about 2 × radius (target about 25.6 cm).
const int   ARC_OUTER    = 200;
const int   ARC_INNER    = 70;
const int   ARC_180_MS   = 1500;  // time for a 180° arc (measure with MODE_ARC)

// Challenge 1 (spin in place on the line)
const int   SPIN_FINAL_MS = 580;  // after counting the line crossings, how long to keep turning to face forward again (measured)

const unsigned long STEP_TIMEOUT_MS = 8000;  // default timeout for "until ..." steps

// ======================================================================
// 5. Challenge switches: set before each run to match what was declared to the scorers
// ======================================================================
bool CH[4] = { true, true, true, false };  // CH[1]..CH[3] are used; CH[0] is unused

// ======================================================================
// 6. Route (sequence of steps)
// ======================================================================
enum StepType : uint8_t {
  CP,          // checkpoint marker, arg = checkpoint number (0 = start)
  FWD_MS,      // drive straight for arg ms
  FWD_CM,      // drive straight arg cm (converted to time with CM_PER_SEC)
  BACK_MS,     // reverse for arg ms
  FWD_WALL,    // drive straight until the front distance < arg cm (only with a front-facing ultrasonic)
  FWD_CROSS,   // drive straight until both probes are on black tape (a cross line or marker)
  WALL_CROSS,  // follow the left wall until both probes are on a cross line; arg = target reading in cm (0 = WALL_DIST_CM)
  WALL_MS,     // follow the left wall for arg ms
  WALL_CM,     // follow the left wall for arg cm (at SPEED_FWD, converted with CM_PER_SEC; keeps the previous wall target)
  TURN_L,      // turn left in place arg degrees
  TURN_R,      // turn right in place arg degrees
  ARC_L,       // arc left arg degrees
  ARC_R,       // arc right arg degrees
  LINE_CROSS,  // follow the line to a cross line (or the line end); arg = ms after start during which cross lines are ignored (0 = LINE_MIN_MS)
  LINE_MS,     // follow the line for arg ms
  SPIN_LINE,   // stop on a cross line and spin left in place arg degrees (a multiple of 180), counting turns by the probes sweeping the line
  WAIT,        // wait in place for arg ms
  BEEP,        // beep arg times
  END
};

// cond: when this step runs
#define ALWAYS  0
#define IF_C1   1    // only when attempting Challenge 1
#define IF_C2   2
#define IF_C3   3
#define NO_C1  -1    // only when NOT attempting Challenge 1 (bypass route)
#define NO_C2  -2
#define NO_C3  -3

struct Step { StepType type; int16_t arg; int8_t cond; };

// ---- Challenge 2 U-turn method ----
// 0 = three steps (recommended): follow the wall until the axle is 16 cm from the top wall -> turn left 90° in place
//     -> cross the gap -> turn left 90° in place
//     Uses only the calibrated in-place turn (TURN_90_MS) and straight drive (CM_PER_SEC), not the uncalibrated arc
//     Geometry: gap 24 cm; the front sweeps a radius of about 14 cm while turning (< 16, clears the top wall);
//               while crossing, the lower edge of the body clears the wall end by about 1.5 cm and the upper edge clears the top wall by about 9.5 cm
// 1 = arc (ARC_L 180)
#define UTURN_ARC 0
constexpr float GAP_CM               = 24.0;  // end of the centre wall to the top wall (measured)
constexpr float UTURN_AXLE_TO_CAP_CM = 16.0;  // axle distance from the top wall at the first in-place turn: increase if it hits the top wall, decrease if it clips the wall end while crossing
#if UTURN_ARC
constexpr int16_t UTURN_FWD_CM  = (int16_t)(LINE_TO_WALLEND_CM + SENSOR_TO_AXLE_CM - UTURN_EARLY_CM);
#else
constexpr int16_t UTURN_FWD_CM  = (int16_t)(LINE_TO_WALLEND_CM + SENSOR_TO_AXLE_CM + GAP_CM - UTURN_AXLE_TO_CAP_CM);  // about 35
#endif
constexpr int16_t UTURN_SIDE_CM = 2 * (WALL_DIST_CM + 3);  // gap-crossing distance = 2 × centreline-to-wall (currently 32): increase if it ends too close to the wall, decrease if too far
constexpr int16_t FINISH_CM     = 30;  // after reaching the T at the end of the middle line, how much further to drive to the finish  <<< adjust for the maze

// Route (right lane -> U-turn round the end of the centre wall -> down the middle corridor)
const Step ROUTE[] = {
  { CP,            0,            ALWAYS },  // start arrow, facing forward
  // ---- Right lane: centre wall on the robot's left ----
  { WALL_CROSS, LANE1_WALL_CM,   ALWAYS },  // follow the centre wall in the middle of the lane to the first cross line
  { SPIN_LINE,  1080,            IF_C1  },  // Challenge 1: spin 1080° in place on the line
  { WALL_CROSS,    0,            ALWAYS },  // move in to WALL_DIST_CM and follow the centre wall to the top line (about 17.5 cm before the wall end)
  // ---- Challenge 2: U-turn ----
  { WALL_CM, UTURN_FWD_CM,       ALWAYS },  // keep following the wall (ultrasonic holds the distance) to the turning point
#if UTURN_ARC
  { ARC_L,       180,            ALWAYS },  // arc left 180° round the wall end; afterwards the centre wall is still on the left
#else
  { TURN_L,       90,            ALWAYS },  // turn left in place, now facing left
  { FWD_CM, UTURN_SIDE_CM,       ALWAYS },  // cross the gap (no wall beside it, so no wall following)
  { TURN_L,      110,            ALWAYS },  // turn left in place, now facing down with the centre wall on the left (the video showed about 20° under-turn, so 110)
#endif
  // ---- Down the middle corridor ----
  { CP,            1,            ALWAYS },  // checkpoint 1: 2 presses start here (skips Challenges 1 and 2 when testing)
  { LINE_CROSS, 1500,            IF_C3  },  // Challenge 3: follow the black line to the T at its end (ignore cross lines for the first 1.5 s to skip the top bar)
  { WALL_MS,    6000,            NO_C3  },  // no Challenge 3: follow the centre wall down (TODO: time and end condition)
  // ---- Finish ----
  { WALL_CM,   FINISH_CM,        ALWAYS },  // after the T, keep going to the finish (follow the wall if there is one, otherwise straight)
  { END,           0,            ALWAYS },
};
const int ROUTE_LEN = sizeof(ROUTE) / sizeof(ROUTE[0]);

// ======================================================================
// Usually no need to change anything below
// ======================================================================
#if SERIAL_DEBUG
  #define DBG(x)   Serial.print(x)
  #define DBGLN(x) Serial.println(x)
#else
  #define DBG(x)
  #define DBGLN(x)
#endif

bool aborted = false;

// ---------- LED, buzzer, button ----------
void setLed(uint8_t r, uint8_t g, uint8_t b) { led.setColor(r, g, b); led.show(); }

void beep(int n, int freq = 1500) {
  for (int i = 0; i < n; i++) { buzzer.tone(freq, 80); delay(80); }
}

bool buttonDown() { return analogRead(A7) < 100; }

// One press = pressed and released (debounced)
bool pollPress() {
  if (!buttonDown()) return false;
  delay(30);
  if (!buttonDown()) return false;
  while (buttonDown()) {}
  delay(30);
  return true;
}

void waitPress() { while (!pollPress()) {} }

// ---------- Motors ----------
void drive(int l, int r) {
#if !MOTORS_ON
  l = r = 0;
#endif
  leftMotor.run(-constrain((int)(l * LEFT_TRIM), -255, 255));  // the mBot left motor is mounted reversed
  rightMotor.run(constrain((int)(r * RIGHT_TRIM), -255, 255));
}

void stopMotors() { leftMotor.run(0); rightMotor.run(0); }

// Button pressed while running = emergency stop
bool checkAbort() {
  if (!aborted && buttonDown()) {
    aborted = true;
    stopMotors();
    setLed(255, 0, 0);
    DBGLN(F("!! ABORT"));
    while (buttonDown()) {}
  }
  return aborted;
}

bool waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) if (checkAbort()) return false;
  return true;
}

unsigned long cmToMs(float cm) { return (unsigned long)(cm / CM_PER_SEC * 1000.0); }

// ---------- Sensors ----------
float usCm() {
  float d = ultra.distanceCm(US_MAX_CM);
  return (d <= 0) ? US_MAX_CM : d;
}

// Collision guard only when the ultrasonic faces front
bool frontBlocked() {
#if US_ON_LEFT
  return false;
#else
  if (usCm() < GUARD_CM) { DBGLN(F("  guard stop")); return true; }
  return false;
#endif
}

// L / R = whether the left / right probe is on the black line
void readLine(bool &L, bool &R) {
  uint8_t s = lineSensor.readSensors();
  bool s1 = (s == S1_IN_S2_IN || s == S1_IN_S2_OUT);
  bool s2 = (s == S1_IN_S2_IN || s == S1_OUT_S2_IN);
  L = LINE_SWAP ? s2 : s1;
  R = LINE_SWAP ? s1 : s2;
}

// ---------- Basic actions; return false if emergency-stopped ----------
bool actFwdMs(unsigned long ms, int dir) {
  drive(dir * SPEED_FWD, dir * SPEED_FWD);
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (checkAbort()) return false;
    if (dir > 0 && frontBlocked()) break;
  }
  return true;
}

bool actFwdWall(int cm) {
#if US_ON_LEFT
  DBGLN(F("  FWD_WALL needs front ultrasonic, skipped"));
  return true;
#else
  if (cm <= 0) cm = WALL_STOP_CM;
  drive(SPEED_FWD, SPEED_FWD);
  unsigned long t0 = millis();
  int hits = 0;
  while (true) {
    if (checkAbort()) return false;
    if (millis() - t0 > STEP_TIMEOUT_MS) { DBGLN(F("  TIMEOUT")); break; }
    hits = (usCm() < cm) ? hits + 1 : 0;   // stop only after 2 consecutive readings below the threshold, to filter noise
    if (hits >= 2) break;
  }
  return true;
#endif
}

bool actFwdCross() {
  drive(SPEED_FWD, SPEED_FWD);
  unsigned long t0 = millis();
  while (true) {
    if (checkAbort()) return false;
    unsigned long el = millis() - t0;
    if (el > STEP_TIMEOUT_MS) { DBGLN(F("  TIMEOUT")); break; }
    if (frontBlocked()) break;
    bool L, R; readLine(L, R);
    if (el > LINE_MIN_MS && L && R) break;
  }
  return true;
}

// Follow the left wall (PD control). target = target reading in cm (0 = keep the previous one), speed = base speed.
// Falls back to driving straight when the ultrasonic faces front.
int curWallTarget = WALL_DIST_CM;

bool actWall(unsigned long maxMs, bool untilCross, int target, int speed) {
#if !US_ON_LEFT
  return untilCross ? actFwdCross() : actFwdMs(maxMs, 1);
#else
  if (maxMs == 0) maxMs = WALL_TIMEOUT_MS;
  if (target > 0) curWallTarget = target;
  target = curWallTarget;
  unsigned long t0 = millis(), lastUs = 0;
  float prevErr = 0, filt = 0;
  bool havePrev = false;
  int steer = 0;
  while (true) {
    if (checkAbort()) return false;
    unsigned long el = millis() - t0;
    if (el >= maxMs) { if (untilCross) DBGLN(F("  TIMEOUT")); break; }
    if (untilCross) {
      bool L, R; readLine(L, R);
      if (el > LINE_MIN_MS && L && R) break;
    }
    // The ultrasonic library returns the cached value if read again within 23 ms, so update the control every 30 ms
    if (millis() - lastUs >= 30) {
      lastUs = millis();
      float d = usCm();
      if (d < WALL_LOST_CM) {
        // Limit the change per reading: the robot moves sideways slowly, so a sudden jump of a few cm is almost always a wall foot or joint
        filt = havePrev ? filt + constrain(d - filt, -WALL_SLEW_CM, WALL_SLEW_CM) : d;
        float err = filt - target;                 // > 0: too far from the wall, steer left
        float de = havePrev ? err - prevErr : 0;
        prevErr = err;
        havePrev = true;
        steer = constrain((int)(WALL_KP * err + WALL_KD * de), -WALL_MAX_STEER, WALL_MAX_STEER);
      } else {
        havePrev = false;                          // no wall beside us: drive straight
        steer = 0;
      }
    }
    drive(speed - steer, speed + steer);
  }
  return true;
#endif
}

bool actTurn(int deg, int dir) {          // dir: +1 left, -1 right
  drive(-dir * SPEED_TURN, dir * SPEED_TURN);
  return waitMs((unsigned long)TURN_90_MS * deg / 90);
}

bool actArc(int deg, int dir) {           // dir: +1 left, -1 right
  if (dir > 0) drive(ARC_INNER, ARC_OUTER);
  else         drive(ARC_OUTER, ARC_INNER);
  return waitMs((unsigned long)ARC_180_MS * deg / 180);
}

// Challenge 1: drive forward until the axle is on the cross line, then spin left in place.
// The probes are ahead of the axle, so they trace a circle while spinning and sweep the line once every 180°
// (roughly when the robot faces left or right).
// Turning deg degrees = count deg/180 line crossings (at that point the robot is 90° short of the target),
// then turn a further 90° by time.
// Each crossing re-references the angle, so the error does not build up the way twelve timed 90° turns would.
bool actSpinOnLine(int deg) {
  if (!actFwdMs(cmToMs(SENSOR_TO_AXLE_CM), 1)) return false;
  stopMotors();
  if (!waitMs(SETTLE_MS)) return false;

  int need = deg / 180;
  unsigned long maxMs = (unsigned long)TURN_90_MS * deg / 90 * 3 / 2;  // safety timeout: 1.5 × the theoretical time
  drive(-SPEED_TURN, SPEED_TURN);
  unsigned long t0 = millis(), lastHit = t0;
  int hits = 0;
  bool wasBlack = true;   // assume we start on the line: a crossing counts only after seeing white and then black
  while (hits < need) {
    if (checkAbort()) return false;
    if (millis() - t0 > maxMs) { DBGLN(F("  SPIN TIMEOUT")); stopMotors(); return true; }
    bool L, R; readLine(L, R);
    bool black = L || R;
    // Crossings must be at least 90° apart in time (45° for the first) so one line is not counted twice
    unsigned long minGap = (hits == 0) ? TURN_90_MS / 2 : TURN_90_MS;
    if (black && !wasBlack && millis() - lastHit > minGap) {
      hits++;
      lastHit = millis();
      DBG(F("  line hit ")); DBGLN(hits);
      if (hits % 2) setLed(0, 150, 0); else setLed(150, 0, 150);  // LED toggles green / purple on each crossing
    }
    wasBlack = black;
  }
  return waitMs(SPIN_FINAL_MS);
}

// untilCross = true: stop at a cross line (thin-line mode) or at the end of the line (thick-line mode)
bool actLine(unsigned long maxMs, bool untilCross, unsigned long ignoreMs) {
  if (maxMs == 0) maxMs = LINE_TIMEOUT_MS;
  if (ignoreMs == 0) ignoreMs = LINE_MIN_MS;
  unsigned long t0 = millis(), lostSince = 0;
  int8_t last = 0;
  int crossHits = 0;
  bool tracking = false, wasBoth = false, endCand = false, lineLost = false;
  while (true) {
    if (checkAbort()) return false;
    unsigned long el = millis() - t0;
    if (el >= maxMs) { if (untilCross) DBGLN(F("  TIMEOUT")); break; }
    if (frontBlocked()) break;

    bool L, R; readLine(L, R);
    if (LINE_IS_THIN) {
      // Thin line: normally the line is between the two probes and both read white
      if (L && R) {
        if (untilCross && el > ignoreMs && ++crossHits >= 2) break;
        drive(LINE_FAST, LINE_FAST);
      } else {
        crossHits = 0;
        if (L)      drive(LINE_SLOW, LINE_FAST);   // line has moved to the left -> steer left
        else if (R) drive(LINE_FAST, LINE_SLOW);
        else        drive(LINE_FAST, LINE_FAST);
      }
    } else {
      // Thick line: normally both probes are on the line.
      //   - One side leaves first (a turn): spin towards that side to search; if not found, give up on
      //     line following and finish by wall following
      //   - Both on the line, then both leave together (the T-bar / end of the line): drive straight a
      //     little to confirm; if confirmed, that is the T
      if (L || R) {
        if (el > ignoreMs) tracking = true;
        lostSince = 0;
        if (L && R)  { drive(LINE_FAST, LINE_FAST); wasBoth = true; }
        else if (L)  { drive(LINE_SLOW, LINE_FAST); last = -1; wasBoth = false; }
        else         { drive(LINE_FAST, LINE_SLOW); last = 1;  wasBoth = false; }
      } else {
        if (!tracking) {                               // not on the line yet: drive straight to find it
          drive(LINE_FAST, LINE_FAST);
          if (el > ignoreMs + LINE_ACQUIRE_MS) { lineLost = true; break; }
          continue;
        }
        if (lostSince == 0) { lostSince = millis(); endCand = wasBoth; }
        unsigned long lost = millis() - lostSince;
        if (endCand) {                                 // maybe the T: drive straight to confirm
          drive(LINE_FAST, LINE_FAST);
          if (untilCross && lost > LINE_END_MS) break;
        } else {                                       // lost at a turn: spin towards the side the line was last seen
          if (last < 0) drive(-LINE_SEARCH_SPEED, LINE_SEARCH_SPEED);
          else          drive(LINE_SEARCH_SPEED, -LINE_SEARCH_SPEED);
          if (lost > LINE_SEARCH_MS) { lineLost = true; break; }
        }
      }
    }
  }
  if (lineLost) {
    // Line following failed: do not stop; follow the left wall instead and stop on the T-bar, so the course is still completed
    DBGLN(F("  LINE LOST -> wall follow to T"));
    stopMotors();
    setLed(150, 80, 0);
    return actWall(0, true, 0, SPEED_WALL);
  }
  return true;
}

// ---------- Route execution ----------
bool condOk(int8_t c) {
  if (c == 0) return true;
  return (c > 0) ? CH[c] : !CH[-c];
}

const char* stepName(StepType t) {
  switch (t) {
    case CP: return "CP";                 case FWD_MS: return "FWD_MS";
    case FWD_CM: return "FWD_CM";         case BACK_MS: return "BACK_MS";
    case FWD_WALL: return "FWD_WALL";     case FWD_CROSS: return "FWD_CROSS";
    case WALL_CROSS: return "WALL_CROSS"; case WALL_MS: return "WALL_MS";
    case WALL_CM: return "WALL_CM";
    case TURN_L: return "TURN_L";         case TURN_R: return "TURN_R";
    case ARC_L: return "ARC_L";           case ARC_R: return "ARC_R";
    case LINE_CROSS: return "LINE_CROSS"; case LINE_MS: return "LINE_MS";
    case SPIN_LINE: return "SPIN_LINE";   case WAIT: return "WAIT";
    case BEEP: return "BEEP";             default: return "END";
  }
}

bool runStep(const Step &s) {
  bool ok = true;
  switch (s.type) {
    case CP:         setLed(255, 255, 255); break;
    case FWD_MS:     setLed(0, 0, 150);   ok = actFwdMs(s.arg, 1);           break;
    case FWD_CM:     setLed(0, 0, 150);   ok = actFwdMs(cmToMs(s.arg), 1);   break;
    case BACK_MS:    setLed(150, 0, 150); ok = actFwdMs(s.arg, -1);          break;
    case FWD_WALL:   setLed(0, 0, 150);   ok = actFwdWall(s.arg);            break;
    case FWD_CROSS:  setLed(0, 150, 150); ok = actFwdCross();                break;
    case WALL_CROSS: setLed(0, 80, 150);  ok = actWall(0, true, s.arg > 0 ? s.arg : WALL_DIST_CM, SPEED_WALL); break;
    case WALL_MS:    setLed(0, 80, 150);  ok = actWall(s.arg, false, 0, SPEED_WALL);           break;
    case WALL_CM:    setLed(0, 80, 150);  ok = actWall(cmToMs(s.arg), false, 0, SPEED_FWD);   break;
    case TURN_L:     setLed(150, 120, 0); ok = actTurn(s.arg, 1);            break;
    case TURN_R:     setLed(150, 120, 0); ok = actTurn(s.arg, -1);           break;
    case ARC_L:      setLed(150, 60, 0);  ok = actArc(s.arg, 1);             break;
    case ARC_R:      setLed(150, 60, 0);  ok = actArc(s.arg, -1);            break;
    case LINE_CROSS: setLed(0, 150, 0);   ok = actLine(0, true, s.arg);      break;
    case LINE_MS:    setLed(0, 150, 0);   ok = actLine(s.arg, false, 0);     break;
    case SPIN_LINE:  setLed(150, 0, 150); ok = actSpinOnLine(s.arg);         break;
    case WAIT:       stopMotors(); ok = waitMs(s.arg); break;
    case BEEP:       stopMotors(); beep(s.arg); break;
    default: break;
  }
  stopMotors();
  return ok && waitMs(SETTLE_MS);
}

void runRoute(int from, int to) {
  for (int i = from; i <= to && i < ROUTE_LEN && ROUTE[i].type != END; i++) {
    const Step &s = ROUTE[i];
    DBG(F("[")); DBG(i); DBG(F("] ")); DBG(stepName(s.type)); DBG(F(" ")); DBG(s.arg);
    if (!condOk(s.cond)) { DBGLN(F("  (skip)")); continue; }
    DBGLN("");
    if (!runStep(s)) return;
  }
  stopMotors();
  setLed(0, 255, 0);
  beep(3, 2000);
  DBGLN(F("== DONE"));
}

int findCP(int n) {
  for (int i = 0; i < ROUTE_LEN; i++)
    if (ROUTE[i].type == CP && ROUTE[i].arg == n) return i;
  return -1;
}

// N presses = start from checkpoint N-1
int selectStart() {
  setLed(0, 0, 80);
  waitPress();
  int n = 1;
  beep(1, 1000);
  unsigned long last = millis();
  while (millis() - last < 1500) {
    if (pollPress()) { n++; beep(1, 1000); last = millis(); }
  }
  return n - 1;
}

// Test modes: press the button once, wait 0.8 s (to get your hand away), then start
void armTest() {
  setLed(0, 0, 80);
  waitPress();
  aborted = false;
  setLed(0, 0, 0);
  delay(800);
}

// ======================================================================
void setup() {
#if SERIAL_DEBUG
  Serial.begin(9600);
#endif
  led.setpin(13);
  buzzer.setpin(8);
  stopMotors();
  beep(1);
  DBG(F("Nullvember mBot, MODE = ")); DBGLN(MODE);
}

void loop() {
#if MODE == MODE_RUN
  int cp = selectStart();
  int idx = findCP(cp);
  if (idx < 0) { DBG(F("no CP ")); DBGLN(cp); beep(1, 300); return; }
  DBG(F("== START from CP ")); DBGLN(cp);
  beep(cp + 1, 2000);
  setLed(0, 0, 0);
  aborted = false;
  delay(1000);
  runRoute(idx, ROUTE_LEN - 1);

#elif MODE == MODE_SENSORS
  bool L, R; readLine(L, R);
  float d = usCm();
  DBG(US_ON_LEFT ? F("side=") : F("front=")); DBG(d); DBG(F("cm  L=")); DBG(L); DBG(F(" R=")); DBG(R);
  DBG(F("  btn=")); DBGLN(buttonDown());
  setLed(L ? 150 : 0, d < WALL_DIST_CM ? 150 : 0, R ? 150 : 0);  // left probe = red, wall close = green, right probe = blue
  delay(200);

#elif MODE == MODE_STRAIGHT
  armTest();
  actFwdMs(TEST_STRAIGHT_MS, 1);
  stopMotors();
  DBGLN(F("measure distance (cm) / 3 = CM_PER_SEC"));

#elif MODE == MODE_TURN
  armTest();
  for (int i = 0; i < 4 && !aborted; i++) runStep({ TURN_L, 90, ALWAYS });
  if (!aborted) waitMs(1000);
  for (int i = 0; i < 4 && !aborted; i++) runStep({ TURN_R, 90, ALWAYS });
  stopMotors();

#elif MODE == MODE_WALL
  armTest();
  #if US_ON_LEFT
    runStep({ WALL_CROSS, 0, ALWAYS });
  #else
    runStep({ FWD_WALL, 0, ALWAYS });
  #endif

#elif MODE == MODE_LINE
  armTest();
  runStep({ LINE_CROSS, 0, ALWAYS });

#elif MODE == MODE_STEPS
  armTest();
  runRoute(TEST_FROM, TEST_TO);

#elif MODE == MODE_SPIN
  armTest();
  if (runStep({ FWD_CROSS, 0, ALWAYS })) runStep({ SPIN_LINE, 1080, ALWAYS });

#elif MODE == MODE_ARC
  armTest();
  runStep({ ARC_L, 180, ALWAYS });

#elif MODE == MODE_UTURN
  armTest();
  if (runStep({ WALL_CROSS, 0, ALWAYS }) && runStep({ WALL_CM, UTURN_FWD_CM, ALWAYS })) {
  #if UTURN_ARC
    runStep({ ARC_L, 180, ALWAYS });
  #else
    if (runStep({ TURN_L, 90, ALWAYS }) && runStep({ FWD_CM, UTURN_SIDE_CM, ALWAYS }))
      runStep({ TURN_L, 110, ALWAYS });
  #endif
  }
#endif
}
