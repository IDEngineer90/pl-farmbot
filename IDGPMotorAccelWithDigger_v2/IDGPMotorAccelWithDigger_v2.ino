// VERSION 2.0 - adds a JSON command protocol ALONGSIDE the original
// single-letter protocol (F/B/L/R/S/U/D/X/1/2/3/I), which keeps working
// completely unchanged - see processLine(). This lets PL3.7.py migrate to
// the new client at its own pace instead of a flag-day cutover, mirroring
// how the AR4 v8.1 Teensy firmware kept a legacy fallback (ARrobot.py's
// command_raw()) instead of dropping the old protocol outright.
//
// New capabilities the old protocol never had:
//   - get_status: this board never sent anything back over Serial except
//     the 'I' identify reply - there was no telemetry at all before this.
//   - a single "stop" that halts BOTH the wheels and the third motor in
//     one call (the old protocol only had separate 'S'/'X').
//   - set_precision: PL3.7.py's UI has sent 'P' for this since early
//     versions ("Arduino must implement toggle" - see its own comment),
//     but handleCommand()'s switch never had a case for it, so every
//     press has been a silent no-op until now. Implemented here as a
//     wheel-speed scale-down (PRECISION_SPEED_FRACTION below) - that's a
//     reasonable default for "precision driving", not a rediscovered
//     spec, since none existed; tune it if a different feel is wanted.
//
// Requires: Arduino library "ArduinoJson" (already a dependency of this
// project's AR4 Mega/Nano sketches, so nothing new to the toolchain).

#include <AccelStepper.h>
#include <ctype.h>
#include <ArduinoJson.h>

// =====================================================
// PIN CONFIGURATION
// =====================================================

// Left wheel motor
#define STEP_A 11
#define DIR_A   4
#define EN_A    2

// Right wheel motor
#define STEP_B 12
#define DIR_B   5
#define EN_B    6

// Third independent motor
#define STEP_C 9
#define DIR_C  8
#define EN_C   7

// =====================================================
// ENABLE POLARITY
// =====================================================

// Wheel drivers: LOW = enabled
#define WHEEL_ENABLE_LEVEL  LOW
#define WHEEL_DISABLE_LEVEL HIGH

// Third driver: HIGH = enabled
#define THIRD_ENABLE_LEVEL  HIGH
#define THIRD_DISABLE_LEVEL LOW

// =====================================================
// MOTOR CONFIGURATION
// =====================================================

#define FULL_STEPS    200
#define MICROSTEPS    16
#define STEPS_PER_REV (FULL_STEPS * MICROSTEPS)

// =====================================================
// WHEEL MOTOR SETTINGS
// =====================================================

#define WHEEL_MAX_SPEED_STEPS_S 3000.0
#define WHEEL_ACCEL_STEPS_S2     800.0

// How much "Precision" mode scales wheel max speed. Not a rediscovered
// firmware constant - this command never existed before v2.0. Tune to taste.
#define PRECISION_SPEED_FRACTION 0.3f

// =====================================================
// THIRD MOTOR SETTINGS
// =====================================================

#define THIRD_SPEED_SLOW    500.0
#define THIRD_SPEED_MEDIUM 1500.0
#define THIRD_SPEED_FAST   3500.0

#define THIRD_ACCEL_STEPS_S2 800.0

// Large target used for continuous movement
#define CONTINUOUS_DISTANCE 1000000L
#define TARGET_REFRESH_ZONE   10000L

// =====================================================
// ACCELSTEPPER OBJECTS
// =====================================================

AccelStepper motorA(
  AccelStepper::DRIVER,
  STEP_A,
  DIR_A
);

AccelStepper motorB(
  AccelStepper::DRIVER,
  STEP_B,
  DIR_B
);

AccelStepper motorC(
  AccelStepper::DRIVER,
  STEP_C,
  DIR_C
);

// =====================================================
// WHEEL MOTOR STATE
// =====================================================

bool wheelsRunning = false;

int8_t directionA = 0;
int8_t directionB = 0;

bool precisionMode = false;
// Finite forward motion has a separate lease; general H heartbeats cannot renew it.
bool metricActive = false;
long metricId = 0;
uint8_t metricResult = 0; // 0 idle, 1 running, 2 completed, 3 canceled/expired
unsigned long metricStart = 0, metricLease = 0;
long metricA0 = 0, metricB0 = 0;

// =====================================================
// THIRD MOTOR STATE
// =====================================================

bool thirdMotorRunning = false;

int8_t directionC = 0;

float thirdMotorSpeed = THIRD_SPEED_SLOW;

// =====================================================
// ENABLE CONTROL
// =====================================================

void enableWheelMotors()
{
  digitalWrite(EN_A, WHEEL_ENABLE_LEVEL);
  digitalWrite(EN_B, WHEEL_ENABLE_LEVEL);
}

void disableWheelMotors()
{
  digitalWrite(EN_A, WHEEL_DISABLE_LEVEL);
  digitalWrite(EN_B, WHEEL_DISABLE_LEVEL);
}

void enableThirdMotor()
{
  digitalWrite(EN_C, THIRD_ENABLE_LEVEL);
}

void disableThirdMotor()
{
  digitalWrite(EN_C, THIRD_DISABLE_LEVEL);
}

// =====================================================
// CONTINUOUS TARGET FUNCTION
// =====================================================

void setContinuousTarget(
  AccelStepper &motor,
  int8_t direction
)
{
  if (direction > 0) {
    motor.moveTo(
      motor.currentPosition() +
      CONTINUOUS_DISTANCE
    );
  }
  else if (direction < 0) {
    motor.moveTo(
      motor.currentPosition() -
      CONTINUOUS_DISTANCE
    );
  }
}

// =====================================================
// WHEEL MOTOR FUNCTIONS
// =====================================================

float currentWheelMaxSpeed()
{
  return precisionMode
    ? (WHEEL_MAX_SPEED_STEPS_S * PRECISION_SPEED_FRACTION)
    : WHEEL_MAX_SPEED_STEPS_S;
}

void stopWheelMotors()
{
  if (metricActive) { metricActive = false; metricResult = 3; }
  wheelsRunning = false;

  // Cancel current targets and reset speed.
  motorA.setCurrentPosition(
    motorA.currentPosition()
  );

  motorB.setCurrentPosition(
    motorB.currentPosition()
  );

  directionA = 0;
  directionB = 0;

  digitalWrite(STEP_A, LOW);
  digitalWrite(STEP_B, LOW);

  disableWheelMotors();
}

void startWheelMotors(
  int8_t newDirectionA,
  int8_t newDirectionB
)
{
  if (metricActive) return;
  // If direction changes, cancel old targets first.
  if (
    wheelsRunning &&
    (
      newDirectionA != directionA ||
      newDirectionB != directionB
    )
  ) {
    motorA.setCurrentPosition(
      motorA.currentPosition()
    );

    motorB.setCurrentPosition(
      motorB.currentPosition()
    );

    digitalWrite(STEP_A, LOW);
    digitalWrite(STEP_B, LOW);
  }

  directionA = newDirectionA;
  directionB = newDirectionB;

  enableWheelMotors();

  motorA.setMaxSpeed(
    currentWheelMaxSpeed()
  );

  motorB.setMaxSpeed(
    currentWheelMaxSpeed()
  );

  motorA.setAcceleration(
    WHEEL_ACCEL_STEPS_S2
  );

  motorB.setAcceleration(
    WHEEL_ACCEL_STEPS_S2
  );

  setContinuousTarget(
    motorA,
    directionA
  );

  setContinuousTarget(
    motorB,
    directionB
  );

  wheelsRunning = true;
}

void refreshWheelTargets()
{
  if (metricActive) return;
  if (!wheelsRunning) {
    return;
  }

  if (
    directionA != 0 &&
    labs(motorA.distanceToGo()) <
    TARGET_REFRESH_ZONE
  ) {
    setContinuousTarget(
      motorA,
      directionA
    );
  }

  if (
    directionB != 0 &&
    labs(motorB.distanceToGo()) <
    TARGET_REFRESH_ZONE
  ) {
    setContinuousTarget(
      motorB,
      directionB
    );
  }
}

// =====================================================
// THIRD MOTOR FUNCTIONS
// Written the same way as the wheel motors
// =====================================================

void stopThirdMotor()
{
  thirdMotorRunning = false;

  // Cancel current target and reset speed.
  motorC.setCurrentPosition(
    motorC.currentPosition()
  );

  directionC = 0;

  digitalWrite(STEP_C, LOW);

  disableThirdMotor();
}

void startThirdMotor(
  int8_t newDirectionC
)
{
  // If direction changes, cancel old target first.
  if (
    thirdMotorRunning &&
    newDirectionC != directionC
  ) {
    motorC.setCurrentPosition(
      motorC.currentPosition()
    );

    digitalWrite(STEP_C, LOW);
  }

  directionC = newDirectionC;

  enableThirdMotor();

  motorC.setMaxSpeed(
    thirdMotorSpeed
  );

  motorC.setAcceleration(
    THIRD_ACCEL_STEPS_S2
  );

  setContinuousTarget(
    motorC,
    directionC
  );

  thirdMotorRunning = true;
}

void refreshThirdMotorTarget()
{
  if (!thirdMotorRunning) {
    return;
  }

  if (
    directionC != 0 &&
    labs(motorC.distanceToGo()) <
    TARGET_REFRESH_ZONE
  ) {
    setContinuousTarget(
      motorC,
      directionC
    );
  }
}

void setThirdMotorSpeed(
  float newSpeed
)
{
  if (newSpeed <= 0) {
    return;
  }

  thirdMotorSpeed = newSpeed;

  motorC.setMaxSpeed(
    thirdMotorSpeed
  );
}

// =====================================================
// COMMS WATCHDOG
// =====================================================
// PL3.7.py's send_heartbeat() sends "H" over this same serial link every
// ~0.2s, unconditionally, whatever MODE the UI is in (see that file's
// autonomous_loop()) - so as long as the host process is alive and the
// USB/serial link is up, a recognized command arrives well under this
// timeout, even if nothing is actually driving. Only commands actually
// recognized by handleCommand()/handleJsonCommand() reset this (see
// processLine() below and this file's own returns) - unrecognized/
// malformed input (line noise, a flaky connection, wrong baud, bad JSON)
// does NOT count as proof the host is alive. If nothing recognized
// arrives for WATCHDOG_TIMEOUT_MS (USB unplugged, host crashed/hung,
// cable fault, or a badly corrupted link), stop both motor systems and
// latch watchdogTripped so the host can detect it happened via
// get_status - see sendStatus() below. This is independent of, and in
// addition to, PL3.7.py's own obstacle/pulse-cap safety logic on the
// host side, which can't protect against losing the link to this board
// itself. Same as the v1 (non-JSON) sketch - kept in sync with it
// deliberately.

#define WATCHDOG_TIMEOUT_MS 1000UL

unsigned long lastCommsMillis = 0;
bool watchdogTripped = false;

void checkCommsWatchdog()
{
  if (millis() - lastCommsMillis > WATCHDOG_TIMEOUT_MS) {
    if (wheelsRunning) {
      stopWheelMotors();
      watchdogTripped = true;
    }
    if (thirdMotorRunning) {
      stopThirdMotor();
      watchdogTripped = true;
    }
  }
}

// =====================================================
// LEGACY SINGLE-LETTER COMMAND HANDLER (unchanged)
// =====================================================

void queueWatchdogStatus();

bool handleCommand(
  char command
)
{
  command = toupper(command);
  bool recognized = true;

  switch (command) {

    // -------------------------------------------------
    // WHEEL COMMANDS
    // -------------------------------------------------

    case 'F':
      startWheelMotors(1, -1);
      break;

    case 'B':
      startWheelMotors(-1, 1);
      break;

    case 'L':
      startWheelMotors(-1, -1);
      break;

    case 'R':
      startWheelMotors(1, 1);
      break;

    case 'S':
      stopWheelMotors();
      break;

    // -------------------------------------------------
    // THIRD MOTOR COMMANDS
    // -------------------------------------------------

    case 'U':
      if (metricActive) break;
      startThirdMotor(1);
      break;

    case 'D':
      if (metricActive) break;
      startThirdMotor(-1);
      break;

    case 'X':
      stopThirdMotor();
      break;

    // -------------------------------------------------
    // THIRD MOTOR SPEED COMMANDS
    // -------------------------------------------------

    case '1':
      setThirdMotorSpeed(
        THIRD_SPEED_SLOW
      );
      break;

    case '2':
      setThirdMotorSpeed(
        THIRD_SPEED_MEDIUM
      );
      break;

    case '3':
      setThirdMotorSpeed(
        THIRD_SPEED_FAST
      );
      break;

    // -------------------------------------------------
    // IDENTIFY (for serial_ports.py auto-detection)
    // -------------------------------------------------

    case 'I':
      Serial.println("PLBASE");
      break;

    // -------------------------------------------------
    // HEARTBEAT (see COMMS WATCHDOG above) - intentionally a no-op
    // otherwise, same as before this case existed, but must be
    // explicitly recognized so it counts as proof the host is alive.
    // -------------------------------------------------

    case 'H':
      break;

    // Fast watchdog telemetry: no JSON parsing or float/string formatting.
    case 'W':
      queueWatchdogStatus();
      break;

    case 'C':
      watchdogTripped = false;
      break;

    // 'P' (precision) is deliberately NOT handled here - same as before
    // v2.0. Precision now has a real implementation, but only via the
    // JSON {"cmd":"set_precision",...} command below; the single-letter
    // 'P' stays a no-op to avoid guessing which legacy caller might
    // still rely on it being silently ignored.

    default:
      recognized = false;
      break;
  }

  return recognized;
}

// =====================================================
// JSON COMMAND HANDLER (new in v2.0)
// =====================================================

// Non-blocking status reply. get_status is polled by PL3.7.py every ~2s
// during normal operation (see COMMS WATCHDOG above) - the ~150 bytes this
// reply used to Serial.print() directly take ~150ms to drain at 9600 baud,
// but the AVR's Serial TX ring buffer is only 64 bytes, so printing it
// synchronously blocked inside readSerialCommands() (called at the top of
// loop(), BEFORE motorA.run()/motorB.run()) for up to ~100ms EVERY poll -
// a real, periodic stepping gap diagnosed as the platform's recurring
// movement jiggle, not a comms delay. queueStatus() builds the reply into
// a buffer once; pumpStatusOutput() drains a few bytes at a time, bounded
// by Serial.availableForWrite(), called every loop() iteration so run()
// is never starved waiting for it.
#define STATUS_BUF_SIZE 160
char statusBuf[STATUS_BUF_SIZE];
uint8_t statusLen = 0;
uint8_t statusSent = 0;

void queueWatchdogStatus()
{
  // Do not corrupt an earlier reply that is still draining.
  if (statusSent < statusLen) return;
  statusBuf[0] = 'W';
  statusBuf[1] = watchdogTripped ? '1' : '0';
  statusBuf[2] = '\n';
  statusLen = 3;
  statusSent = 0;
}

void queueMetricStatus()
{
  if (statusSent < statusLen) return;
  int n = snprintf(statusBuf, STATUS_BUF_SIZE,
    "{\"msg\":\"metric\",\"id\":%ld,\"state\":%u,\"a\":%ld,\"b\":%ld,\"busy\":%u,\"watchdog\":%u}\n",
    metricId, (unsigned)metricResult, motorA.currentPosition()-metricA0,
    motorB.currentPosition()-metricB0, (unsigned)(wheelsRunning || thirdMotorRunning),
    (unsigned)watchdogTripped);
  if (n <= 0 || n >= STATUS_BUF_SIZE) return;
  statusLen = (uint8_t)n;
  statusSent = 0;
}

void queueStatus()
{
  char speedBuf[12];
  dtostrf(thirdMotorSpeed, 0, 2, speedBuf);

  int n = snprintf(statusBuf, STATUS_BUF_SIZE,
    "{\"msg\":\"status\",\"wheels_running\":%s,\"dirA\":%d,\"dirB\":%d,"
    "\"third_motor_running\":%s,\"third_speed\":%s,\"precision\":%s,"
    "\"watchdog_tripped\":%s}\n",
    wheelsRunning ? "true" : "false",
    (int)directionA, (int)directionB,
    thirdMotorRunning ? "true" : "false",
    speedBuf,
    precisionMode ? "true" : "false",
    watchdogTripped ? "true" : "false");

  if (n < 0) {
    n = 0;
  } else if (n >= STATUS_BUF_SIZE) {
    n = STATUS_BUF_SIZE - 1;
  }
  statusLen = (uint8_t)n;
  statusSent = 0;
}

void pumpStatusOutput()
{
  if (statusSent >= statusLen) {
    return;
  }
  // Bound work per loop even when a legacy full status reply is queued.
  int avail = min(Serial.availableForWrite(), 4);
  while (avail > 0 && statusSent < statusLen) {
    Serial.write((uint8_t)statusBuf[statusSent]);
    statusSent++;
    avail--;
  }
}

// Returns true if "cmd" matched a known command name - independent of
// whether that command's own sub-fields (e.g. "dir") were valid, since
// the point is "the host sent something comprehensible", not "the
// command was fully actionable". Used by processLine() to decide
// whether this counts towards the comms watchdog (see COMMS WATCHDOG
// above) - a missing/unknown "cmd" does not.
bool handleJsonCommand(JsonDocument &doc)
{
  const char *cmd = doc["cmd"];
  if (!cmd) {
    return false;
  }

  if (strcmp(cmd, "hello") == 0) {
    Serial.println(F("{\"msg\":\"hello\",\"board\":\"PLBASE\",\"firmware\":\"2.0\"}"));
  }
  else if (strcmp(cmd, "metric_status") == 0) {
    queueMetricStatus();
  }
  else if (strcmp(cmd, "metric_start") == 0) {
    long id = doc["id"] | 0L;
    long steps = doc["steps"] | 0L;
    if (id > 0 && steps >= 1 && steps <= 4000 && !wheelsRunning &&
        !thirdMotorRunning && !watchdogTripped && !metricActive) {
      metricId = id;
      metricA0 = motorA.currentPosition();
      metricB0 = motorB.currentPosition();
      startWheelMotors(1, -1);
      motorA.setMaxSpeed(900.0);
      motorB.setMaxSpeed(900.0);
      motorA.moveTo(metricA0 + steps);
      motorB.moveTo(metricB0 - steps);
      metricStart = metricLease = millis();
      metricResult = 1;
      metricActive = true;
    }
    queueMetricStatus();
  }
  else if (strcmp(cmd, "metric_tick") == 0) {
    long id = doc["id"] | 0L;
    if (metricActive && id == metricId) metricLease = millis();
    queueMetricStatus();
  }
  else if (strcmp(cmd, "drive") == 0) {
    const char *dir = doc["dir"];
    if (dir) {
      if (strcmp(dir, "forward") == 0) startWheelMotors(1, -1);
      else if (strcmp(dir, "back") == 0) startWheelMotors(-1, 1);
      else if (strcmp(dir, "left") == 0) startWheelMotors(-1, -1);
      else if (strcmp(dir, "right") == 0) startWheelMotors(1, 1);
    }
  }
  else if (strcmp(cmd, "stop") == 0) {
    // Unified stop - halts BOTH wheels and third motor. The old protocol
    // only ever had these as two separate commands ('S' and 'X').
    stopWheelMotors();
    stopThirdMotor();
  }
  else if (strcmp(cmd, "stop_drive") == 0) {
    stopWheelMotors();
  }
  else if (strcmp(cmd, "stop_third") == 0) {
    stopThirdMotor();
  }
  else if (strcmp(cmd, "third_motor") == 0) {
    if (metricActive) return true;
    const char *dir = doc["dir"];
    if (dir) {
      if (strcmp(dir, "up") == 0) startThirdMotor(1);
      else if (strcmp(dir, "down") == 0) startThirdMotor(-1);
    }
  }
  else if (strcmp(cmd, "set_third_speed") == 0) {
    const char *speed = doc["speed"];
    if (speed) {
      if (strcmp(speed, "slow") == 0) setThirdMotorSpeed(THIRD_SPEED_SLOW);
      else if (strcmp(speed, "medium") == 0) setThirdMotorSpeed(THIRD_SPEED_MEDIUM);
      else if (strcmp(speed, "fast") == 0) setThirdMotorSpeed(THIRD_SPEED_FAST);
    }
  }
  else if (strcmp(cmd, "set_precision") == 0) {
    if (metricActive) return true;
    precisionMode = doc["on"] | false;
    // Re-apply immediately if the wheels are already moving, so toggling
    // precision mid-drive takes effect without needing a stop/restart.
    if (wheelsRunning) {
      motorA.setMaxSpeed(currentWheelMaxSpeed());
      motorB.setMaxSpeed(currentWheelMaxSpeed());
    }
  }
  else if (strcmp(cmd, "get_status") == 0) {
    queueStatus();
  }
  else if (strcmp(cmd, "clear_watchdog") == 0) {
    watchdogTripped = false;
  }
  else {
    // Unrecognized "cmd" values are silently ignored, matching the
    // legacy handler's own default:break; behavior rather than erroring.
    return false;
  }

  return true;
}

// =====================================================
// SERIAL READER
// =====================================================
//
// Buffers bytes into a fixed-size line until '\n'/'\r', then dispatches:
//   - a 1-character line goes to the unchanged legacy handleCommand()
//   - a line starting with '{' is parsed as JSON and goes to
//     handleJsonCommand()
//   - anything else is ignored (matches the legacy default:break;)
//
// A fixed char[] buffer is used instead of Arduino's String class
// deliberately - growing a String on every byte risks heap fragmentation
// over a long unattended field run on a memory-constrained AVR board;
// the original firmware never allocated on the heap at all (pure
// char-by-char dispatch), and this keeps that property for the new
// line-buffered path too.

#define LINE_BUF_SIZE 96
char lineBuf[LINE_BUF_SIZE];
uint8_t lineLen = 0;

void processLine(char *line, uint8_t len)
{
  if (len == 0) {
    return;
  }

  if (len == 1) {
    if (handleCommand(line[0])) {
      lastCommsMillis = millis();
    }
    return;
  }

  if (line[0] == '{') {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, line, len);
    if (!err && handleJsonCommand(doc)) {
      lastCommsMillis = millis();
    }
    // Malformed JSON, or JSON with an unrecognized "cmd", is silently
    // dropped - no error reply, matching the legacy protocol's own
    // silence on unrecognized input - and does not reset the watchdog.
  }

  // Multi-character, non-JSON, non-single-letter lines are ignored, and
  // likewise do not reset the comms watchdog (see COMMS WATCHDOG above) -
  // garbage/corrupted data shouldn't look like proof the host is alive.
}

void readSerialCommands()
{
  while (Serial.available() > 0) {
    char received = (char)Serial.read();

    if (received == '\n' || received == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        processLine(lineBuf, lineLen);
        lineLen = 0;
      }
      continue;
    }

    if (received == ' ' || received == '\t') {
      continue;
    }

    if (lineLen < LINE_BUF_SIZE - 1) {
      lineBuf[lineLen++] = received;
    }
    // Overflow bytes beyond LINE_BUF_SIZE are dropped rather than
    // overrunning the buffer; a well-formed command never approaches 96
    // chars, so this only ever discards garbage.
  }
}

// =====================================================
// SETUP
// =====================================================

void setup()
{
  pinMode(EN_A, OUTPUT);
  pinMode(EN_B, OUTPUT);
  pinMode(EN_C, OUTPUT);

  pinMode(STEP_A, OUTPUT);
  pinMode(STEP_B, OUTPUT);
  pinMode(STEP_C, OUTPUT);

  pinMode(DIR_A, OUTPUT);
  pinMode(DIR_B, OUTPUT);
  pinMode(DIR_C, OUTPUT);

  disableWheelMotors();
  disableThirdMotor();

  digitalWrite(STEP_A, LOW);
  digitalWrite(STEP_B, LOW);
  digitalWrite(STEP_C, LOW);

  // Minimum STEP pulse width.
  motorA.setMinPulseWidth(5);
  motorB.setMinPulseWidth(5);
  motorC.setMinPulseWidth(5);

  // Wheel configuration.
  motorA.setMaxSpeed(
    WHEEL_MAX_SPEED_STEPS_S
  );

  motorB.setMaxSpeed(
    WHEEL_MAX_SPEED_STEPS_S
  );

  motorA.setAcceleration(
    WHEEL_ACCEL_STEPS_S2
  );

  motorB.setAcceleration(
    WHEEL_ACCEL_STEPS_S2
  );

  // Third motor configuration.
  motorC.setMaxSpeed(
    thirdMotorSpeed
  );

  motorC.setAcceleration(
    THIRD_ACCEL_STEPS_S2
  );

  motorA.setCurrentPosition(0);
  motorB.setCurrentPosition(0);
  motorC.setCurrentPosition(0);

  Serial.begin(115200);

  stopWheelMotors();
  stopThirdMotor();

  // Grace period before the first real watchdog check - otherwise it
  // could fire before the host has had a chance to send anything at all.
  lastCommsMillis = millis();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop()
{
  readSerialCommands();
  checkCommsWatchdog();

  if (metricActive && (millis()-metricLease > 350UL ||
                       millis()-metricStart > 8000UL)) {
    stopWheelMotors();
  }
  refreshWheelTargets();
  refreshThirdMotorTarget();

  if (wheelsRunning) {
    motorA.run();
    motorB.run();
    if (metricActive && motorA.distanceToGo() == 0 && motorB.distanceToGo() == 0) {
      metricActive = false;
      metricResult = 2;
      stopWheelMotors();
    }
  }

  if (thirdMotorRunning) {
    motorC.run();
  }

  // Non-blocking: drains whatever of a queued get_status reply fits
  // without blocking - see queueStatus()/pumpStatusOutput() above.
  pumpStatusOutput();
}
