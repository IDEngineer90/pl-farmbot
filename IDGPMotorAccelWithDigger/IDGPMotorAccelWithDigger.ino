#include <AccelStepper.h>
#include <ctype.h>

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

void stopWheelMotors()
{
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
// USB/serial link is up, a recognized byte arrives well under this
// timeout, even if nothing is actually driving. Only RECOGNIZED
// commands (including 'H' itself) reset this - unrecognized/garbage
// bytes (line noise, a flaky connection, wrong baud) do NOT count as
// proof the host is alive, see handleCommand() below. If nothing
// recognized arrives for WATCHDOG_TIMEOUT_MS (USB unplugged, host
// crashed/hung, cable fault, or a badly corrupted link), stop both
// motor systems. This is independent of, and in addition to,
// PL3.7.py's own obstacle/pulse-cap safety logic on the host side, which
// can't protect against losing the link to this board itself.

#define WATCHDOG_TIMEOUT_MS 1000UL

unsigned long lastCommsMillis = 0;

void checkCommsWatchdog()
{
  if (millis() - lastCommsMillis > WATCHDOG_TIMEOUT_MS) {
    if (wheelsRunning) {
      stopWheelMotors();
    }
    if (thirdMotorRunning) {
      stopThirdMotor();
    }
  }
}

// =====================================================
// COMMAND HANDLER
// =====================================================

void handleCommand(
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
      startThirdMotor(1);
      break;

    case 'D':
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
    // IDENTIFY (for serial_ports.py auto-detection - this
    // sketch otherwise never talks back over Serial)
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

    default:
      recognized = false;
      break;
  }

  if (recognized) {
    lastCommsMillis = millis();
  }
}

// =====================================================
// SERIAL READER
// =====================================================

void readSerialCommands()
{
  while (Serial.available() > 0) {
    char received = Serial.read();

    if (
      received == '\n' ||
      received == '\r' ||
      received == ' ' ||
      received == '\t'
    ) {
      continue;
    }

    handleCommand(received);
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

  Serial.begin(9600);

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

  refreshWheelTargets();
  refreshThirdMotorTarget();

  if (wheelsRunning) {
    motorA.run();
    motorB.run();
  }

  if (thirdMotorRunning) {
    motorC.run();
  }
}
