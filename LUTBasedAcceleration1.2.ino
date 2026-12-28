// ================= PIN CONFIG =================
#define STEP_A 11
#define DIR_A  4
#define EN_A   2   // LOW = enable

#define STEP_B 12
#define DIR_B  5
#define EN_B   6   // LOW = enable

// ================= MOTOR CONFIG =================
#define FULL_STEPS     200
#define MICROSTEPS     8
#define STEPS_PER_REV  (FULL_STEPS * MICROSTEPS)

// ================= SPEED =================
// Normal mode (accelerating)
#define START_RPM_X100      100
#define MAX_RPM_X100       9000
#define ACCEL_X100          20
#define ACCEL_INTERVAL_MS    5

// Precision mode (no accel, steady speed)
#define PRECISION_RPM_X100  100   // <-- 6.00 RPM (tune this!)
// You can try 800..1500 depending on your robot

// ================= TIMER =================
#define PRESCALER      8
#define TICKS_PER_SEC  (F_CPU / PRESCALER)

// ================= STATE =================
volatile int32_t rpm_x100 = 0;
volatile bool running = false;
volatile bool stepState = false;
volatile uint32_t lastAccelMs = 0;

volatile bool precision_mode = false;

// ================= TIMER1 =================
void setupTimer1() {
  noInterrupts();

  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;

  TCCR1B |= (1 << WGM12);   // CTC
  TCCR1B |= (1 << CS11);    // prescaler 8

  OCR1A = 50000;            // slow idle rate
  TIMSK1 |= (1 << OCIE1A);

  interrupts();
}

static inline uint16_t rpm_to_ocr(int32_t rpm_x100_local) {
  uint32_t stepsPerSec = ((uint32_t)rpm_x100_local * STEPS_PER_REV) / 6000UL;
  if (stepsPerSec < 10) stepsPerSec = 10;

  uint32_t ocr = TICKS_PER_SEC / (stepsPerSec * 2UL);
  if (ocr < 150) ocr = 150; // safe pulse width
  if (ocr > 65535) ocr = 65535;
  return (uint16_t)ocr;
}

// ================= ISR =================
ISR(TIMER1_COMPA_vect) {
  if (!running) return;

  stepState = !stepState;
  digitalWrite(STEP_A, stepState);
  digitalWrite(STEP_B, stepState);

  // only update speed/ocr on rising edge
  if (!stepState) return;

  uint32_t now = millis();

  if (precision_mode) {
    // Steady speed, no acceleration
    rpm_x100 = PRECISION_RPM_X100;
  } else {
    // ---- TIME-BASED ACCELERATION ----
    if (now - lastAccelMs >= ACCEL_INTERVAL_MS) {
      lastAccelMs = now;
      if (rpm_x100 < MAX_RPM_X100) {
        rpm_x100 += ACCEL_X100;
        if (rpm_x100 > MAX_RPM_X100) rpm_x100 = MAX_RPM_X100;
      }
    }
  }

  OCR1A = rpm_to_ocr(rpm_x100);
}

// ================= COMMAND =================
void stop_motors() {
  running = false;
  rpm_x100 = 0;

  digitalWrite(STEP_A, LOW);
  digitalWrite(STEP_B, LOW);
  digitalWrite(EN_A, HIGH);
  digitalWrite(EN_B, HIGH);
}

void start_motors() {
  // When we start, choose initial rpm based on mode
  if (precision_mode) rpm_x100 = PRECISION_RPM_X100;
  else rpm_x100 = START_RPM_X100;

  lastAccelMs = millis();
  running = true;

  digitalWrite(EN_A, LOW);
  digitalWrite(EN_B, LOW);

  OCR1A = rpm_to_ocr(rpm_x100);
}

void command(char c) {
  c = toupper(c);

  // Toggle precision mode anytime
  if (c == 'P') {
    precision_mode = !precision_mode;

    // If currently running, immediately apply the new mode speed
    if (running) {
      if (precision_mode) rpm_x100 = PRECISION_RPM_X100;
      else rpm_x100 = START_RPM_X100;
      OCR1A = rpm_to_ocr(rpm_x100);
    }

    //Serial.print("PRECISION=");
    //Serial.println(precision_mode ? "ON" : "OFF");
    return;
  }

  if (c == 'S') {
    stop_motors();
    return;
  }

  // Direction commands
  if (c == 'F') {
    digitalWrite(DIR_A, LOW);
    digitalWrite(DIR_B, HIGH);
  } else if (c == 'B') {
    digitalWrite(DIR_A, HIGH);
    digitalWrite(DIR_B, LOW);
  } else if (c == 'L') {
    digitalWrite(DIR_A, LOW);
    digitalWrite(DIR_B, LOW);
  } else if (c == 'R') {
    digitalWrite(DIR_A, HIGH);
    digitalWrite(DIR_B, HIGH);
  } else {
    return;
  }

  start_motors();
}

// ================= SETUP =================
void setup() {
  pinMode(STEP_A, OUTPUT);
  pinMode(DIR_A, OUTPUT);
  pinMode(EN_A, OUTPUT);

  pinMode(STEP_B, OUTPUT);
  pinMode(DIR_B, OUTPUT);
  pinMode(EN_B, OUTPUT);

  digitalWrite(EN_A, HIGH);
  digitalWrite(EN_B, HIGH);

  Serial.begin(9600);
  setupTimer1();
}

// ================= LOOP =================
void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    command(c);
  }
}
