// TASK 1 (group 5, odd) - slew-rate steering for 90 degree corners:
//   press SELECT -> follow line -> stop at 50 cm -> wait 2 s (shows distance and time)
//   -> continue -> stop at black finish bar (shows distance and time)

#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Pins ----------
const int LEFT_PIN  = 11;   // L298N IN1 (left forward)
const int LEFT_REV  = 2;    // L298N IN2 (left reverse)
const int RIGHT_PIN = 12;   // L298N IN3 (right forward)
const int RIGHT_REV = 3;    // L298N IN4 (right reverse)
const int IR_LEFT   = A2;   // line sensors: LOW = black, HIGH = white
const int IR_RIGHT  = A1;
const int ENC_L     = A3;   // speed sensors (DO pin)
const int ENC_R     = 13;

// ---------- Motor deadband and balance ----------
const int LEFT_MIN  = 38;   // raise if left motor stalls at low speed
const int RIGHT_MIN = 45;   // raise if right motor stalls at low speed
const int LEFT_MAX  = 92;   // lower if left motor pulls right
const int RIGHT_MAX = 88;   // lower if right motor pulls left

// ---------- Speeds (0-100 %) ----------
const int RUN_SPEED  = 40;   // speed before 50 cm stop
const int BASE_SPEED = 40;   // speed after 50 cm stop

// ---------- Steering with a slew rate ----------
// The steering command ("steer", in % of speed split between the wheels) is not set directly.
// It CLIMBS at TURN_RISE while a sensor sees the line, and FALLS at TURN_FALL while both sensors are white.
//   - short touch of the line  -> steer only reaches a small value and fades out fast: smooth, no zigzag
//   - sensor stays on the line -> steer keeps climbing up to TURN_DIFF_MAX (inner wheel reverses) = 90 degree corner,
//                                 and after the sensor sees white it fades out slowly, so the car finishes the turn
const int TURN_DIFF     = 22;     // steering a sensor gives the moment it touches the line (gentle start)
const int TURN_DIFF_MAX = 120;    // strongest steering (inner wheel reverses when this is bigger than the base speed)
const float TURN_RISE   = 700.0;  // climb rate while a sensor is on the line (% per second). Higher = reaches a hard turn sooner
const float TURN_FALL   = 250.0;  // fade rate while both sensors are white (% per second). Lower = keeps turning longer

// ---------- Task settings ----------
const float TASK_CM = 50.0;                  // stop at 50 cm
const unsigned long STOP_MS = 2000;          // pause 2 s at 50 cm
const unsigned long TASK_MAX_MS = 8000;      // safety timeout before 50 cm stop
const unsigned long FINISH_MS = 50;          // both sensors black this long = finish bar
const unsigned long FINISH_IGNORE_MS = 1500; // ignore finish bar right after SELECT

// ---------- Distance ----------
const float PULSES_PER_REV    = 20.0;
const float WHEEL_DIAMETER_CM = 6.6;
const float DIST_SCALE        = 0.88;   // calibrate: actual_cm / lcd_cm
const unsigned long ENC_DEBOUNCE_US = 2000;   // ignore wheel-sensor edges closer than this (noise filter)

// ---------- State variables ----------
long lCount = 0, rCount = 0;
bool lLevel = false, rLevel = false;
unsigned long lEdge = 0, rEdge = 0;
int leftDuty = 0, rightDuty = 0;
unsigned long startTime = 0, lastDraw = 0, bothSince = 0;
float steer = 0;                            // slew-limited steering command: < 0 steer left, > 0 steer right
unsigned long lastSteerUs = 0;

bool seesBlack(int pin) {
  return digitalRead(pin) == LOW;
}

// Maps 1..100% into each motor's working range (MIN..MAX)
void setMotors(int left, int right) {
  int lClamped = constrain(left, -100, 100);
  int rClamped = constrain(right, -100, 100);

  if (lClamped > 0)      leftDuty = map(lClamped, 1, 100, LEFT_MIN, LEFT_MAX);
  else if (lClamped < 0) leftDuty = -map(-lClamped, 1, 100, LEFT_MIN, LEFT_MAX);
  else                   leftDuty = 0;

  if (rClamped > 0)      rightDuty = map(rClamped, 1, 100, RIGHT_MIN, RIGHT_MAX);
  else if (rClamped < 0) rightDuty = -map(-rClamped, 1, 100, RIGHT_MIN, RIGHT_MAX);
  else                   rightDuty = 0;
}

// 5 ms software PWM period (50 us per 1%) = 200 Hz, much smoother than 20 ms
void updateMotors() {
  unsigned long t = micros() % 5000UL;
  digitalWrite(LEFT_PIN,  leftDuty  > 0 && t < 50UL * (unsigned long)leftDuty);
  digitalWrite(LEFT_REV,  leftDuty  < 0 && t < 50UL * (unsigned long)(-leftDuty));
  digitalWrite(RIGHT_PIN, rightDuty > 0 && t < 50UL * (unsigned long)rightDuty);
  digitalWrite(RIGHT_REV, rightDuty < 0 && t < 50UL * (unsigned long)(-rightDuty));
}

void allOff() {
  leftDuty = 0;
  rightDuty = 0;
  digitalWrite(LEFT_PIN, LOW);
  digitalWrite(LEFT_REV, LOW);
  digitalWrite(RIGHT_PIN, LOW);
  digitalWrite(RIGHT_REV, LOW);
}

// Counts rising edges, ignoring noise pulses that come too soon after the last edge
void pollEncoders() {
  bool a = digitalRead(ENC_L);
  if (a != lLevel && micros() - lEdge >= ENC_DEBOUNCE_US) {
    lLevel = a;
    lEdge = micros();
    if (a && leftDuty > 0) lCount++;
  }

  bool b = digitalRead(ENC_R);
  if (b != rLevel && micros() - rEdge >= ENC_DEBOUNCE_US) {
    rLevel = b;
    rEdge = micros();
    if (b && rightDuty > 0) rCount++;
  }
}

float getDistanceCm() {
  float avgPulses = (lCount + rCount) / 2.0;
  return (avgPulses / PULSES_PER_REV) * PI * WHEEL_DIAMETER_CM * DIST_SCALE;
}

void resetSteering() {
  steer = 0;
  lastSteerUs = micros();
}

// Slew-rate steering: the command climbs while a sensor is on the line and fades when both are white
void steerSmooth(int base) {
  unsigned long nowUs = micros();
  float dt = (nowUs - lastSteerUs) / 1000000.0;
  lastSteerUs = nowUs;
  if (dt > 0.05) dt = 0.05;                         // after a pause, do not jump

  bool lBlack = seesBlack(IR_LEFT);
  bool rBlack = seesBlack(IR_RIGHT);
  int side = (lBlack && !rBlack) ? -1 : ((rBlack && !lBlack) ? 1 : 0);   // -1 = line on left, +1 = line on right

  if (side != 0) {
    if (side * steer < TURN_DIFF) steer = side * TURN_DIFF;   // a new touch (or the other side) starts gentle
    steer += side * TURN_RISE * dt;                           // keeps climbing while the sensor stays on the line
    steer = constrain(steer, -TURN_DIFF_MAX, TURN_DIFF_MAX);
  } else {
    float step = TURN_FALL * dt;                              // both white: fade out slowly (the turn keeps going)
    if (steer > step)       steer -= step;
    else if (steer < -step) steer += step;
    else                    steer = 0;
  }

  setMotors(base + (int)steer, base - (int)steer);            // steer > 0: left wheel faster = turn right
}

void showResult() {
  lcd.setCursor(0, 0);
  lcd.print("Dist: ");
  lcd.print(getDistanceCm(), 1);
  lcd.print(" cm     ");
  lcd.setCursor(0, 1);
  lcd.print("Time: ");
  lcd.print((millis() - startTime) / 1000.0, 1);
  lcd.print(" s      ");
}

void drawLcd() {
  if (millis() - lastDraw < 400) return;
  lastDraw = millis();
  showResult();
}

void finish() {
  allOff();
  showResult();
  while (true) {}
}

void followStep(int base, bool checkFinish) {
  pollEncoders();
  steerSmooth(base);
  updateMotors();
  drawLcd();

  bool armed = checkFinish && (millis() - startTime > FINISH_IGNORE_MS);
  if (armed && seesBlack(IR_LEFT) && seesBlack(IR_RIGHT)) {
    if (bothSince == 0) bothSince = millis();
    if (millis() - bothSince >= FINISH_MS) finish();
  } else {
    bothSince = 0;
  }
}

void setup() {
  lcd.begin(16, 2);
  pinMode(LEFT_PIN, OUTPUT);
  pinMode(LEFT_REV, OUTPUT);
  pinMode(RIGHT_PIN, OUTPUT);
  pinMode(RIGHT_REV, OUTPUT);
  pinMode(IR_LEFT, INPUT);
  pinMode(IR_RIGHT, INPUT);
  pinMode(ENC_L, INPUT);
  pinMode(ENC_R, INPUT);
  allOff();
  lLevel = digitalRead(ENC_L);
  rLevel = digitalRead(ENC_R);
}

void loop() {
  // 0. Wait for SELECT button on A0
  while (true) {
    if (millis() - lastDraw >= 200) {
      lastDraw = millis();
      lcd.setCursor(0, 0);
      lcd.print("E:");
      lcd.print((int)digitalRead(ENC_L));
      lcd.print((int)digitalRead(ENC_R));
      lcd.print("          ");
      lcd.setCursor(0, 1);
      lcd.print("L:");
      lcd.print((int)seesBlack(IR_LEFT));
      lcd.print(" R:");
      lcd.print((int)seesBlack(IR_RIGHT));
      lcd.print(" SELECT  ");
    }
    int btn = analogRead(A0);
    if (btn > 600 && btn < 850) break;
  }

  // Reset counters and timers
  lCount = 0;
  rCount = 0;
  lLevel = digitalRead(ENC_L);
  rLevel = digitalRead(ENC_R);
  lEdge = rEdge = micros();
  bothSince = 0;
  resetSteering();
  startTime = millis();
  lastDraw = 0;
  lcd.clear();

  // 1. Follow line until 50 cm (or safety timeout)
  while (getDistanceCm() < TASK_CM && (millis() - startTime < TASK_MAX_MS)) {
    followStep(RUN_SPEED, true);
  }

  // 2. Stop for 2 s and display distance and time
  allOff();
  showResult();
  delay(STOP_MS);

  // 3. Continue until black finish bar
  bothSince = 0;
  resetSteering();
  while (true) {
    followStep(BASE_SPEED, true);
  }
}
