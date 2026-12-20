// TASK 1 (group 5, odd) - no ramp:
//   press SELECT -> follow the line -> stop at 50 cm -> wait 2 s (shows distance and time)
//   -> continue -> stop at the black finish bar (shows distance and time)
// Speed sensors: DO pin -> A3 (left) and D13 (right)
#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Pins ----------
const int LEFT_PIN  = 2;    // L298N IN1 (left forward)
const int LEFT_REV  = 11;   // L298N IN2 (left reverse)
const int RIGHT_PIN = 3;    // L298N IN3 (right forward)
const int RIGHT_REV = 12;   // L298N IN4 (right reverse)
const int IR_LEFT   = A2;   // line sensors: LOW = black
const int IR_RIGHT  = A1;
const int ENC_L     = A3;   // speed sensors (DO pin of the module)
const int ENC_R     = 13;

// ---------- Motor deadband and balance ----------
const int LEFT_MIN  = 38;   // raise if the left motor stalls on turns
const int RIGHT_MIN = 45;   // raise if the right motor is the weaker one
const int LEFT_MAX  = 100;  // lower if the left motor is stronger and pulls right
const int RIGHT_MAX = 95;   // lower if the right motor is stronger and pulls left

// ---------- Speeds (%) ----------
const int RUN_SPEED  = 50;   // speed until the 50 cm (lower it if the car overshoots the stop)
const int BASE_SPEED = 60;   // speed after the stop (raise in steps of 5 once it follows cleanly)

// ---------- Task settings ----------
const float TASK_CM = 50.0;                  // group 5 (odd): 50 cm, counted from the start
const unsigned long STOP_MS = 2000;          // group 5 (odd): 2 s
const unsigned long TASK_MAX_MS = 8000;      // safety: stop after this long even if the wheel counter never reaches 50 cm
const unsigned long FINISH_MS = 40;          // both sensors black this long = finish bar
const unsigned long FINISH_IGNORE_MS = 1500; // ignore the finish bar for this long after SELECT (the car starts on the track)

// ---------- PID ----------
float Kp = 50.0;                // steering strength (try 30..60)
float Ki = 0.0;                 // leave at 0 for 2 digital sensors
float Kd = 0.5;                 // damping on wobbling (try 0.3..1.5; high values make it jittery)
const float ERR_RISE  = 0.90;   // how fast the error grows when a sensor sees the line (0..1)
const float ERR_DECAY = 0.97;   // how slowly the error fades after the line is lost (0..1)
const int   MIN_WHEEL = -40;    // lowest wheel speed (%), negative = inner wheel reverses on sharp turns
                                // set to 0 if reversing makes it jittery

// ---------- Distance ----------
const float PULSES_PER_REV    = 20.0;
const float WHEEL_DIAMETER_CM = 6.6;
const float DIST_SCALE        = 0.8;

// ---------- Variables ----------
long lCount = 0, rCount = 0;
bool lLevel = false, rLevel = false;
int leftDuty = 0, rightDuty = 0;
float integ = 0, lastErr = 0, errF = 0;
unsigned long startTime = 0, lastDraw = 0, lastPid = 0, bothSince = 0;

// ================= Motors =================
bool seesBlack(int pin) {
  return digitalRead(pin) == LOW;
}

// Maps 1..100% into each motor's working range (MIN..MAX) so the weaker wheel never stalls
void setMotors(int left, int right) {
  if (left > 0) leftDuty = map(constrain(left, 1, 100), 1, 100, LEFT_MIN, LEFT_MAX);
  else if (left < 0) leftDuty = -map(constrain(-left, 1, 100), 1, 100, LEFT_MIN, LEFT_MAX);
  else leftDuty = 0;

  if (right > 0) rightDuty = map(constrain(right, 1, 100), 1, 100, RIGHT_MIN, RIGHT_MAX);
  else if (right < 0) rightDuty = -map(constrain(-right, 1, 100), 1, 100, RIGHT_MIN, RIGHT_MAX);
  else rightDuty = 0;
}

// 20 ms software PWM period (200 us per 1%)
void updateMotors() {
  unsigned long t = micros() % 20000UL;
  digitalWrite(LEFT_PIN,  leftDuty  > 0 && t < 200UL * (unsigned long)leftDuty);
  digitalWrite(LEFT_REV,  leftDuty  < 0 && t < 200UL * (unsigned long)(-leftDuty));
  digitalWrite(RIGHT_PIN, rightDuty > 0 && t < 200UL * (unsigned long)rightDuty);
  digitalWrite(RIGHT_REV, rightDuty < 0 && t < 200UL * (unsigned long)(-rightDuty));
}

void allOff() {
  leftDuty = 0;
  rightDuty = 0;
  digitalWrite(LEFT_PIN, LOW);
  digitalWrite(LEFT_REV, LOW);
  digitalWrite(RIGHT_PIN, LOW);
  digitalWrite(RIGHT_REV, LOW);
}

// ================= Distance =================
void pollEncoders() {
  bool a = digitalRead(ENC_L);
  if (a != lLevel) {
    lLevel = a;
    if (a && leftDuty > 0) lCount++;
  }
  bool b = digitalRead(ENC_R);
  if (b != rLevel) {
    rLevel = b;
    if (b && rightDuty > 0) rCount++;
  }
}

float getDistanceCm() {
  float avgPulses = (lCount + rCount) / 2.0;
  return (avgPulses / PULSES_PER_REV) * PI * WHEEL_DIAMETER_CM * DIST_SCALE;
}

// ================= PID line following =================
void pidStep(int base) {
  float dt = (micros() - lastPid) / 1000000.0;
  if (dt < 0.01) return;                       // run every 10 ms
  lastPid = micros();

  float raw = (int)seesBlack(IR_RIGHT) - (int)seesBlack(IR_LEFT);   // -1, 0 or +1

  if (raw != 0) errF = (1.0 - ERR_RISE) * errF + ERR_RISE * raw;
  else errF = ERR_DECAY * errF;

  float P = errF;
  integ += errF * dt;
  integ = constrain(integ, -0.4, 0.4);
  float D = (errF - lastErr) / dt;
  lastErr = errF;

  float steer = Kp * P + Ki * integ + Kd * D;

  // If one wheel hits 100%, move the clipped amount to the other wheel so the
  // turn keeps its full strength at any base speed.
  float l = base + steer;
  float r = base - steer;
  if (l > 100) { r -= (l - 100); l = 100; }
  if (r > 100) { l -= (r - 100); r = 100; }

  int lsp = constrain((int)l, MIN_WHEEL, 100);
  int rsp = constrain((int)r, MIN_WHEEL, 100);
  setMotors(lsp, rsp);
}

// ================= Screen and finish =================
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

void finish() {                                // stop, show distance and time, and stay stopped
  allOff();
  showResult();
  while (true) {}
}

void followStep(int base, bool checkFinish) {
  pollEncoders();
  pidStep(base);
  updateMotors();
  drawLcd();

  // Both sensors black = the black finish bar: stop. Armed after FINISH_IGNORE_MS.
  bool armed = checkFinish && millis() - startTime > FINISH_IGNORE_MS;
  if (armed && seesBlack(IR_LEFT) && seesBlack(IR_RIGHT)) {
    if (bothSince == 0) bothSince = millis();
    if (millis() - bothSince >= FINISH_MS) finish();
  } else {
    bothSince = 0;
  }
}

// Does NOT clear errF / lastErr, so the car remembers which side the line was
// on after the 2 s stop. Those are cleared once, right after SELECT.
void resetPid() {
  integ = 0;
  lastPid = micros();
  bothSince = 0;
}

// ================= Setup =================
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
  lLevel = digitalRead(ENC_L);                 // start from the real level so no false first pulse
  rLevel = digitalRead(ENC_R);
}

// ================= Task 1 run =================
void loop() {
  // 0. Wait for SELECT. Row 1 shows the wheel sensors, row 2 the line sensors (1 = black).
  while (true) {
    if (millis() - lastDraw >= 200) {
      lastDraw = millis();
      lcd.setCursor(0, 0);
      lcd.print("E:");                          // turn each wheel by hand, its digit must flip 0/1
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
  lCount = rCount = 0;
  errF = 0;
  lastErr = 0;
  resetPid();
  startTime = millis();
  lcd.clear();

  // 1. Follow the line until TASK_CM is reached
  while (getDistanceCm() < TASK_CM && millis() - startTime < TASK_MAX_MS) {
    followStep(RUN_SPEED, true);
  }

  // 2. Stop for STOP_MS and show distance and time
  allOff();
  showResult();
  delay(STOP_MS);

  // 3. Continue until both sensors see the black finish bar (finish() shows distance and time)
  resetPid();
  while (true) followStep(BASE_SPEED, true);
}