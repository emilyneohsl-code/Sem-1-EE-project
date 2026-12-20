// TASK 1 (group 5, odd) - no ramp:
//   press SELECT -> follow the line -> stop at 50 cm -> wait 2 s (shows distance and time)
//   -> continue -> stop at the black finish bar (shows distance and time)
// Steering: USE_SHARP_TURNS = true  -> sharp-turn logic (a sensor on the line makes the car spin toward it)
//           USE_SHARP_TURNS = false -> your PID with the integral for the 90 degree corner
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
const int LEFT_MAX  = 92;   // lower if the left motor is stronger and pulls right
const int RIGHT_MAX = 88;   // lower if the right motor is stronger and pulls left

// ---------- Steering mode ----------
const bool USE_SHARP_TURNS = true;   // true = sharp turns, false = PID
const int  SHARP_SPEED     = 55;     // % of both wheels while spinning (the example used 140/255 = 55%); raise if it does not turn enough

// ---------- Speeds (%) ----------
const int RUN_SPEED  = 40;   // speed until the 50 cm (lower it if the car overshoots the stop)
const int BASE_SPEED = 40;   // speed after the stop (raise in steps of 5 once it follows cleanly)

// ---------- Task settings ----------
const float TASK_CM = 50.0;                  // group 5 (odd): 50 cm, counted from the start
const unsigned long STOP_MS = 2000;          // group 5 (odd): 2 s
const unsigned long TASK_MAX_MS = 8000;      // safety: stop after this long even if the wheel counter never reaches 50 cm
const unsigned long FINISH_MS = 50;          // both sensors black this long = finish bar
const unsigned long FINISH_IGNORE_MS = 1500; // ignore the finish bar for this long after SELECT (the car starts on the track)

// ---------- PID (used when USE_SHARP_TURNS = false) ----------
float Kp = 40.0;                // steering strength (try 30..60)
float Kd = 0.5;                 // damping on wobbling (try 0.3..1.5)
const float ERR_RISE  = 0.95;   // how fast the error grows when a sensor sees the line (0..1)
const float ERR_DECAY = 0.98;   // how slowly the error fades after the line is lost (0..1)
const int   MIN_WHEEL = -60;    // lowest wheel speed (%), negative = inner wheel reverses (push-pull) on sharp turns
                                // set to 0 if reversing makes it jittery

// ---------- Integral = handles the 90 degree corner (PID mode) ----------
// The integral grows ONLY while the error keeps pointing to the same side (one sensor stays black,
// or the line stays lost on that side). On curves the side keeps flipping, so it resets and does nothing.
// At a 90 degree corner it builds up, the steering gets stronger and stronger, and the inner wheel reverses.
float Ki = 200.0;                    // corner strength: raise (200) if it turns too late, lower (100) if it turns too hard
const float INTEG_MAX   = 0.5;       // max build-up in seconds (limits the extra steering to Ki * INTEG_MAX)
const float INTEG_DECAY = 0.5;       // how fast it fades when both sensors are white (per 10 ms)
const float SLOW_SUSTAIN = 0.4;      // slow down by up to 40% while the integral is full (0 = never slow down)

// ---------- Distance ----------
const float PULSES_PER_REV    = 20.0;
const float WHEEL_DIAMETER_CM = 6.6;
const float DIST_SCALE        = 0.88;   // real distance / LCD distance (calibrate again if you change USE_SHARP_TURNS)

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

// Sharp turns: one side backward, the other side forward = the car spins on the spot
void turnLeftSharp() {
  setMotors(-SHARP_SPEED, SHARP_SPEED);        // left side backward, right side forward
}

void turnRightSharp() {
  setMotors(SHARP_SPEED, -SHARP_SPEED);        // left side forward, right side backward
}

// ================= Distance =================
// In sharp-turn mode only the straight driving counts (both wheels forward),
// so spinning on the spot does not add fake distance.
void pollEncoders() {
  bool straight = leftDuty > 0 && rightDuty > 0;
  bool allowed  = !USE_SHARP_TURNS || straight;

  bool a = digitalRead(ENC_L);
  if (a != lLevel) {
    lLevel = a;
    if (a && leftDuty > 0 && allowed) lCount++;
  }
  bool b = digitalRead(ENC_R);
  if (b != rLevel) {
    rLevel = b;
    if (b && rightDuty > 0 && allowed) rCount++;
  }
}

float getDistanceCm() {
  float avgPulses = (lCount + rCount) / 2.0;
  return (avgPulses / PULSES_PER_REV) * PI * WHEEL_DIAMETER_CM * DIST_SCALE;
}

// ================= Steering: sharp turns =================
// Left sensor on the line -> spin left. Right sensor on the line -> spin right. Both white -> straight.
// Both black = finish bar, handled in followStep().
void sharpStep(int base) {
  bool l = seesBlack(IR_LEFT);
  bool r = seesBlack(IR_RIGHT);

  if (l && !r)      turnLeftSharp();
  else if (r && !l) turnRightSharp();
  else              setMotors(base, base);
}

// ================= Steering: PID =================
void pidStep(int base) {
  float dt = (micros() - lastPid) / 1000000.0;
  if (dt < 0.01) return;                       // run every 10 ms
  lastPid = micros();

  int raw = (int)seesBlack(IR_RIGHT) - (int)seesBlack(IR_LEFT);   // -1, 0 or +1

  if (raw != 0) errF = (1.0 - ERR_RISE) * errF + ERR_RISE * raw;
  else errF = ERR_DECAY * errF;

  // Integral: builds up only while the error stays on the same side
  if (raw != 0) {
    if ((integ > 0 && raw < 0) || (integ < 0 && raw > 0)) integ = 0;   // side flipped = normal curve/wobble, forget it
    integ += raw * dt;
  } else {
    integ *= INTEG_DECAY;                       // both white: fade slowly (keeps turning until the line is found)
  }
  integ = constrain(integ, -INTEG_MAX, INTEG_MAX);

  float P = errF;
  float D = (errF - lastErr) / dt;
  lastErr = errF;

  float steer = Kp * P + Ki * integ + Kd * D;

  // Slow down only when the integral has built up (= a real 90 degree corner, never on normal curves)
  float slow = 1.0 - SLOW_SUSTAIN * (fabs(integ) / INTEG_MAX);
  float b = base * slow;

  // If one wheel hits 100%, move the clipped amount to the other wheel so the
  // turn keeps its full strength at any base speed.
  float l = b + steer;
  float r = b - steer;
  if (l > 100) { r -= (l - 100); l = 100; }
  if (r > 100) { l -= (r - 100); r = 100; }

  int lsp = constrain((int)l, MIN_WHEEL, 100);
  int rsp = constrain((int)r, MIN_WHEEL, 100);
  setMotors(lsp, rsp);
}

void steerStep(int base) {
  if (USE_SHARP_TURNS) sharpStep(base);
  else pidStep(base);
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
  steerStep(base);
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

// Does NOT clear errF / lastErr / integ, so the car keeps its steering memory
// across the 2 s stop. Those are cleared once, right after SELECT.
void resetPid() {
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
  integ = 0;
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
