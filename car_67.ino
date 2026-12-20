#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Pins ----------
const int LEFT_PIN  = 11;   // L298N IN1 (left forward)
const int LEFT_REV  = 2;    // L298N IN2 (left reverse)
const int RIGHT_PIN = 12;   // L298N IN3 (right forward)
const int RIGHT_REV = 3;    // L298N IN4 (right reverse)
const int IR_LEFT   = A1;
const int IR_RIGHT  = A2;
const int BLACK     = LOW;  // module output on black
const int ENC_L     = A4;
const int ENC_R     = A5;

// ---------- Wheel sensor thresholds ----------
int highT = 600, lowT = 400;

// ---------- Speeds (0-100 %) ----------
const int BASE_SPEED = 100;    // straight driving
const int PUSH_SPEED = 100;    // wheel going forward during a correction
const int PULL_SPEED = 20;    // wheel going backward during a correction
const int LEFT_GAIN  = 100;    // lower the side that is too strong
const int RIGHT_GAIN = 90;
const unsigned long TURN_EXTRA_MS = 1800;   // keep turning this long after the sensor sees white

// ---------- Finish bar ----------
const unsigned long FINISH_MS = 20;   // both sensors black this long = finish

// ---------- Distance ----------
const float PULSES_PER_REV    = 20.0;
const float WHEEL_DIAMETER_CM = 6.6;

long lCount = 0, rCount = 0;
bool lState = false, rState = false;
int leftDuty = 0, rightDuty = 0;

// Each wheel counts only while it is driving forward; reversing adds nothing
void pollEncoders() {
  int a = analogRead(ENC_L);
  if (!lState && a > highT) {
    lState = true;
    if (leftDuty > 0) lCount++;
  } else if (lState && a < lowT) {
    lState = false;
  }

  int b = analogRead(ENC_R);
  if (!rState && b > highT) {
    rState = true;
    if (rightDuty > 0) rCount++;
  } else if (rState && b < lowT) {
    rState = false;
  }
}

const float DIST_SCALE = 5.0;   // real distance / LCD distance

float getDistanceCm() {
  float avgPulses = (lCount + rCount) / 2.0;
  return (avgPulses / PULSES_PER_REV) * PI * WHEEL_DIAMETER_CM * DIST_SCALE;
}

bool seesBlack(int pin) {
  return digitalRead(pin) == BLACK;
}

// Negative = reverse
void setMotors(int left, int right) {
  leftDuty  = constrain(left  * LEFT_GAIN  / 100, -100, 100);
  rightDuty = constrain(right * RIGHT_GAIN / 100, -100, 100);
}

// Software PWM: call every pass of the loop (5 ms cycle)
void updateMotors() {
  unsigned long t = micros() % 5000UL;
  digitalWrite(LEFT_PIN,  leftDuty  > 0 && t < 50UL * leftDuty);
  digitalWrite(LEFT_REV,  leftDuty  < 0 && t < 50UL * (-leftDuty));
  digitalWrite(RIGHT_PIN, rightDuty > 0 && t < 50UL * rightDuty);
  digitalWrite(RIGHT_REV, rightDuty < 0 && t < 50UL * (-rightDuty));
}

void allOff() {
  setMotors(0, 0);
  digitalWrite(LEFT_PIN, LOW);
  digitalWrite(LEFT_REV, LOW);
  digitalWrite(RIGHT_PIN, LOW);
  digitalWrite(RIGHT_REV, LOW);
}

void showResult(const char *distLabel, const char *timeLabel, unsigned long ms) {
  lcd.setCursor(0, 0);
  lcd.print(distLabel);
  lcd.print(getDistanceCm(), 1);
  lcd.print(" cm     ");
  lcd.setCursor(0, 1);
  lcd.print(timeLabel);
  lcd.print(ms / 1000.0, 1);
  lcd.print(" s      ");
}

void setup() {
  lcd.begin(16, 2);
  ADCSRA = (ADCSRA & 0xF8) | 0x04;   // faster analogRead (about 6x)
  pinMode(LEFT_PIN, OUTPUT);
  pinMode(LEFT_REV, OUTPUT);
  pinMode(RIGHT_PIN, OUTPUT);
  pinMode(RIGHT_REV, OUTPUT);
  pinMode(IR_LEFT, INPUT);
  pinMode(IR_RIGHT, INPUT);
  allOff();

  lcd.setCursor(0, 0);
  lcd.print("Press SELECT    ");
  lcd.setCursor(0, 1);
  lcd.print("to start        ");

  while (true) {
    int btn = analogRead(A0);
    if (btn > 600 && btn < 850) break;
    delay(150);
  }

  lCount = rCount = 0;
  lState = rState = false;
  lcd.clear();

  unsigned long startTime = millis();
  unsigned long lastDraw = 0;
  unsigned long finishSince = 0;   // 0 = finish bar not currently seen
  unsigned long turnEnd = 0;       // the turn keeps going until this time
  int turnDir = 0;                 // -1 = left, +1 = right

  while (true) {
    pollEncoders();

    if (millis() - lastDraw >= 1000) {
      showResult("Dist: ", "Time: ", millis() - startTime);
      lastDraw = millis();
    }

    bool l = seesBlack(IR_LEFT);
    bool r = seesBlack(IR_RIGHT);

    if (l && r) {                            // both black: finish bar
      if (finishSince == 0) finishSince = millis();
      if (millis() - finishSince >= FINISH_MS) break;
    } else {
      finishSince = 0;

      if (l) {                               // line on the left: remember, restart the timer
        turnDir = -1;
        turnEnd = millis() + TURN_EXTRA_MS;
      } else if (r) {                        // line on the right
        turnDir = 1;
        turnEnd = millis() + TURN_EXTRA_MS;
      }

      if (millis() < turnEnd) {              // still within the turn: keep spinning
        if (turnDir < 0) setMotors(-PULL_SPEED, PUSH_SPEED);
        else             setMotors(PUSH_SPEED, -PULL_SPEED);
      } else {                               // no turn needed: straight
        setMotors(BASE_SPEED, BASE_SPEED);
      }
    }

    updateMotors();
  }                                          // end of while (true)

  allOff();
  unsigned long finishMs = finishSince - startTime;
  showResult("Total: ", "Time: ", finishMs);
}

void loop() {
}