// BLUETOOTH CONTROL (Android app) + OBSTACLE DETECTION. No LCD, no line following.
//
// The car is driven from the phone. The ultrasonic sensor slows the car down and then stops it in front of an obstacle
// (only for forward movement: backward and turning still work, so you can drive away from the obstacle).
//
// WIRING
//   HC-05   : VCC -> 5V, GND -> GND, TXD -> D0 (Arduino RX), RXD -> D1 (Arduino TX, not needed by this program)
//             !!! unplug the TXD wire from D0 while uploading, plug it back in afterwards !!!
//   HC-SR04 : VCC -> 5V, GND -> GND, TRIG -> A4, ECHO -> A5
//   Motors  : IN1..IN4 on D11, D2, D12, D3 (ENA / ENB jumpers ON)
//   W output: D13 (onboard LED)      V output: D4 (the LCD is gone, so D4..D9 are free)
//
// APP COMMANDS (9600 baud):
//   F forward, B backward, L left, R right, S stop
//   W1 / W0 = W output on / off,  V1 / V0 = V output on / off
//   (also understood if you ever add them: G I H J diagonals, 0..9 speed, q = 100 %)

// ---------- Pins ----------
const int LEFT_PIN  = 11;   // L298N IN1 (left forward)
const int LEFT_REV  = 2;    // L298N IN2 (left reverse)
const int RIGHT_PIN = 12;   // L298N IN3 (right forward)
const int RIGHT_REV = 3;    // L298N IN4 (right reverse)
const int US_TRIG   = A4;   // ultrasonic TRIG
const int US_ECHO   = A5;   // ultrasonic ECHO
const int W_PIN     = 13;   // controlled by W1 / W0 (onboard LED)
const int V_PIN     = 4;    // controlled by V1 / V0

// ---------- Motor deadband and balance ----------
const int LEFT_MIN  = 38;   // raise if the left motor stalls at low speed
const int RIGHT_MIN = 45;   // raise if the right motor stalls at low speed
const int LEFT_MAX  = 92;   // lower if the left motor pulls right
const int RIGHT_MAX = 88;   // lower if the right motor pulls left

// ---------- Obstacle detection ----------
const float SLOW_CM        = 30.0;   // closer than this: half speed (forward only)
const float OBSTACLE_CM    = 12.0;   // closer than this: stop (forward only)
const float CLEAR_EXTRA_CM = 4.0;    // it must be this much farther before forward works again

// ---------- Bluetooth ----------
const int  START_SPEED = 70;                  // % until the app sends a speed digit
const int  BT_STEP     = 4;                   // speed change per 10 ms (smaller = smoother)
const bool SWAP_LR     = false;               // true if the car turns the wrong way for the L / R buttons of your app
const unsigned long BT_TIMEOUT_MS = 0;        // stop if no command for this long (0 = off). Only use it if your app keeps sending

// ---------- Variables ----------
int leftDuty = 0, rightDuty = 0;
bool blocked = false, slowZone = false;       // obstacle state
int hits = 0;
unsigned long lastUs = 0;

// ================= Motors =================
// Maps 1..100% into each motor's working range (MIN..MAX). Negative = reverse.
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

// 5 ms software PWM period (50 us per 1%): called on every pass of loop()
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

// ================= Ultrasonic HC-SR04 =================
// Distance in cm, or 99 when nothing is closer than about 40 cm
float readUltrasonicCm() {
  digitalWrite(US_TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG, LOW);
  unsigned long us = pulseIn(US_ECHO, HIGH, 2500UL);   // short time-out: the loop is held for 2.5 ms at most
  if (us == 0) return 99.0;
  return us * 0.01715;                                  // microseconds -> cm (there and back)
}

// Reads the sensor every 60 ms. slowZone = something within SLOW_CM.
// blocked = something within OBSTACLE_CM in 2 readings in a row, until it is OBSTACLE_CM + CLEAR_EXTRA_CM away.
void updateObstacle() {
  if (millis() - lastUs < 60) return;
  lastUs = millis();
  float d = readUltrasonicCm();
  slowZone = (d < SLOW_CM);
  if (!blocked) {
    if (d < OBSTACLE_CM) {
      hits++;
      if (hits >= 2) blocked = true;
    } else {
      hits = 0;
    }
  } else if (d > OBSTACLE_CM + CLEAR_EXTRA_CM) {
    blocked = false;
    hits = 0;
  }
}

// ================= Commands =================
bool isMoveCmd(char c) {
  return c == 'F' || c == 'B' || c == 'L' || c == 'R' ||
         c == 'G' || c == 'I' || c == 'H' || c == 'J';
}

char mapCmd(char c) {                          // swap left and right if SWAP_LR is true
  if (!SWAP_LR) return c;
  switch (c) {
    case 'L': return 'R';
    case 'R': return 'L';
    case 'G': return 'I';
    case 'I': return 'G';
    case 'H': return 'J';
    case 'J': return 'H';
  }
  return c;
}

void btTargets(char cmd, int speed, int &tL, int &tR) {
  int s = speed;
  int h = speed / 2;
  switch (cmd) {
    case 'F': tL =  s; tR =  s; break;
    case 'B': tL = -s; tR = -s; break;
    case 'L': tL = -s; tR =  s; break;         // spin left on the spot
    case 'R': tL =  s; tR = -s; break;         // spin right on the spot
    case 'G': tL =  h; tR =  s; break;         // forward and left
    case 'I': tL =  s; tR =  h; break;         // forward and right
    case 'H': tL = -h; tR = -s; break;         // back and left
    case 'J': tL = -s; tR = -h; break;         // back and right
    default:  tL = 0;  tR = 0;  break;         // S or anything else = stop
  }
}

int stepToward(int cur, int target, int step) {   // smooth speed changes
  if (cur < target) return min(cur + step, target);
  if (cur > target) return max(cur - step, target);
  return cur;
}

// ================= Setup =================
void setup() {
  Serial.begin(9600);                          // HC-05 (data mode runs at 9600 baud)
  pinMode(LEFT_PIN, OUTPUT);
  pinMode(LEFT_REV, OUTPUT);
  pinMode(RIGHT_PIN, OUTPUT);
  pinMode(RIGHT_REV, OUTPUT);
  pinMode(US_TRIG, OUTPUT);
  pinMode(US_ECHO, INPUT);
  pinMode(W_PIN, OUTPUT);
  pinMode(V_PIN, OUTPUT);
  digitalWrite(US_TRIG, LOW);
  digitalWrite(W_PIN, LOW);
  digitalWrite(V_PIN, LOW);
  allOff();
}

// ================= Main loop =================
void loop() {
  static char cmd = 'S';                       // last move command
  static int speed = START_SPEED;              // % set by the app
  static int curL = 0, curR = 0;               // speed the motors have right now (smoothed)
  static unsigned long lastRamp = 0, lastRx = 0;
  static char prev = 0;                        // previous byte, to pair W / V with their 0 or 1

  // 1. Read the commands from the phone
  while (Serial.available()) {
    char c = Serial.read();
    lastRx = millis();

    if ((prev == 'W' || prev == 'V') && (c == '0' || c == '1')) {
      digitalWrite(prev == 'W' ? W_PIN : V_PIN, c == '1' ? HIGH : LOW);   // W1/W0, V1/V0
      prev = 0;
      continue;
    }
    prev = c;

    if (isMoveCmd(c)) cmd = mapCmd(c);
    else if (c == 'S') cmd = 'S';
    else if (c >= '0' && c <= '9') speed = 30 + (c - '0') * 70 / 9;
    else if (c == 'q') speed = 100;
  }
  if (BT_TIMEOUT_MS > 0 && cmd != 'S' && millis() - lastRx > BT_TIMEOUT_MS) cmd = 'S';   // connection lost: stop

  // 2. Obstacle: slow down, then stop (forward movement only)
  updateObstacle();
  bool forward = (cmd == 'F' || cmd == 'G' || cmd == 'I');
  int sp = speed;
  if (forward && slowZone) sp = speed / 2;
  int tL, tR;
  btTargets(cmd, sp, tL, tR);
  if (forward && blocked) {
    tL = 0;
    tR = 0;
  }

  // 3. Change the motor speed a little every 10 ms (smooth start and stop)
  if (millis() - lastRamp >= 10) {
    lastRamp = millis();
    curL = stepToward(curL, tL, BT_STEP);
    curR = stepToward(curR, tR, BT_STEP);
    setMotors(curL, curR);
  }
  updateMotors();
}
