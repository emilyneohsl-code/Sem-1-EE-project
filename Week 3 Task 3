
#include <LiquidCrystal.h>

// ---------- LCD Keypad Shield ----------
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int BUTTON_PIN = A0;

// ---------- Motor Pins ----------
const int LEFT_PIN  = 3;
const int LEFT_REV  = 12;
const int RIGHT_PIN = 2;
const int RIGHT_REV = 11;

// ---------- Ultrasonic Sensor ----------
const int TRIG_PIN = A2;
const int ECHO_PIN = A3;

// ---------- Settings ----------
const int OBSTACLE_DISTANCE = 15;
const int CLEAR_DISTANCE = 18;

const unsigned long SENSOR_INTERVAL = 80;

bool started = false;
bool obstacleStop = false;

unsigned long lastSensorCheck = 0;

int closeCount = 0;
int clearCount = 0;

// ---------- Motor Control ----------
void stopMotors() {
  digitalWrite(LEFT_PIN, LOW);
  digitalWrite(LEFT_REV, LOW);

  digitalWrite(RIGHT_PIN, LOW);
  digitalWrite(RIGHT_REV, LOW);
}

void moveForward() {
  digitalWrite(LEFT_PIN, HIGH);
  digitalWrite(LEFT_REV, LOW);

  digitalWrite(RIGHT_PIN, HIGH);
  digitalWrite(RIGHT_REV, LOW);
}

// ---------- SELECT Button ----------
bool selectPressed() {
  int value = analogRead(BUTTON_PIN);

  // Typical LCD keypad shield SELECT range
  return (value > 600 && value < 850);
}

// ---------- Ultrasonic Measurement ----------
int getDistance() {

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
      pulseIn(ECHO_PIN, HIGH, 25000);

  // Missing echo = unknown distance
  if (duration == 0) {
    return -1;
  }

  return duration * 0.0343 / 2;
}

// ---------- LCD Display ----------
void displayStatus(const char* line1, const char* line2) {

  lcd.setCursor(0, 0);
  lcd.print("                ");
  lcd.setCursor(0, 0);
  lcd.print(line1);

  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

// ---------- Setup ----------
void setup() {

  pinMode(LEFT_PIN, OUTPUT);
  pinMode(LEFT_REV, OUTPUT);

  pinMode(RIGHT_PIN, OUTPUT);
  pinMode(RIGHT_REV, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  stopMotors();

  lcd.begin(16, 2);

  displayStatus("OBSTACLE CAR", "PRESS SELECT");
}

// ---------- Main Loop ----------
void loop() {

  // WAIT FOR SELECT
  if (!started) {

    stopMotors();

    if (selectPressed()) {

      delay(50);

      if (selectPressed()) {
        started = true;

        closeCount = 0;
        clearCount = 0;
        obstacleStop = false;

        displayStatus("CAR STARTED", "CHECKING...");
        delay(500);
      }
    }

    return;
  }

  // CHECK SENSOR PERIODICALLY
  if (millis() - lastSensorCheck >= SENSOR_INTERVAL) {

    lastSensorCheck = millis();

    int distance = getDistance();

    // NO ECHO: FAIL-SAFE STOP
    if (distance < 0) {

      obstacleStop = true;
      closeCount = 0;
      clearCount = 0;

      stopMotors();

      displayStatus("SENSOR ERROR", "CAR STOPPED");

      return;
    }

    // OBSTACLE DETECTION
    if (distance <= OBSTACLE_DISTANCE) {

      closeCount++;
      clearCount = 0;

      if (closeCount >= 2) {
        obstacleStop = true;
      }
    }

    // CLEAR PATH DETECTION
    else if (distance > CLEAR_DISTANCE) {

      closeCount = 0;

      if (obstacleStop) {
        clearCount++;

        if (clearCount >= 3) {
          obstacleStop = false;
          clearCount = 0;
        }
      }
    }

    else {
      closeCount = 0;
      clearCount = 0;
    }

    // MOTOR RESPONSE
    if (obstacleStop) {

      stopMotors();

      displayStatus("OBSTACLE STOP",
                    "DISTANCE <=15CM");

    }
    else {

      moveForward();

      char line2[17];
      snprintf(line2, sizeof(line2),
               "Distance: %dcm", distance);

      displayStatus("MOVING FORWARD", line2);
    }
  }
}
