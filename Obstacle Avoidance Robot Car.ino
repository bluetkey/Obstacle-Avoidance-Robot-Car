// Obstacle-detecting robot car - revised version of Nasta's final project code
// Same pins, IR remote, RGB colors and buzzer patterns as the original.
//
// Changes from the original:
//  1. Buzzer is non-blocking (millis-based). The old buzzSlow() froze the loop for
//     1 s and buzzFast() for 0.2 s, so the car drove without sensing.
//  2. unsigned long for the echo duration. int overflowed on no-echo pulses (~38 ms)
//     into NEGATIVE distances, which slipped past the "distance == 0 || > 400" check
//     and caused phantom stops.
//  3. pulseIn timeout of 25 ms (~4.3 m) instead of the 1 s default.
//  4. 10 us trigger pulse (HC-SR04 spec) instead of 5 us.
//  5. Median of 3 readings; if no valid echo, keep the last valid distance.
//  6. In the 20-50 cm zone, speed scales with distance instead of a fixed slow speed.
//  7. Hysteresis: after stopping, resume only once the obstacle is beyond 25 cm.
//  8. Serial logging of raw/filtered distance, speed and loop time (115200 baud).

#include <IRremote.h>

// Pins (same as original) 
#define IR 12
#define BUZZER 11
#define TRIG A1
#define ECHO A0
#define RED 8
#define GREEN 9
#define BLUE 10
#define MOTOR_IN1 A2
#define MOTOR_IN2 A3
#define MOTOR_IN3 A4
#define MOTOR_IN4 A5
#define MOTOR_ENA 5
#define MOTOR_ENB 6

// ---------- Tunable parameters ----------
const unsigned long ECHO_TIMEOUT_US = 25000; // ~4.3 m; longer = no echo
const int N_SAMPLES   = 3;     // readings per median (more = smoother but slower)
const int PING_GAP_MS = 20;    // pause between pings so old echoes die out
const int STOP_CM     = 20;    // closer than this: stop
const int RESUME_CM   = 25;    // after stopping, move again only beyond this
const int SLOW_CM     = 50;    // between STOP_CM and SLOW_CM: scaled speed
const bool LOGGING    = true;  // Serial Monitor at 115200

int speedFull = 150;
int speedSlow = 90;

bool systemActive = false;
bool stopped = false;
int count = 0;                 // number of logged readings (test stops at 100)
long lastValidCm = 400;        // last good distance (start by assuming clear)

// Non-blocking buzzer state
unsigned long buzzPeriodMs = 0;   // 0 = off
unsigned long lastBuzzToggle = 0;
bool buzzOn = false;

void setup() {
  pinMode(RED, OUTPUT);
  pinMode(GREEN, OUTPUT);
  pinMode(BLUE, OUTPUT);
  setRGB(255, 0, 0);

  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  pinMode(MOTOR_ENA, OUTPUT);
  pinMode(MOTOR_IN3, OUTPUT);
  pinMode(MOTOR_IN4, OUTPUT);
  pinMode(MOTOR_ENB, OUTPUT);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  pinMode(BUZZER, OUTPUT);

  IrReceiver.begin(IR, ENABLE_LED_FEEDBACK);

  Serial.begin(115200);
  if (LOGGING) Serial.println("t_ms,raw_cm,filtered_cm,speed,loop_ms");
}

// One reading in cm, or -1 if no echo within the timeout.
long readDistanceCm() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  unsigned long duration = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return -1;     // timeout = no echo, not an obstacle
  long cm = duration / 58;
  if (cm > 400) return -1;          // beyond sensor's rated range
  return cm;
}

long lastRaw = -1;  // for logging

// Median of the valid readings, or -1 if none were valid.
long medianDistanceCm() {
  long v[N_SAMPLES];
  int n = 0;
  for (int i = 0; i < N_SAMPLES; i++) {
    long d = readDistanceCm();
    if (i == 0) lastRaw = d;
    if (d > 0) v[n++] = d;
    delay(PING_GAP_MS);
  }
  if (n == 0) return -1;
  for (int i = 1; i < n; i++) {      // insertion sort, n is tiny
    long key = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; j--; }
    v[j + 1] = key;
  }
  return v[n / 2];
}

void loop() {
  // IR remote on/off (unchanged)
  if (IrReceiver.decode()) {
    if (IrReceiver.decodedIRData.decodedRawData != 0xFFFFFFFF) {
      if (IrReceiver.decodedIRData.decodedRawData == 0xBF40FF00) {
        systemActive = !systemActive;
      }
    }
    IrReceiver.resume();
  }

  if (!systemActive) {
    setRGB(255, 0, 0);
    motorStop();
    buzzPeriodMs = 0;
    updateBuzzer();
    stopped = false;
    return;
  }

  unsigned long t0 = millis();

  long d = medianDistanceCm();
  if (d > 0) lastValidCm = d;        // no valid echo: keep the last good distance
  d = lastValidCm;

  // Hysteresis: once stopped, stay stopped until clearly beyond STOP_CM
  if (stopped) {
    if (d > RESUME_CM) stopped = false;
  } else {
    if (d < STOP_CM) stopped = true;
  }

  int speed = 0;
  if (stopped) {
    setRGB(255, 0, 0);
    motorStop();
    buzzPeriodMs = 100;              // fast beep
  } else if (d < SLOW_CM) {
    setRGB(255, 255, 0);
    // speed scales linearly from speedSlow at STOP_CM to speedFull at SLOW_CM
    speed = map(d, STOP_CM, SLOW_CM, speedSlow, speedFull);
    speed = constrain(speed, speedSlow, speedFull);
    motorForward(speed);
    buzzPeriodMs = 500;              // slow beep
  } else {
    setRGB(0, 255, 0);
    speed = speedFull;
    motorForward(speed);
    buzzPeriodMs = 0;
  }
  updateBuzzer();

  if (LOGGING) {
    Serial.print(millis()); Serial.print(',');
    Serial.print(lastRaw);  Serial.print(',');
    Serial.print(d);        Serial.print(',');
    Serial.print(speed);    Serial.print(',');
    Serial.println(millis() - t0);

    // Test mode: stop after 100 readings (press reset to start a new run)
    count++;
    if (count >= 100) {
      Serial.println("DONE");
      motorStop();
      buzzPeriodMs = 0;
      updateBuzzer();
      while (true) {}
    }
  }
}

// Motors 
void motorStop() {
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
  analogWrite(MOTOR_ENA, 0);
  digitalWrite(MOTOR_IN3, LOW);
  digitalWrite(MOTOR_IN4, LOW);
  analogWrite(MOTOR_ENB, 0);
}

void motorForward(int speed) {
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, HIGH);
  analogWrite(MOTOR_ENA, speed);
  digitalWrite(MOTOR_IN3, LOW);
  digitalWrite(MOTOR_IN4, HIGH);
  analogWrite(MOTOR_ENB, speed);
}

// RGB 
void setRGB(int r, int g, int b) {
  analogWrite(RED, r);
  analogWrite(GREEN, g);
  analogWrite(BLUE, b);
}

// Non-blocking buzzer 
void updateBuzzer() {
  if (buzzPeriodMs == 0) {
    digitalWrite(BUZZER, LOW);
    buzzOn = false;
    return;
  }
  if (millis() - lastBuzzToggle >= buzzPeriodMs) {
    buzzOn = !buzzOn;
    digitalWrite(BUZZER, buzzOn ? HIGH : LOW);
    lastBuzzToggle = millis();
  }
}
