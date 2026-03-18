/*
 * motors.ino — Grouper Motor Controller
 * =============================================================
 *   Receives serial commands from a Raspberry Pi and drives two DC motors
 *   (arcade drive) plus two mirrored rake servos.
 *
 *   SERIAL COMMANDS (received from Pi over USB):
 *   "A:1500,E:1500,T:1800,R:1500\n"  →  T and R drive motors
 *   "RAKE\n"                         →  quick rake flick
 *   "SRAKE\n"                        →  slow rake flick
 *
 *   HARDWARE:
 *     Adafruit Motor Shield (AFMotor_R4)
 *       M2 = left motor
 *       M3 = right motor (INVERT_RIGHT = true for mirror mounted motors)
 *     Servos (also mirrored)
 *       Pin 10 = left rake servo   (rests at 0°,   flicks to 180°)
 *       Pin  9 = right rake servo  (rests at 180°, flicks to 0°)
 *
 *   SAFETY:
 *     - Failsafe: if no serial data for 500ms (pi somehow died), motors auto-stop
 *     - Deadzone: ignores tiny stick movements near center
 *     - Value clamping: rejects out-of-range serial values (1000-2000)
 *     - Rake ignores repeat triggers while already mid-flick
 */

#include "AFMotor_R4.h"
#include <Servo.h>

// =============================================================================
// RAKE CONFIG
// =============================================================================

const int RAKE_DOWN_POS      = 0;    
const int RAKE_UP_POS        = 180;  
const int RAKE_HOLD_MS       = 250;  
const int SRAKE_HOLD_MS      = 500;  
const int RAKE_RETURN_MS     = 300;  

const int RAKE_LEFT_PIN      = 10;
const int RAKE_RIGHT_PIN     = 9;

// =============================================================================
// MOTOR / DRIVE CONFIG
// =============================================================================

const long BAUD              = 9600;
const int  FAILSAFE_MS       = 500;
const int  DEADZONE          = 30;

const int  JOY_MIN           = 1000;
const int  JOY_MAX           = 2000;

const bool INVERT_RIGHT      = true; // flip right motor direction (mirrored mount)

// =============================================================================
// HARDWARE OBJECTS
// =============================================================================

AF_DCMotor motorL(2);  // left motor on shield slot M2
AF_DCMotor motorR(3);  // right motor on shield slot M3

Servo rakeLeft;        // left rake servo
Servo rakeRight;       // right rake servo (mirrored)

// =============================================================================
// RAKE STATE MACHINE
//
// The rake flick is non-blocking so motors stay responsive during a flick.
// Instead of using delay(), track state and check millis() each loop.
//
// States:  IDLE → UP → HOLDING → DOWN → IDLE
//
//   IDLE    = resting, waiting for a RAKE or SRAKE command
//   UP      = servos just commanded to flick position (runs once)
//   HOLDING = waiting at the top for holdDuration ms
//   DOWN    = servos commanded back to rest, waiting to settle
// =============================================================================

enum RakeState { RAKE_IDLE, RAKE_UP, RAKE_HOLDING, RAKE_DOWN };

RakeState     rakeState    = RAKE_IDLE;
unsigned long rakeTimer    = 0;
int           holdDuration = 0;

// =============================================================================
// SERIAL PARSING GLOBALS
// =============================================================================

int valA = 1500;  // aileron  — unused, right stick
int valE = 1500;  // elevator — unused, right stick
int valT = 1500;  // throttle — forward/backward motor speed
int valR = 1500;  // rudder   — turning

unsigned long lastData = 0;
String buf = "";

// =============================================================================
// SETUP
// =============================================================================

void setup() {
  Serial.begin(BAUD);

  motorL.setSpeed(0);
  motorL.run(RELEASE);
  motorR.setSpeed(0);
  motorR.run(RELEASE);

  rakeLeft.attach(RAKE_LEFT_PIN);
  rakeRight.attach(RAKE_RIGHT_PIN);
  rakeLeft.write(RAKE_DOWN_POS);
  rakeRight.write(RAKE_UP_POS);

  // Blink LED 3 times to show uno is on
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH); delay(100);
    digitalWrite(LED_BUILTIN, LOW);  delay(100);
  }

  Serial.println("CRAB Robotics — READY");
}

// =============================================================================
// RAKE STATE MACHINE — called every loop(), never blocks
// =============================================================================

void updateRake() {
  switch (rakeState) {

    case RAKE_IDLE:
      break;

    case RAKE_UP:
      rakeLeft.write(RAKE_UP_POS);
      rakeRight.write(RAKE_DOWN_POS);
      rakeTimer = millis();
      rakeState = RAKE_HOLDING;
      break;

    case RAKE_HOLDING:
      if (millis() - rakeTimer >= (unsigned long)holdDuration) {
        rakeLeft.write(RAKE_DOWN_POS);
        rakeRight.write(RAKE_UP_POS);
        rakeTimer = millis();
        rakeState = RAKE_DOWN;
      }
      break;

    case RAKE_DOWN:
      if (millis() - rakeTimer >= RAKE_RETURN_MS) {
        rakeState = RAKE_IDLE;
      }
      break;
  }
}

void startRakeFlick(int hold) {
  if (rakeState == RAKE_IDLE) {
    holdDuration = hold;
    rakeState = RAKE_UP;
  }
}

// =============================================================================
// MAIN LOOP
// =============================================================================

void loop() {

  // Read serial from pi til we see \n
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      buf.trim();

      if (buf == "RAKE") {
        startRakeFlick(RAKE_HOLD_MS);
      } else if (buf == "SRAKE") {
        startRakeFlick(SRAKE_HOLD_MS);
      } else {
        parseMessage(buf);
      }

      buf = "";
    } else if (c != '\r' && buf.length() < 40) {
      buf += c;  // ignore \r and cap buffer to prevent overflow
    }
  }

  // Update rake state
  updateRake();

  // Failsafe
  if (millis() - lastData > FAILSAFE_MS) {
    motorL.run(RELEASE);
    motorR.run(RELEASE);
    digitalWrite(LED_BUILTIN, (millis() / 500) % 2);
    return;
  }
  digitalWrite(LED_BUILTIN, HIGH);

  // Arcade Style Driving
  // Convert joystick values (1000-2000) to motor speeds (-255 to +255).
  // Arcade drive: one stick controls both forward/back AND turning.
  //   left motor  = throttle + turn
  //   right motor = throttle - turn
  // This means pushing right makes the left motor go faster → boat turns right.
  int throttle = map(valT, JOY_MIN, JOY_MAX, -255, 255);
  int turn     = map(valR, JOY_MIN, JOY_MAX, -255, 255);

  // Ignore tiny stick movements near center
  if (abs(throttle) < DEADZONE) throttle = 0;
  if (abs(turn) < DEADZONE) turn = 0;

  // Clamp within range
  int leftSpeed  = constrain(throttle + turn, -255, 255);
  int rightSpeed = constrain(throttle - turn, -255, 255);

  // Left Motor
  if (leftSpeed > 0) {
    motorL.run(FORWARD);
    motorL.setSpeed(leftSpeed);
  } else if (leftSpeed < 0) {
    motorL.run(BACKWARD);
    motorL.setSpeed(abs(leftSpeed));
  } else {
    motorL.run(RELEASE);
    motorL.setSpeed(0);
  }

  // Right motor (inverted)
  int rDir = INVERT_RIGHT ? -rightSpeed : rightSpeed;

  if (rDir > 0) {
    motorR.run(FORWARD);
    motorR.setSpeed(abs(rDir));
  } else if (rDir < 0) {
    motorR.run(BACKWARD);
    motorR.setSpeed(abs(rDir));
  } else {
    motorR.run(RELEASE);
    motorR.setSpeed(0);
  }

  // Small delay to avoid flooding the motor shield with commands
  delay(20);
}

// =============================================================================
// PARSE SERIAL MESSAGE
// =============================================================================

void parseMessage(String msg) {
  msg.trim();

  int start = 0;
  while (start < (int)msg.length()) {
    int comma = msg.indexOf(',', start);
    if (comma == -1) comma = msg.length();

    String part = msg.substring(start, comma);
    int colon = part.indexOf(':');

    if (colon > 0) {
      String key = part.substring(0, colon);
      int value  = part.substring(colon + 1).toInt();

      if (value >= 800 && value <= 2200) {
        if      (key == "A") valA = value;
        else if (key == "E") valE = value;
        else if (key == "T") valT = value;
        else if (key == "R") valR = value;
      }
    }
    start = comma + 1;
  }

  // Mark that valid data was received (resets failsafe timer)
  lastData = millis();
}
