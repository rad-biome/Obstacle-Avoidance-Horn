#include <Adafruit_MotorShield.h>
#include <Servo.h>
#include <NewPing.h>

// --------------------------------------------------
// Pins
// --------------------------------------------------
#define TRIG_FRONT 2
#define ECHO_FRONT 3
#define TRIG_LEFT  4
#define ECHO_LEFT  5 
#define TRIG_RIGHT A0
#define ECHO_RIGHT A1
#define SERVO_PIN 9
#define TAILLIGHT_PIN_L 6
#define TAILLIGHT_PIN_R 7

// --------------------------------------------------
// Distance / speed tuning
// --------------------------------------------------
constexpr int CLEAR_DISTANCE_CM    = 105;
constexpr int OBSTACLE_DISTANCE_CM = 40;
constexpr int STUCK_DISTANCE_CM = 15;

constexpr int CAR_SPEED_SLOW = 150;
constexpr int CAR_SPEED_FAST = 235;   // slightly reduced for stability
constexpr int TURN_SPEED     = 180;   // reduced from 255 for control
constexpr int REVERSE_TIME_MS = 550;
constexpr int TURN_TIME_MS = 180;

// --------------------------------------------------
// Sensor ping tuning
// --------------------------------------------------
unsigned long lastFrontPing = 0;
unsigned long lastSidePing  = 0;

int front = 100;
int left  = 100;
int right = 100;

// --------------------------------------------------
// Horn
// --------------------------------------------------
const int HORN = 8;

// Note frequencies (Hz)
#define NOTE_C4  262
#define NOTE_D4  294
#define NOTE_E4  330
#define NOTE_F4  349
#define NOTE_G4  392
#define NOTE_A4  440
#define NOTE_B4  494
#define REST      0

// Melody notes for "La Cucaracha"
int melody[] = {
  NOTE_C4, NOTE_C4, NOTE_C4, NOTE_F4, NOTE_A4,
  NOTE_C4, NOTE_C4, NOTE_C4, NOTE_F4, NOTE_A4,
  NOTE_F4, NOTE_F4, NOTE_E4, NOTE_E4, NOTE_D4, NOTE_D4, NOTE_C4
};

// Note durations (4 = quarter note, 8 = eighth note, etc.)
int durations[] = {
  8, 8, 8, 4, 4,
  8, 8, 8, 4, 4,
  8, 8, 8, 8, 8, 8, 4
};

// Total number of notes in the melody array
constexpr int SONG_LEN = 17;

// booleans and trackers for advancing to each next note in the song
bool songPlaying = false;
bool songNoteActive = false;
int songIndex = 0;
unsigned long songNextChange = 0;
unsigned long songNoteDuration = 0;

// Remembers whether we were driving fast
// during the previous loop iteration
static bool wasFastDriving = false;

// True only while robot is currently using
// CAR_SPEED_FAST
bool fastDriving = false;

// --------------------------------------------------
// Battery sense / low-battery flashing
// --------------------------------------------------
constexpr int BATTERY_PIN = A2;          // voltage divider output to analog pin
constexpr float LOW_BATTERY_VOLTS = 2.0; // adjust for our pack
constexpr float ADC_REF_VOLTS = 5.0;     // Arduino UNO/Nano default
constexpr float DIVIDER_RATIO = 2.0;     // set to match our resistor divider

unsigned long lastBatteryBlink = 0;
bool batteryBlinkState = false;
bool batteryLow = false;

//---------------------------------------------------
// Flag spin
//---------------------------------------------------
constexpr int FLAG_MIN = 60;
constexpr int FLAG_MAX = 120;
constexpr int FLAG_STEP = 1;
constexpr unsigned long FLAG_STEP_MS = 25;

int flagAngle = FLAG_MIN;
int flagDir = 1;
unsigned long lastFlagStep = 0;
// --------------------------------------------------
// Hardware objects
// --------------------------------------------------
Servo myServo;
Adafruit_MotorShield myMotorShield = Adafruit_MotorShield();

Adafruit_DCMotor *Motor_A = myMotorShield.getMotor(1);
Adafruit_DCMotor *Motor_B = myMotorShield.getMotor(2);
Adafruit_DCMotor *Motor_C = myMotorShield.getMotor(3);
Adafruit_DCMotor *Motor_D = myMotorShield.getMotor(4);

NewPing sonarFront(TRIG_FRONT, ECHO_FRONT, 200);
NewPing sonarLeft(TRIG_LEFT, ECHO_LEFT, 200);
NewPing sonarRight(TRIG_RIGHT, ECHO_RIGHT, 200);

//---------------------------------------------------
//State machine
//---------------------------------------------------
 enum State{
  STATE_FORWARD,
  STATE_TURNING,
  STATE_REVERSING
};

State currentState = STATE_FORWARD;
unsigned long stateStartTime = 0;
bool turnLeft = true;

// --------------------------------------------------
// Function declarations
// --------------------------------------------------
void set_speed(int speed);
void go_forward(int speed);
void go_backward(int speed);
void turn_right(int speed);
void turn_left(int speed);
void stopMotors();
void setTaillights(bool on);
void updateSensors();
void updateBatteryStatus();
void updateFlag();

// --------------------------------------------------
// Setup
// --------------------------------------------------
void setup() {
  Serial.begin(9600);

  pinMode(TAILLIGHT_PIN_L, OUTPUT);
  pinMode(TAILLIGHT_PIN_R, OUTPUT);
  pinMode(HORN, OUTPUT);

  myServo.attach(SERVO_PIN);

  myMotorShield.begin();
  stopMotors();
}

// --------------------------------------------------
// Main loop
// --------------------------------------------------
void loop() {

  // Read distance sensors and update decorative flag logic
  updateSensors();
  updateFlag();

  // Current time used for non-blocking timing
  unsigned long now = millis();

  // Remembers the last hard turn direction
  // true  = left
  // false = right
  static bool lastAvoidTurnLeft = true;

  // Tracks whether we already made at least one hard avoid turn
  static bool haveLastAvoidTurn = false;

  // Counts how many times the robot rapidly flips
  // left -> right -> left -> right...
  static int stuckFlipCount = 0;

  // Time of the last hard avoid turn
  static unsigned long lastAvoidTurnTime = 0;

  // Locks the current hard turn direction so the robot
  // keeps turning until the obstacle clears
  static bool turnLocked = false;

  // Maximum allowed time between flip turns
  // Lower number = must flip faster to count as "stuck"
  const unsigned long QUICK_FLIP_WINDOW_MS = 1200;

  // Small pause before and after reverse
  const unsigned long STOP_PAUSE_MS = 250;
  
  //reset fast driving
  fastDriving = false;

  switch (currentState) {

    case STATE_FORWARD:

      // If front is mostly clear again,
      // forget the old stuck pattern
      if (front >= 40) {
        stuckFlipCount = 0;
        haveLastAvoidTurn = false;
        turnLocked = false;
      }

      // HARD FRONT OBSTACLE AVOIDANCE
      if (front < 40) {

        // Pick a hard turn direction once,
        // then keep that same direction until clear
        if (!turnLocked) {

          // Turn toward the side with more space
          bool thisTurnLeft = (left > right);

          // If we already made a previous avoid turn,
          // check whether we flipped direction
          if (haveLastAvoidTurn) {

            // Too much time passed -> not considered stuck anymore
            if (now - lastAvoidTurnTime > QUICK_FLIP_WINDOW_MS) {
              stuckFlipCount = 0;
            }

            // Count only alternating directions
            // Example:
            // left -> right -> left -> right
            if (thisTurnLeft != lastAvoidTurnLeft) {
              stuckFlipCount++;
            }
          }

          // Save latest turn info
          lastAvoidTurnLeft = thisTurnLeft;
          haveLastAvoidTurn = true;
          lastAvoidTurnTime = now;

          // Lock this direction so we do not jitter
          turnLeft = thisTurnLeft;
          turnLocked = true;
        }

        // If we bounced back and forth too many times,
        // stop trying and back out
        if (stuckFlipCount >= 3) {

          // Reset stuck tracking
          stuckFlipCount = 0;
          turnLocked = false;

          // Enter reverse behavior
          currentState = STATE_REVERSING;
          stateStartTime = now;
        }
        else {

          // Cleanly change into turning mode
          stopMotors();

          currentState = STATE_TURNING;
          stateStartTime = now;
        }
      }

      // SOFT SIDE AVOIDANCE
      else if (left < 15 || right < 15) {

        int sideDiff = left - right;

        // Similar wall distance on both sides
        if (abs(sideDiff) < 10) {
          go_forward(CAR_SPEED_SLOW);
        }

        // More room on left side
        else if (sideDiff > 0) {
          turn_left(CAR_SPEED_SLOW);
          delay(25);
        }

        // More room on right side
        else {
          turn_right(CAR_SPEED_SLOW);
          delay(25);
        }
      }

      // NORMAL DRIVING
      else {

        // Clear old stuck info
        stuckFlipCount = 0;
        haveLastAvoidTurn = false;
        turnLocked = false;

        // Slow forward if somewhat close to objects
        if (front < CLEAR_DISTANCE_CM) {
          go_forward(CAR_SPEED_SLOW);
        }

        // Fast forward if very open
        else {
          go_forward(CAR_SPEED_FAST);
          fastDriving = true;
        }
      }

      break;

    case STATE_REVERSING:

      // STOP before reversing
      if (now - stateStartTime < STOP_PAUSE_MS) {
        stopMotors();
      }

      // REVERSE
      else if (
        now - stateStartTime <
        STOP_PAUSE_MS + REVERSE_TIME_MS
      ) {
        go_backward(CAR_SPEED_SLOW);
      }

      // STOP after reversing
      else if (
        now - stateStartTime <
        STOP_PAUSE_MS + REVERSE_TIME_MS + STOP_PAUSE_MS
      ) {
        stopMotors();
      }

      // Finished reverse sequence
      else {
        stuckFlipCount = 0;
        haveLastAvoidTurn = false;
        turnLocked = false;

        currentState = STATE_FORWARD;
        stateStartTime = now;
      }

      break;

    case STATE_TURNING:

      // Keep turning in the locked direction
      // until the front is clear
      if (turnLeft) {
        turn_left(TURN_SPEED);
      }
      else {
        turn_right(TURN_SPEED);
      }

      // Once the obstacle is gone,
      // release the lock and go back to forward motion
      if (front >= 40) {
        turnLocked = false;
        currentState = STATE_FORWARD;
      }

      break;
  }

    if (fastDriving && !wasFastDriving && !songPlaying) {
      startSong();
    }

    // Save current fast-driving state
   // for next loop iteration
    wasFastDriving = fastDriving;

// Continue non-blocking song playback & normal updates
  updateSong();
  updateBatteryStatus();
  updateTaillights();

}

// --------------------------------------------------
// Motor helpers
// --------------------------------------------------
void set_speed(int speed) {
  Motor_A->setSpeed(speed);
  Motor_B->setSpeed(speed);
  Motor_C->setSpeed(speed);
  Motor_D->setSpeed(speed);
}

void setTaillights(bool on) {
  digitalWrite(TAILLIGHT_PIN_L, on ? HIGH : LOW);
  digitalWrite(TAILLIGHT_PIN_R, on ? HIGH : LOW);
}

void go_forward(int speed) {
  set_speed(speed);
  Motor_A->run(BACKWARD);
  Motor_B->run(FORWARD);
  Motor_C->run(BACKWARD);
  Motor_D->run(FORWARD);
}

void go_backward(int speed) {
  set_speed(speed);

  Motor_A->run(FORWARD);
  Motor_B->run(BACKWARD);
  Motor_C->run(FORWARD);
  Motor_D->run(BACKWARD);
}

void turn_right(int speed) {
  set_speed(speed);
  Motor_A->run(FORWARD);
  Motor_B->run(FORWARD);
  Motor_C->run(FORWARD);
  Motor_D->run(FORWARD);
}

void turn_left(int speed) {
  set_speed(speed);
  Motor_A->run(BACKWARD);
  Motor_B->run(BACKWARD);
  Motor_C->run(BACKWARD);
  Motor_D->run(BACKWARD);
}

void stopMotors() {
  set_speed(0);
  Motor_A->run(RELEASE);
  Motor_B->run(RELEASE);
  Motor_C->run(RELEASE);
  Motor_D->run(RELEASE);
}

// --------------------------------------------------
// Sensor updates. Every 40 ms for front, every 60 for sides
// --------------------------------------------------
void updateSensors() {
  unsigned long now = millis();

  // Front sensor every 40 ms
  if (now - lastFrontPing >= 40) {
    int d = sonarFront.ping_cm();
    if (d == 0) d = 200;

    // smoothing
    front = 0.7 * front + 0.3 * d;
    lastFrontPing = now;
  }

  // Side sensors every 60 ms
  if (now - lastSidePing >= 60) {
    left  = sonarLeft.ping_cm();
    right = sonarRight.ping_cm();

    if (left == 0) left = 200;
    if (right == 0) right = 200;

    lastSidePing = now;
  }
  //debug
  Serial.print("front=");
  Serial.print(front);
  Serial.print(" left=");
  Serial.print(left);
  Serial.print(" right=");
  Serial.println(right);
}

//--------------------------------------------------
// Read battery power, flash taillights for low
//--------------------------------------------------
float readBatteryVolts() {
  int raw = analogRead(BATTERY_PIN);
  float voltsAtPin = (raw * ADC_REF_VOLTS) / 1023.0;
  return voltsAtPin * DIVIDER_RATIO;
}

void updateBatteryStatus() {
  static unsigned long lastBatteryRead = 0;
  unsigned long now = millis();

  if (now - lastBatteryRead >= 1000) {
    float batteryVolts = readBatteryVolts();
    batteryLow = (batteryVolts > 0.1 && batteryVolts < LOW_BATTERY_VOLTS);
    lastBatteryRead = now;
  }

  if (currentState == STATE_REVERSING) {
    batteryBlinkState = false;
    return;
  }

  if (batteryLow && now - lastBatteryBlink >= 250) {
    batteryBlinkState = !batteryBlinkState;
    lastBatteryBlink = now;
  }
}

//-------------------------------------------------
// Horn song state machine
//------------------------------------------------
void startSong() {
  // Mark song as active
  songPlaying = true;
  // Start fresh from first note
  songIndex = 0;
  // No note currently active yet
  songNoteActive = false;
  // Force immediate playback update
  songNextChange = 0;
  // Clear duration tracker
  songNoteDuration = 0;
}

void updateSong() {
  // Nothing to do if song is not active
  if (!songPlaying) return;
  unsigned long now = millis();
  // Wait until it is time for the next
  // note transition
  if (now < songNextChange) return;
  // Finished entire melody
  if (songIndex >= SONG_LEN) {
    noTone(HORN);
    songPlaying = false;
    return;
  }

  // ------------------------------------------------
  // START NOTE
  // ------------------------------------------------
  if (!songNoteActive) {
    // Convert note duration value into milliseconds
    // Example:
    // 4 = quarter note
    // 8 = eighth note
    songNoteDuration = 1000 / durations[songIndex];
    // Play current note if not a REST
    if (melody[songIndex] != REST) {
      tone(HORN, melody[songIndex], songNoteDuration);
    }
    else {
      noTone(HORN);
    }
    // Mark note as active
    songNoteActive = true;
    // Schedule when note should stop
    songNextChange = now + songNoteDuration;
  }

  // ------------------------------------------------
  // STOP NOTE / ADVANCE TO NEXT NOTE
  // ------------------------------------------------
  else {
    // Stop current tone
    noTone(HORN);
    // Note is now inactive
    songNoteActive = false;
    // Move to next melody note
    songIndex++;
    // Small pause between notes
    // (30% extra spacing)
    songNextChange =
      now + (unsigned long)(songNoteDuration * 0.30);
  }
}
//-------------------------------------------------
// Set taillights
//-------------------------------------------------
void updateTaillights() {
  if (currentState == STATE_REVERSING || currentState == STATE_TURNING) {
    setTaillights(true);
    return;
}

// Blink when battery is low
  if (batteryLow) {
    setTaillights(batteryBlinkState);
    return;
  }

  // Otherwise lights off
  setTaillights(false);
}
//--------------------------------------------------
// Spin flag
//--------------------------------------------------
void updateFlag() {
  unsigned long now = millis();
  if (now - lastFlagStep >= FLAG_STEP_MS) {
    flagAngle += flagDir * FLAG_STEP;

    if (flagAngle >= FLAG_MAX) {
      flagAngle = FLAG_MAX;
      flagDir = -1;
    } else if (flagAngle <= FLAG_MIN) {
      flagAngle = FLAG_MIN;
      flagDir = 1;
    }

    myServo.write(flagAngle);
    lastFlagStep = now;
  }
}
