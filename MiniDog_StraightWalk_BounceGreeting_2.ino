// James Bruton Mini Dog - Straight Walk + Ultrasonic Bounce Greeting
// Non-blocking state machine
//
// Pin map:
//   D2 - Front Left  leg servo
//   D3 - Back Right  leg servo
//   D4 - Front Right leg servo
//   D5 - Back Left   leg servo
//   D6 - Slider servo
//   D7 - Rotation servo
//   D8 - HC-SR04 Echo
//   D9 - HC-SR04 Trig
//
// Behaviour:
//   - Robot walks straight forward continuously.
//   - If an obstacle is detected within OBSTACLE_THRESHOLD_CM, it stops
//     walking and performs a bounce greeting instead.
//   - Once the obstacle clears, it resumes walking forward.

#include <Servo.h>

Servo servoFL;        // pin 2
Servo servoBR;        // pin 3
Servo servoFR;        // pin 4
Servo servoBL;        // pin 5
Servo servoSlider;    // pin 6
Servo servoRotation;  // pin 7

// ----- ultrasonic sensor -----
const int echoPin = 8;
const int trigPin = 9;
const int OBSTACLE_THRESHOLD_CM = 50;   // trigger greeting below this distance
const int DEBOUNCE_READINGS = 3;        // consecutive readings needed to change state
const int SENSOR_INTERVAL_MS = 100;     // time between ultrasonic pings

int closeCount = 0;
int farCount = 0;
long previousSensorMillis = 0;

// ----- robot state -----
enum RobotState { WALKING, GREETING };
RobotState robotState = WALKING;

// ----- servo target / filtered positions (microseconds) -----
float servoFLPos, servoFLPosFiltered;
float servoBRPos, servoBRPosFiltered;
float servoFRPos, servoFRPosFiltered;
float servoBLPos, servoBLPosFiltered;
float servoSliderPos, servoSliderPosFiltered;
float servoRotationPos, servoRotationPosFiltered;

int filterVal = 5;   // higher = smoother / slower servo response

// ----- main 10ms update tick -----
unsigned long currentMillis;
long previousMillis = 0;

// ----- straight walk gait state machine -----
int walkCount = 0;
long previousWalkMillis = 0;
int stepTime = 200;   // ms per gait phase - lower = faster walk

// ----- bounce greeting state machine -----
int greetCount = 0;
long previousGreetMillis = 0;
int greetStepTime = 150;   // ms per bounce phase
bool legsDown = true;      // true only while legs are at neutral - the only safe moment to exit greeting

void setup() {
  Serial.begin(115200);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  digitalWrite(trigPin, LOW);

  servoFL.attach(2);
  servoBR.attach(3);
  servoFR.attach(4);
  servoBL.attach(5);
  servoSlider.attach(6);
  servoRotation.attach(7);

  servoFLPos = 1800;
  servoBRPos = 1200;
  servoFRPos = 1800;
  servoBLPos = 1200;
  servoSliderPos = 1500;
  servoRotationPos = 1500;

  servoFLPosFiltered = servoFLPos;
  servoBRPosFiltered = servoBRPos;
  servoFRPosFiltered = servoFRPos;
  servoBLPosFiltered = servoBLPos;
  servoSliderPosFiltered = servoSliderPos;
  servoRotationPosFiltered = servoRotationPos;

  servoFL.writeMicroseconds((int)servoFLPos);
  servoBR.writeMicroseconds((int)servoBRPos);
  servoFR.writeMicroseconds((int)servoFRPos);
  servoBL.writeMicroseconds((int)servoBLPos);
  servoSlider.writeMicroseconds((int)servoSliderPos);
  servoRotation.writeMicroseconds((int)servoRotationPos);

  Serial.println("Ready - walking forward.");
}

void loop() {
  currentMillis = millis();

  // ----- ultrasonic check, on its own timer so it never stalls the gait -----
  if (currentMillis - previousSensorMillis >= SENSOR_INTERVAL_MS) {
    previousSensorMillis = currentMillis;
    long distance = readDistanceCM();

    Serial.print("Distance: ");
    Serial.print(distance);
    Serial.println(" cm");   // <-- remove this once you've confirmed readings look correct

    if (distance > 0 && distance < OBSTACLE_THRESHOLD_CM) {
      closeCount++;
      farCount = 0;
      if (closeCount >= DEBOUNCE_READINGS && robotState == WALKING) {
        robotState = GREETING;
        greetCount = 0;
        legsDown = false;
        previousGreetMillis = currentMillis;
        Serial.print("Obstacle at ");
        Serial.print(distance);
        Serial.println("cm - greeting.");
      }
    } else {
      farCount++;
      closeCount = 0;
      // only resume walking once clear AND the legs are back at a neutral point
      if (farCount >= DEBOUNCE_READINGS && robotState == GREETING && legsDown) {
        robotState = WALKING;
        walkCount = 0;
        Serial.println("Clear - resuming walk.");
      }
    }
  }

  // ----- 10ms servo update tick -----
  if (currentMillis - previousMillis >= 10) {
    previousMillis = currentMillis;

    if (robotState == WALKING) {
      walkForward();
    } else {
      bounceGreeting();
    }

    servoFLPosFiltered       = filter(servoFLPos, servoFLPosFiltered, filterVal);
    servoBRPosFiltered       = filter(servoBRPos, servoBRPosFiltered, filterVal);
    servoFRPosFiltered       = filter(servoFRPos, servoFRPosFiltered, filterVal);
    servoBLPosFiltered       = filter(servoBLPos, servoBLPosFiltered, filterVal);
    servoSliderPosFiltered   = filter(servoSliderPos, servoSliderPosFiltered, filterVal);
    servoRotationPosFiltered = filter(servoRotationPos, servoRotationPosFiltered, filterVal);

    servoFL.writeMicroseconds((int)servoFLPosFiltered);
    servoBR.writeMicroseconds((int)servoBRPosFiltered);
    servoFR.writeMicroseconds((int)servoFRPosFiltered);
    servoBL.writeMicroseconds((int)servoBLPosFiltered);
    servoSlider.writeMicroseconds((int)servoSliderPosFiltered);
    servoRotation.writeMicroseconds((int)servoRotationPosFiltered);
  }
}

// ---------------------------------------------------------
// STRAIGHT WALK - loops continuously while robotState == WALKING
// ---------------------------------------------------------
void walkForward() {
  if (walkCount == 0) {
    servoFLPos = 1000;
    servoBRPos = 2000;
    previousWalkMillis = currentMillis;
    walkCount = 1;
  }
  else if (walkCount == 1 && currentMillis - previousWalkMillis >= stepTime) {
    servoSliderPos = 1000;
    previousWalkMillis = currentMillis;
    walkCount = 2;
  }
  else if (walkCount == 2 && currentMillis - previousWalkMillis >= stepTime) {
    servoFLPos = 1800;
    servoBRPos = 1200;
    previousWalkMillis = currentMillis;
    walkCount = 3;
  }
  else if (walkCount == 3 && currentMillis - previousWalkMillis >= stepTime) {
    servoFRPos = 1000;
    servoBLPos = 2000;
    previousWalkMillis = currentMillis;
    walkCount = 4;
  }
  else if (walkCount == 4 && currentMillis - previousWalkMillis >= stepTime) {
    servoSliderPos = 2000;
    previousWalkMillis = currentMillis;
    walkCount = 5;
  }
  else if (walkCount == 5 && currentMillis - previousWalkMillis >= stepTime) {
    servoFRPos = 1800;
    servoBLPos = 1200;
    previousWalkMillis = currentMillis;
    walkCount = 6;
  }
  else if (walkCount == 6 && currentMillis - previousWalkMillis >= stepTime) {
    previousWalkMillis = currentMillis;
    walkCount = 0;   // loop back to step 0 -> keeps walking straight forward
  }
}

// ---------------------------------------------------------
// BOUNCE GREETING - loops continuously while robotState == GREETING
// ---------------------------------------------------------
void bounceGreeting() {
  if (greetCount == 0) {
    // hop - lift all 4 legs together (same lift amount as the walk gait, so it's clearly visible)
    servoFLPos = 1000;
    servoBRPos = 2000;
    servoFRPos = 1000;
    servoBLPos = 2000;
    previousGreetMillis = currentMillis;
    legsDown = false;
    greetCount = 1;
  }
  else if (greetCount == 1 && currentMillis - previousGreetMillis >= greetStepTime) {
    // settle back down to neutral
    servoFLPos = 1800;
    servoBRPos = 1200;
    servoFRPos = 1800;
    servoBLPos = 1200;
    previousGreetMillis = currentMillis;
    legsDown = true;     // safe point - ok to exit greeting from here
    greetCount = 2;
  }
  else if (greetCount == 2 && currentMillis - previousGreetMillis >= greetStepTime) {
    // brief hold at neutral, then bounce again
    previousGreetMillis = currentMillis;
    greetCount = 0;
  }
}

// ---------------------------------------------------------
// Returns distance in cm, or -1 if no echo (out of range / timeout)
// ---------------------------------------------------------
long readDistanceCM() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 20000UL);  // 20ms timeout keeps each read short
  if (duration == 0) return -1;
  return duration / 58;
}

float filter(float targetValue, float filteredValue, int filterAmount) {
  return (targetValue + (filteredValue * filterAmount)) / (filterAmount + 1);
}
