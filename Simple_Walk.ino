// James Bruton's Mini Dogs - Modified Walk Forward with S5 + S6

#include <Servo.h>

Servo servo1, servo2, servo3, servo4, servo5, servo6;

float servo1Pos, servo1PosFiltered;
float servo2Pos, servo2PosFiltered;
float servo3Pos, servo3PosFiltered;
float servo4Pos, servo4PosFiltered;
float servo5Pos, servo5PosFiltered;
float servo6Pos, servo6PosFiltered;

int servo1Offset = 0;
int servo2Offset = 0;
int servo3Offset = 0;
int servo4Offset = 0;
int servo5Offset = 0;
int servo6Offset = 100;

unsigned long currentMillis;
long previousMillis     = 0;
long previousWalkMillis = 0;

int stepTime    = 200;
int filterVal   = 5;

int walkCount     = 0;
int inMotionFlag  = 0;

void setup() {
  Serial.begin(115200);

  servo1.attach(2);   // front left leg
  servo2.attach(3);   // back right leg
  servo3.attach(4);   // front right leg
  servo4.attach(5);   // back left leg
  servo5.attach(6);   // slider
  servo6.attach(7);   // rotation

  // Default standing positions
  servo1Pos = 1800;
  servo2Pos = 1200;
  servo3Pos = 1800;
  servo4Pos = 1200;
  servo5Pos = 1500;
  servo6Pos = 1500;

  servo1PosFiltered = servo1Pos;
  servo2PosFiltered = servo2Pos;
  servo3PosFiltered = servo3Pos;
  servo4PosFiltered = servo4Pos;
  servo5PosFiltered = servo5Pos;
  servo6PosFiltered = servo6Pos;

  servo1.writeMicroseconds(1800);
  servo2.writeMicroseconds(1200);
  servo3.writeMicroseconds(1800);
  servo4.writeMicroseconds(1200);
  servo5.writeMicroseconds(1500);
  servo6.writeMicroseconds(1500);
}

void loop() {
  currentMillis = millis();

  if (currentMillis - previousMillis >= 10) {
    previousMillis = currentMillis;

    walkForward();   // continuously walk forward

    // Apply filter
    servo1PosFiltered = filter(servo1Pos, servo1PosFiltered, filterVal);
    servo2PosFiltered = filter(servo2Pos, servo2PosFiltered, filterVal);
    servo3PosFiltered = filter(servo3Pos, servo3PosFiltered, filterVal);
    servo4PosFiltered = filter(servo4Pos, servo4PosFiltered, filterVal);
    servo5PosFiltered = filter(servo5Pos, servo5PosFiltered, filterVal);
    servo6PosFiltered = filter(servo6Pos, servo6PosFiltered, filterVal);

    servo1.writeMicroseconds(servo1PosFiltered + servo1Offset);
    servo2.writeMicroseconds(servo2PosFiltered + servo2Offset);
    servo3.writeMicroseconds(servo3PosFiltered + servo3Offset);
    servo4.writeMicroseconds(servo4PosFiltered + servo4Offset);
    servo5.writeMicroseconds(servo5PosFiltered + servo5Offset);
    servo6.writeMicroseconds(servo6PosFiltered + servo6Offset);
  }
}

// *** WALK FORWARD using S5 (slider) + S6 (rotation) ***
void walkForward() {
  inMotionFlag = 1;

  // --- HALF CYCLE 1: FR + BL legs step forward ---

  if (walkCount == 0) {
    // Lift FR (servo1) and BL (servo2) legs
    servo1Pos = 1000;
    servo2Pos = 2000;
    // Lean body slightly right via rotation to unload FR+BL
    servo6Pos = 1700;
    previousWalkMillis = currentMillis;
    walkCount = 1;
  }

  else if (walkCount == 1 && currentMillis - previousWalkMillis >= stepTime) {
    // Slide body forward + keep rotation lean
    servo5Pos = 1000;
    servo6Pos = 1700;
    previousWalkMillis = currentMillis;
    walkCount = 2;
  }

  else if (walkCount == 2 && currentMillis - previousWalkMillis >= stepTime) {
    // Plant FR + BL legs down, return rotation to neutral
    servo1Pos = 1800;
    servo2Pos = 1200;
    servo6Pos = 1500;
    previousWalkMillis = currentMillis;
    walkCount = 3;
  }

  // --- HALF CYCLE 2: FL + BR legs step forward ---

  else if (walkCount == 3 && currentMillis - previousWalkMillis >= stepTime) {
    // Lift FL (servo3) and BR (servo4) legs
    servo3Pos = 1000;
    servo4Pos = 2000;
    // Lean body slightly left via rotation to unload FL+BR
    servo6Pos = 1300;
    previousWalkMillis = currentMillis;
    walkCount = 4;
  }

  else if (walkCount == 4 && currentMillis - previousWalkMillis >= stepTime) {
    // Slide body forward again + keep rotation lean
    servo5Pos = 2000;
    servo6Pos = 1300;
    previousWalkMillis = currentMillis;
    walkCount = 5;
  }

  else if (walkCount == 5 && currentMillis - previousWalkMillis >= stepTime) {
    // Plant FL + BR legs down, return rotation to neutral
    servo3Pos = 1800;
    servo4Pos = 1200;
    servo6Pos = 1500;
    previousWalkMillis = currentMillis;
    walkCount = 6;
  }

  else if (walkCount == 6 && currentMillis - previousWalkMillis >= stepTime) {
    // Cycle complete — restart
    walkCount = 0;
  }
}

// Motion filter
float filter(float prevValue, float currentValue, int filter) {
  float lengthFiltered = (prevValue + (currentValue * filter)) / (filter + 1);
  return lengthFiltered;
}