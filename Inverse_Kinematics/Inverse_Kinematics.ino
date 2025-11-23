#include <Servo.h>


// ROBOT DIMENSIONS

float L1 = 109;   // first arm link length (mm)
float L2 = 117;   // second link length (mm)


// SERVO OBJECTS

Servo baseServo;
Servo shoulderServo;
Servo elbowServo;
Servo gripperServo;


// SERVO PINS

#define BASE_PIN       14
#define SHOULDER_PIN   12
#define ELBOW_PIN      13
#define GRIPPER_PIN    15


//GRIPPER SETTINGS

#define GRIPPER_OPEN_ANGLE   20
#define GRIPPER_CLOSE_ANGLE  90


//MOVEMENT CONFIG

#define MAX_STEPS 20
int moveTime = 1500;

// trajectory point
struct Point {
  float x;
  float y;
  float z;
  int gripper;     // 0 or 1
};

Point sequence[MAX_STEPS];
int stepCount = 0;


// Inverse Kinematics FOR 3-DOF ARM

bool computeIK(float x, float y, float z,
               int &baseAngle, int &shoulderAngle, int &elbowAngle) {

  // Base rotation
  baseAngle = atan2(y, x) * 180.0 / PI;

  // Projection on ground radius
  float r = sqrt(x * x + y * y);
  float h = z;

  // Distance from shoulder joint
  float d = sqrt(r * r + h * h);

  // Check if reachable
  if (d > L1 + L2) return false;

  // Law of Cosines
  float a = acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d));
  float b = atan2(h, r);

  shoulderAngle = (a + b) * 180.0 / PI;

  float c = acos((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2));
  elbowAngle = 180 - c * 180.0 / PI;

  return true;
}


//SMOOTH MOVEMENT

void moveAllSmooth(int a1, int a2, int a3, int totalTime) {

  int c1 = baseServo.read();
  int c2 = shoulderServo.read();
  int c3 = elbowServo.read();

  int maxSteps = max(abs(a1 - c1),
                     max(abs(a2 - c2), abs(a3 - c3)));

  if (maxSteps < 1) maxSteps = 1;

  float stepTime = (float)totalTime / maxSteps;

  for (int i = 0; i < maxSteps; i++) {
    if (c1 != a1) c1 += (a1 > c1) ? 1 : -1;
    if (c2 != a2) c2 += (a2 > c2) ? 1 : -1;
    if (c3 != a3) c3 += (a3 > c3) ? 1 : -1;

    baseServo.write(c1);
    shoulderServo.write(c2);
    elbowServo.write(c3);

    delay(stepTime);
  }
}


//RECORD A POINT

void recordPoint(float x, float y, float z, int gripperState) {
  if (stepCount >= MAX_STEPS) return;

  sequence[stepCount].x = x;
  sequence[stepCount].y = y;
  sequence[stepCount].z = z;
  sequence[stepCount].gripper = gripperState;

  stepCount++;
}


//PLAY THE WHOLE SEQUENCE

void playSequence() {

  for (int i = 0; i < stepCount; i++) {

    int a1, a2, a3;

    bool ok = computeIK(
                sequence[i].x,
                sequence[i].y,
                sequence[i].z,
                a1, a2, a3
              );

    if (!ok) {
      Serial.print("Point unreachable: ");
      Serial.println(i);
      continue;
    }

    // Move arm
    moveAllSmooth(a1, a2, a3, moveTime);

    // Now move gripper
    if (sequence[i].gripper == 1) {
      gripperServo.write(GRIPPER_OPEN_ANGLE);
    } else {
      gripperServo.write(GRIPPER_CLOSE_ANGLE);
    }

    delay(200);
  }
}



void setup() {

  Serial.begin(115200);

  baseServo.attach(BASE_PIN);
  shoulderServo.attach(SHOULDER_PIN);
  elbowServo.attach(ELBOW_PIN);
  gripperServo.attach(GRIPPER_PIN);

  Serial.println("3DOF IK Robot with Gripper Ready!");

  // SAMPLE SEQUENCE
  recordPoint(120, 0, 50, 0);  // move and keep gripper closed
  recordPoint(130, 20, 30, 1); // open gripper at this point
  recordPoint(100, -20, 40, 1);
  recordPoint(150, 0, 80, 0);  // close gripper
}

void loop() {
  playSequence();
  delay(2000);
}
