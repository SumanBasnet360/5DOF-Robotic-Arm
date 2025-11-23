#include <ESP32Servo.h>
#include <EEPROM.h>

#define EEPROM_SIZE 1024
#define MAX_POSES 20
#define SERVO_COUNT 5

Servo servos[SERVO_COUNT];
const int servoPins[SERVO_COUNT] = {33, 25, 26, 27, 14};

// Servo positions
int currentPos[SERVO_COUNT] = {90, 145, 150, 90, 125};

// Pose metadata
bool poseSaved[MAX_POSES]; // Tracks which poses are stored

// EEPROM address calculator
int poseAddress(int index) {
  return index * SERVO_COUNT * sizeof(int);
}

// Save a pose to EEPROM
void savePose(int index, int angles[]) {
  if (index < 0 || index >= MAX_POSES) return;
  int addr = poseAddress(index);
  for (int i = 0; i < SERVO_COUNT; i++) {
    EEPROM.put(addr + i * sizeof(int), angles[i]);
  }
  EEPROM.commit();
  poseSaved[index] = true;
  Serial.print(" Pose ");
  Serial.print(index);
  Serial.println(" saved!");
}

// Load a pose from EEPROM
bool loadPose(int index, int angles[]) {
  if (index < 0 || index >= MAX_POSES) return false;
  if (!poseSaved[index]) return false;
  int addr = poseAddress(index);
  for (int i = 0; i < SERVO_COUNT; i++) {
    EEPROM.get(addr + i * sizeof(int), angles[i]);
  }
  return true;
}

// Smooth movement between positions
void moveSmooth(int target[], int stepDelay = 10) {
  bool moving = true;
  while (moving) {
    moving = false;
    for (int i = 0; i < SERVO_COUNT; i++) {
      if (currentPos[i] < target[i]) {
        currentPos[i]++;
        servos[i].write(currentPos[i]);
        moving = true;
      } else if (currentPos[i] > target[i]) {
        currentPos[i]--;
        servos[i].write(currentPos[i]);
        moving = true;
      }
    }
    delay(stepDelay);
  }
}

// Save current servo angles as a new pose
void saveCurrentPose(int index) {
  savePose(index, currentPos);
}

// List all stored poses
void listAllPoses() {
  Serial.println(" Stored Poses:");
  int target[SERVO_COUNT];
  bool any = false;
  for (int i = 0; i < MAX_POSES; i++) {
    if (poseSaved[i]) {
      any = true;
      loadPose(i, target);
      Serial.print("Pose ");
      Serial.print(i);
      Serial.print(": ");
      for (int j = 0; j < SERVO_COUNT; j++) {
        Serial.print(target[j]);
        if (j < SERVO_COUNT - 1) Serial.print(", ");
      }
      Serial.println();
    }
  }
  if (!any) Serial.println("(none)");
}

// Play all saved poses sequentially
void playSavedPoses() {
  Serial.println(" Playing all saved poses...");
  int target[SERVO_COUNT];
  bool any = false;

  for (int i = 0; i < MAX_POSES; i++) {
    if (poseSaved[i]) {
      any = true;
      Serial.print("→ Pose ");
      Serial.println(i);
      loadPose(i, target);
      moveSmooth(target, 10);
      delay(300);
    }
  }
  if (any) Serial.println(" Playback finished!");
  else Serial.println(" No saved poses found!");
}

// Clear all EEPROM data
void clearEEPROM() {
  for (int i = 0; i < EEPROM_SIZE; i++) EEPROM.write(i, 0);
  EEPROM.commit();
  for (int i = 0; i < MAX_POSES; i++) poseSaved[i] = false;
  Serial.println(" All poses cleared!");
}

// -------- SETUP --------
void setup() {
  Serial.begin(115200);
  EEPROM.begin(EEPROM_SIZE);

  for (int i = 0; i < SERVO_COUNT; i++) {
    servos[i].attach(servoPins[i]);
    servos[i].write(currentPos[i]);
  }

  // Rebuild saved pose map (check if each slot contains data)
  for (int i = 0; i < MAX_POSES; i++) {
    int addr = poseAddress(i);
    int testVal;
    EEPROM.get(addr, testVal);
    poseSaved[i] = (testVal != 0); // crude check; better schemes possible
  }

  Serial.println("\n=== ESP32 5-Servo Pose Recorder ===");
  Serial.println("Commands:");
  Serial.println("move a1 a2 a3 a4 a5 → Move servos to angles");
  Serial.println("save n              → Save current position (0–19)");
  Serial.println("list                → List stored poses");
  Serial.println("play                → Play all saved poses sequentially");
  Serial.println("clear               → Clear all poses\n");
}

// -------- MAIN LOOP --------
void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd.startsWith("move")) {
      int angles[SERVO_COUNT];
      int count = 0;
      char buffer[60];
      cmd.toCharArray(buffer, 60);
      char *token = strtok(buffer, " ");
      token = strtok(NULL, " ");
      while (token != NULL && count < SERVO_COUNT) {
        angles[count++] = constrain(atoi(token), 0, 180);
        token = strtok(NULL, " ");
      }
      if (count == SERVO_COUNT) moveSmooth(angles, 10);
      else Serial.println(" Format: move a1 a2 a3 a4 a5");
    }

    else if (cmd.startsWith("save")) {
      int index = cmd.substring(5).toInt();
      saveCurrentPose(index);
    }

    else if (cmd.equalsIgnoreCase("list")) {
      listAllPoses();
    }

    else if (cmd.equalsIgnoreCase("play")) {
      playSavedPoses();
    }

    else if (cmd.equalsIgnoreCase("clear")) {
      clearEEPROM();
    }

    else {
      Serial.println(" Unknown command");
    }
  }
}
