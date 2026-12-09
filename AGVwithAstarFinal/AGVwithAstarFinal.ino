#include <Arduino.h>
#include <Wire.h>
#include "MPU6050.h"
#include "sensor.h"
#include "motor.h"
#include "rute.h"
#include "odometry_tracker.h"
#include "config.h"
#include "navigasi_astar.h"

// ===== SYSTEM STATE =====
const unsigned long PRINT_INTERVAL = 300;
String agvStatus    = "idle";
String lastCommand  = "none";
bool isRunningRoute = false;
int  currentRouteIndex = 0;
int  currentRouteStep  = 0;
bool hasNotifiedArrival = false;

// Route buffer — disalin dari NavigationResult sebelum eksekusi di loop()
TitikRute currentRoute[MAX_ROUTE_STEPS];
int currentRouteLength = 0;

unsigned long lastPrintTime = 0;

// ===== FORWARD DECLARATIONS =====
void processCommand(String cmd);
void stopAGV();
void notifyArrival(int locationId);
void resetArrivalNotification();
void executeAStarRoute(NavigationResult& navResult);
void printSystemInfo();
void printHelp();
void logPlannedPathForPython(NavigationResult& result);
Direction getNewDirectionAfterRotation(Direction current, int rotation);

// ===================================================================
// SETUP — inisialisasi hardware dan sistem navigasi
// ===================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("[BOOT] AGV Navigation System starting...");

  initMotorPins();
  initEncoderPins();
  initUltrasonicSensor();
  initMPU6050();
  initGyroTimer();  // Hardware timer ISR 200Hz untuk gyro sampling

  astarNav.begin();
  printSystemInfo();

  Serial.println("[READY] System ready. Type 'help' for commands.\n");
}

// ===================================================================
// LOOP — update sensor, eksekusi rute aktif, terima serial command
// ===================================================================
void loop() {
  updateSensors(lastPrintTime, PRINT_INTERVAL);

  if (isRunningRoute) {
    odometry.updateContinuous(putaran);
    jalankanRute(currentRoute, currentRouteLength,
                 isRunningRoute, currentRouteIndex, currentRouteStep,
                 lastCommand, agvStatus, lastPrintTime);

    if (!isRunningRoute) {
      astarNav.selesaiWaktuTempuh();
      Serial.println("[NAV] Navigation complete");
    }
  }

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 0) processCommand(cmd);
  }

  delay(10);
}

// ===================================================================
// COMMAND PROCESSOR — parse dan eksekusi semua serial command
// ===================================================================
void processCommand(String cmd) {
  Serial.printf("\n>> %s\n", cmd.c_str());

  // ===== A* NAVIGATION =====
  if (cmd.startsWith("astar_goto ")) {
    int destID = cmd.substring(11).toInt();

    if (destID < CELL_LIFT || destID > CELL_SECOND_FLOOR) {
      Serial.printf("[ERR] Invalid ID %d. Valid: 3=LIFT 4=ROOM1A 5=ROOM1B 6=MTG "
                    "7=HUMAS 8=HUMAS2 9=MTG2 10=TOILET 11=EXIT 12=2NDFLOOR\n", destID);
      return;
    }

    Serial.printf("[NAV] Planning route to %s...\n", getLocationName(destID));
    NavigationResult navResult = astarNav.planToDestination(destID);

    if (navResult.success) {
      logPlannedPathForPython(navResult);

      GridPoint start = globalMap.getStartPosition();
      odometry.init(start.x, start.y, DIR_UP);
      odometry.reset();

      for (int i = 0; i < navResult.stepCount; i++)
        currentRoute[i] = navResult.route[i];
      currentRouteLength = navResult.stepCount;

      isRunningRoute     = true;
      currentRouteIndex  = 0;
      currentRouteStep   = 0;
      agvStatus          = "executing_astar_route";

      astarNav.mulaiWaktuTempuh();
      Serial.println("[NAV] Executing route...");
    } else {
      Serial.printf("[ERR] Planning failed: %s\n", navResult.errorMessage.c_str());
    }
  }

  // ===== A* TEST — jalankan pathfinding ke titik 5 cell di depan, tidak dieksekusi =====
  else if (cmd.equals("astar_test")) {
    GridPoint start    = globalMap.getStartPosition();
    GridPoint testGoal(start.x + 5, start.y);
    Serial.printf("[TEST] (%d,%d)->(%d,%d)\n", start.x, start.y, testGoal.x, testGoal.y);

    NavigationResult navResult = astarNav.planRoute(start, testGoal);
    if (navResult.success) {
      Serial.println("[TEST] PASSED");
      for (int i = 0; i < navResult.stepCount; i++) {
        if (navResult.route[i].derajat != 0)
          Serial.printf("  [%d] rotate %d°\n", i + 1, navResult.route[i].derajat);
        if (navResult.route[i].jarak != 0)
          Serial.printf("  [%d] move %d counts (%.0fcm)\n", i + 1,
                        navResult.route[i].jarak,
                        encoderCountsToCm(navResult.route[i].jarak));
      }
    } else {
      Serial.printf("[TEST] FAILED: %s\n", navResult.errorMessage.c_str());
    }
  }

  else if (cmd.equals("astar_map"))  { astarNav.printMapInfo(); }
  else if (cmd.equals("astar_help")) {
    Serial.println("A* COMMANDS:");
    Serial.println("  astar_goto [ID]  Navigate. ID: 3=LIFT 4=ROOM1A 5=ROOM1B");
    Serial.println("                       6=MTG 7=HUMAS 8=HUMAS2 9=MTG2");
    Serial.println("                       10=TOILET 11=EXIT 12=2NDFLOOR");
    Serial.println("  astar_test       Test pathfinding (no movement)");
    Serial.println("  astar_map        Show map info");
  }

  // ===== MANUAL MOVEMENT =====
  else if (cmd.startsWith("maju ")) {
    int dist = cmd.substring(5).toInt();
    if (dist > 0) {
      bool tmp = false;
      majuDenganPI(dist, tmp, agvStatus, lastPrintTime);
    } else {
      Serial.println("[ERR] Distance must be positive");
    }
  }

  else if (cmd.startsWith("putar ")) {
    int deg = cmd.substring(6).toInt();
    if (deg != 0) {
      bool tmp = false;
      putar(deg, tmp, agvStatus, lastPrintTime);
    } else {
      Serial.println("[ERR] Angle cannot be zero");
    }
  }

  else if (cmd.equals("stop")) { stopAGV(); }

  // ===== MOTOR TUNING =====
  else if (cmd.startsWith("motor_speeds ")) {
    int sp = cmd.indexOf(' ', 13);
    if (sp > 0) {
      float l = cmd.substring(13, sp).toFloat();
      float r = cmd.substring(sp + 1).toFloat();
      if (l >= 0 && l <= 255 && r >= 0 && r <= 255) {
        setMotorSpeeds(l, r);
        Serial.printf("[OK] speeds L=%.0f R=%.0f\n", l, r);
      } else {
        Serial.println("[ERR] Speeds 0-255");
      }
    } else {
      Serial.println("[ERR] Format: motor_speeds [L] [R]");
    }
  }

  else if (cmd.startsWith("set_delays ")) {
    int sp = cmd.indexOf(' ', 11);
    if (sp > 0) {
      int l = cmd.substring(11, sp).toInt();
      int r = cmd.substring(sp + 1).toInt();
      if (l >= 0 && l <= 500 && r >= 0 && r <= 500) {
        setMotorDelays(l, r);
        Serial.printf("[OK] delays L=%dms R=%dms\n", l, r);
      } else {
        Serial.println("[ERR] Delays 0-500ms");
      }
    } else {
      Serial.println("[ERR] Format: set_delays [L] [R]");
    }
  }

  else if (cmd.equals("test_motor")) { testMotor(); }

  // ===== SENSORS =====
  else if (cmd.equals("reset")) {
    resetEncoder();
    Serial.println("[OK] Encoders reset");
  }

  else if (cmd.equals("calibrate")) {
    Serial.println("[CAL] Keep AGV still...");
    calibrateGyro();
    Serial.println("[OK] Gyro calibrated");
  }

  // ===== STATUS & INFO =====
  else if (cmd.equals("status")) {
    float kp, ki;
    headingController.getGains(kp, ki);
    Serial.printf("STATUS: %s | cmd:%s\n", agvStatus.c_str(), lastCommand.c_str());
    Serial.printf("ENC L:%ld R:%ld | ROT:%.2f° | OBS:%s\n",
                  encoderCount1, encoderCount2, putaran,
                  jarakHalangan == NO_OBJECT_VALUE ? "---" : String(jarakHalangan).c_str());
    Serial.printf("MOTOR L:%.0f R:%.0f | delay L:%d R:%d\n",
                  leftMotorSpeed, rightMotorSpeed, leftMotorDelayMs, rightMotorDelayMs);
    Serial.printf("PI Kp=%.1f Ki=%.1f offset=%.2f mode=%s\n",
                  kp, ki, headingController.getLearnedOffset(),
                  currentMovementMode.c_str());
  }

  else if (cmd.equals("info"))       { printSystemInfo(); }
  else if (cmd.equals("pi_status"))  { showPIStatus(); }
  else if (cmd.equals("help"))       { printHelp(); }

  else if (cmd.equals("calibration_guide")) {
    Serial.println("ENCODER CALIBRATION:");
    Serial.println("  1. Run: maju 1000");
    Serial.println("  2. Measure actual distance (cm)");
    Serial.printf("  3. New value = 1000 / distance_cm");
    Serial.printf("     (current: %.2f counts/cm)\n", ENCODER_COUNTS_PER_CM);
    Serial.println("  4. Update ENCODER_COUNTS_PER_CM in config.h");
  }

  else {
    Serial.printf("[ERR] Unknown: '%s'. Type 'help'\n", cmd.c_str());
  }

  lastCommand = cmd;
}

// ===================================================================
// UTILITY FUNCTIONS
// ===================================================================

// Emergency stop — hentikan semua gerakan dan route
void stopAGV() {
  stopMotors();
  isMoving       = false;
  isRunningRoute = false;
  agvStatus      = "stopped";
  resetArrivalNotification();
  Serial.println("[STOP] AGV stopped");
}

// Dipanggil dari jalankanRute() saat tiba di destinasi
void notifyArrival(int locationId) {
  hasNotifiedArrival = true;
  agvStatus = "arrived";
  Serial.printf("[ARR] Arrived at %s (ID:%d)\n", getLocationName(locationId), locationId);
}

void resetArrivalNotification() { hasNotifiedArrival = false; }

// Deprecated — route execution sekarang via loop() + jalankanRute()
void executeAStarRoute(NavigationResult& navResult) {
  Serial.println("[WARN] executeAStarRoute() deprecated — use loop()");
}

// ===================================================================
// PYTHON VISUALIZATION HELPERS
// ===================================================================

// Output planned path ke Serial dalam format yang dibaca Python visualizer.
// Format: PLANNED_PATH_START → koordinat grid per baris → PLANNED_PATH_END
void logPlannedPathForPython(NavigationResult& result) {
  Serial.println("PLANNED_PATH_START");
  GridPoint pos = globalMap.getStartPosition();
  Direction dir = DIR_UP;

  Serial.printf("%d,%d\n", pos.x, pos.y);

  for (int i = 0; i < result.stepCount; i++) {
    if (result.route[i].derajat != 0)
      dir = getNewDirectionAfterRotation(dir, result.route[i].derajat);

    if (result.route[i].jarak != 0) {
      int cells = (int)round(encoderCountsToCm(result.route[i].jarak) / CELL_SIZE_CM);
      for (int c = 0; c < cells; c++) {
        switch(dir) {
          case DIR_UP:    pos.y--; break;
          case DIR_DOWN:  pos.y++; break;
          case DIR_LEFT:  pos.x--; break;
          case DIR_RIGHT: pos.x++; break;
          default: break;
        }
        Serial.printf("%d,%d\n", pos.x, pos.y);
      }
    }
  }
  Serial.println("PLANNED_PATH_END");
}

// Hitung heading baru setelah rotasi. Rotasi valid: ±90° dan ±180°.
Direction getNewDirectionAfterRotation(Direction current, int rotation) {
  if (rotation == 90) {
    switch(current) {
      case DIR_UP:    return DIR_RIGHT;
      case DIR_RIGHT: return DIR_DOWN;
      case DIR_DOWN:  return DIR_LEFT;
      case DIR_LEFT:  return DIR_UP;
      default: break;
    }
  } else if (rotation == -90) {
    switch(current) {
      case DIR_UP:    return DIR_LEFT;
      case DIR_LEFT:  return DIR_DOWN;
      case DIR_DOWN:  return DIR_RIGHT;
      case DIR_RIGHT: return DIR_UP;
      default: break;
    }
  } else if (abs(rotation) == 180) {
    switch(current) {
      case DIR_UP:    return DIR_DOWN;
      case DIR_DOWN:  return DIR_UP;
      case DIR_LEFT:  return DIR_RIGHT;
      case DIR_RIGHT: return DIR_LEFT;
      default: break;
    }
  }
  return current;
}

// ===================================================================
// INFO & HELP PRINTS
// ===================================================================
void printSystemInfo() {
  float kp, ki;
  headingController.getGains(kp, ki);
  Serial.printf("MAP: %dx%d cells | %dcm/cell | %.1fm x %.1fm\n",
                GRID_WIDTH, GRID_HEIGHT, CELL_SIZE_CM,
                MAP_WIDTH_CM / 100.0, MAP_HEIGHT_CM / 100.0);
  Serial.printf("ENC: %.2f counts/cm | %.0f counts/cell\n",
                ENCODER_COUNTS_PER_CM, ENCODER_COUNTS_PER_CELL);
  Serial.printf("PI:  Kp=%.2f Ki=%.2f dz=%.1f° | obstacle=%dcm\n",
                kp, ki, PI_DEAD_ZONE, OBSTACLE_DISTANCE);
  Serial.printf("ENC status: %s\n",
                ENCODER_COUNTS_PER_CM == 10.0 ? "NEEDS CALIBRATION" : "OK");
}

void printHelp() {
  Serial.println("NAVIGATION: astar_goto [ID] | astar_test | astar_map | astar_help");
  Serial.println("MOVEMENT:   maju [counts] | putar [deg] | stop");
  Serial.println("MOTOR:      motor_speeds [L] [R] | set_delays [L] [R] | test_motor");
  Serial.println("SENSOR:     reset | calibrate");
  Serial.println("INFO:       status | info | pi_status | calibration_guide | help");
}
