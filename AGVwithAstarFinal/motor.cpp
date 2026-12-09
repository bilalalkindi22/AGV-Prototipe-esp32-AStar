#include "motor.h"
#include "sensor.h"
#include "config.h"
#include "rute.h"
#include "odometry_tracker.h"

extern long readUltrasonicDistance();
extern void notifyArrival(int locationId);
extern void resetArrivalNotification();
extern bool isObstacleDetected();
extern const int NO_OBJECT_VALUE;
extern void resetGyroCorruptionState(bool isCW);  

// ===== PIN DEFINITIONS =====
const int R_EN1 = 27, L_EN1 = 14, RPWM1 = 25, LPWM1 = 26;
const int R_EN2 = 22, L_EN2 = 23, RPWM2 = 16, LPWM2 = 17;

// ===== PWM CONFIG =====
const int PWM_RESOLUTION_BITS = 12;
const int PWM_MAX_VALUE       = 4095;
const int PWM_FREQUENCY       = 5000;

// ===== MOTOR STATE =====
int   leftMotorDelayMs  = 33;
int   rightMotorDelayMs = 0;
float leftMotorSpeed    = 255.0;
float rightMotorSpeed   = 255.0;
float baseLeftSpeed     = 255.0;
float baseRightSpeed    = 255.0;
bool  isMoving          = false;
int   targetDistance    = 0;
int   targetRotation    = 0;
bool  isRotating        = false;
String currentMovementMode = "idle";
float initialHeadingOffset = 0.0;

// ===== PI CONTROLLER =====
HeadingPI headingController(100.0, 0.8, 130.0);
const float PI_DEAD_ZONE          = 0.1;
const float PI_UPDATE_INTERVAL_MS = 10;
unsigned long lastPIUpdateTime    = 0;
// ===== KOREKSI HEADING (pra-maju) PARAMETERS =====
const float KOREKSI_DEAD_ZONE    = 0.2;    
const float KOREKSI_PWM          = 120.0; 
const unsigned long KOREKSI_TIMEOUT_MS = 1000;
const float KOREKSI_PULSE_MS_PER_DEG   = 20.0;
const unsigned long KOREKSI_PULSE_MIN_MS = 10;
const unsigned long KOREKSI_PULSE_MAX_MS = 40;    
const unsigned long KOREKSI_PULSE_MS   = 40;
const unsigned long KOREKSI_SETTLE_MS  = 20;
// ===== ROTATION PARAMETERS =====
const float ROTATION_SPEED   = 120.0;
const float SLOWDOWN_ZONE    = 30.0;   
const float SLOW_SPEED_MAX   = 110.0;  
const float SLOW_SPEED_MIN   = 100.0;  

const float EARLY_STOP_OFFSET_CW  = 1.0;
const float EARLY_STOP_OFFSET_CCW = 1.0;

int floatToPWM(float speed) {
  speed = constrain(speed, 0.0, 255.0);
  return (int)round((speed / 255.0) * PWM_MAX_VALUE);
}

// ===================================================================
// INISIALISASI
// ===================================================================
void initMotorPins() {
  pinMode(R_EN1, OUTPUT); pinMode(L_EN1, OUTPUT);
  pinMode(R_EN2, OUTPUT); pinMode(L_EN2, OUTPUT);
  digitalWrite(R_EN1, HIGH); digitalWrite(L_EN1, HIGH);
  digitalWrite(R_EN2, HIGH); digitalWrite(L_EN2, HIGH);

  ledcSetup(0, PWM_FREQUENCY, PWM_RESOLUTION_BITS);
  ledcSetup(1, PWM_FREQUENCY, PWM_RESOLUTION_BITS);
  ledcSetup(2, PWM_FREQUENCY, PWM_RESOLUTION_BITS);
  ledcSetup(3, PWM_FREQUENCY, PWM_RESOLUTION_BITS);

  ledcAttachPin(RPWM1, 0); ledcAttachPin(LPWM1, 1);
  ledcAttachPin(RPWM2, 2); ledcAttachPin(LPWM2, 3);

  Serial.printf("[OK] Motor ready | base L=%.0f R=%.0f | rot=%.0f | Kp=%.1f Ki=%.1f\n",
                baseLeftSpeed, baseRightSpeed, ROTATION_SPEED, 16.4, 0.8);
}

// ===================================================================
// FUNGSI MOTOR DASAR
// ===================================================================

void moveForward() {
  int leftPWM  = floatToPWM(leftMotorSpeed);
  int rightPWM = floatToPWM(rightMotorSpeed);

  stopMotorsHardware();
  delay(50);

  if (leftMotorDelayMs == 0 && rightMotorDelayMs == 0) {
    ledcWrite(0, leftPWM); ledcWrite(1, 0);
    ledcWrite(2, 0);       ledcWrite(3, rightPWM);
  } else if (leftMotorDelayMs > rightMotorDelayMs) {
    int diff = leftMotorDelayMs - rightMotorDelayMs;
    if (rightMotorDelayMs > 0) delay(rightMotorDelayMs);
    ledcWrite(2, 0); ledcWrite(3, rightPWM);
    delay(diff);
    ledcWrite(0, leftPWM); ledcWrite(1, 0);
  } else if (rightMotorDelayMs > leftMotorDelayMs) {
    int diff = rightMotorDelayMs - leftMotorDelayMs;
    if (leftMotorDelayMs > 0) delay(leftMotorDelayMs);
    ledcWrite(0, leftPWM); ledcWrite(1, 0);
    delay(diff);
    ledcWrite(2, 0); ledcWrite(3, rightPWM);
  } else {
    delay(leftMotorDelayMs);
    ledcWrite(0, leftPWM); ledcWrite(1, 0);
    ledcWrite(2, 0);       ledcWrite(3, rightPWM);
  }
}

void turnRight() {
  int leftPWM  = floatToPWM(leftMotorSpeed);
  int rightPWM = floatToPWM(rightMotorSpeed);
  ledcWrite(0, leftPWM);  ledcWrite(1, 0);
  ledcWrite(2, rightPWM); ledcWrite(3, 0);
}

void turnLeft() {
  int leftPWM  = floatToPWM(leftMotorSpeed);
  int rightPWM = floatToPWM(rightMotorSpeed);
  ledcWrite(0, 0); ledcWrite(1, leftPWM);
  ledcWrite(2, 0); ledcWrite(3, rightPWM);
}

void stopMotorsHardware() {
  ledcWrite(0, 0); ledcWrite(1, 0);
  ledcWrite(2, 0); ledcWrite(3, 0);
}

void stopMotors() {
  stopMotorsHardware();
  currentMovementMode = "idle";
  isRotating = false;
}

// ===================================================================
// PENGATURAN KECEPATAN DAN DELAY
// ===================================================================
void setLeftMotorSpeed(float speed) {
  leftMotorSpeed = baseLeftSpeed = constrain(speed, 0.0, 255.0);
}
void setRightMotorSpeed(float speed) {
  rightMotorSpeed = baseRightSpeed = constrain(speed, 0.0, 255.0);
}
void setMotorSpeeds(float leftSpeed, float rightSpeed) {
  leftMotorSpeed  = baseLeftSpeed  = constrain(leftSpeed,  0.0, 255.0);
  rightMotorSpeed = baseRightSpeed = constrain(rightSpeed, 0.0, 255.0);
}
void setLeftMotorSpeed(int speed)                  { setLeftMotorSpeed((float)speed); }
void setRightMotorSpeed(int speed)                 { setRightMotorSpeed((float)speed); }
void setMotorSpeeds(int leftSpeed, int rightSpeed) { setMotorSpeeds((float)leftSpeed, (float)rightSpeed); }

void setMotorDelays(int leftDelayMs, int rightDelayMs) {
  leftMotorDelayMs  = constrain(leftDelayMs,  0, 500);
  rightMotorDelayMs = constrain(rightDelayMs, 0, 500);
}

// ===================================================================
// STATUS
// ===================================================================
void showMotorStatus() {
  Serial.printf("MOTOR: L=%.0f(PWM=%d) R=%.0f(PWM=%d) | delay L=%d R=%d | mode=%s\n",
                leftMotorSpeed, floatToPWM(leftMotorSpeed),
                rightMotorSpeed, floatToPWM(rightMotorSpeed),
                leftMotorDelayMs, rightMotorDelayMs,
                currentMovementMode.c_str());
}

void showPIStatus() {
  float kp, ki;
  headingController.getGains(kp, ki);
  Serial.printf("PI: Kp=%.2f Ki=%.2f dz=%.1f° offset=%.2f integral=%.4f heading=%.2f°\n",
                kp, ki, PI_DEAD_ZONE,
                headingController.getLearnedOffset(),
                headingController.getIntegral(), putaran);
}

// ===================================================================
// MAJU DENGAN PI HEADING CORRECTION
// ===================================================================
void majuDenganPI(int jarak, bool &isRunningRoute, String &agvStatus, unsigned long &lastPrintTime) {
  currentMovementMode = "forward";
  isRotating = false;

  setMotorSpeeds(baseLeftSpeed, baseRightSpeed);
  setMotorDelays(leftMotorDelayMs, rightMotorDelayMs);

  resetEncoder();
  calibrateGyro();   
  odometry.reset();
  headingController.reset();


  if (abs(initialHeadingOffset) > 0.05) {
    Serial.printf("[MAJU] heading seed: %+.2f° (akan dikoreksi PI)\n", initialHeadingOffset);
  }
  putaran     = initialHeadingOffset;
  lastPutaran = initialHeadingOffset;
  initialHeadingOffset = 0.0;   /

  isMoving       = true;
  agvStatus      = "moving_forward_adaptive_pi";
  targetDistance = jarak;
  lastPIUpdateTime = millis();

  Serial.printf("[MAJU] target=%d counts\n", jarak);

  moveForward();

  unsigned long lastOffsetReport   = millis();
  unsigned long lastOdometryUpdate = 0;

  while (isMoving) {
    updateGyro();
    jarakHalangan = readUltrasonicDistance();

    // PI correction update sesuai PI_UPDATE_INTERVAL_MS
    if (millis() - lastPIUpdateTime >= PI_UPDATE_INTERVAL_MS) {
      lastPIUpdateTime = millis();

      float currentHeading = putaran;
      bool  inDeadZone     = (abs(currentHeading) < PI_DEAD_ZONE);
      float correction     = headingController.calculate(currentHeading, inDeadZone);

      float newLeftSpeed  = baseLeftSpeed;
      float newRightSpeed = baseRightSpeed;

      if (correction > 0)      newRightSpeed = baseRightSpeed - abs(correction);
      else if (correction < 0) newLeftSpeed  = baseLeftSpeed  - abs(correction);

      newLeftSpeed  = constrain(newLeftSpeed,  50.0, 255.0);
      newRightSpeed = constrain(newRightSpeed, 50.0, 255.0);

      if (abs(newLeftSpeed - leftMotorSpeed) > 0.5 ||
          abs(newRightSpeed - rightMotorSpeed) > 0.5) {
        leftMotorSpeed  = newLeftSpeed;
        rightMotorSpeed = newRightSpeed;
        ledcWrite(0, floatToPWM(leftMotorSpeed));
        ledcWrite(3, floatToPWM(rightMotorSpeed));
      }
    }

    // Odometry update 10Hz
    if (millis() - lastOdometryUpdate >= 100) {
      odometry.updateContinuous(putaran);
      lastOdometryUpdate = millis();
    }

    // Progress print 500ms
    if (millis() - lastPrintTime > 500) {
      String mode = (abs(putaran) < PI_DEAD_ZONE) ? "DZ" : "PI";
      if (jarakHalangan == NO_OBJECT_VALUE)
        Serial.printf("[FWD] L:%ld/%d R:%ld/%d hdg:%.2f° %s\n",
                      encoderCount1, jarak, abs(encoderCount2), jarak,
                      putaran, mode.c_str());
      else
        Serial.printf("[FWD] L:%ld/%d R:%ld/%d hdg:%.2f° %s obs:%ldcm\n",
                      encoderCount1, jarak, abs(encoderCount2), jarak,
                      putaran, mode.c_str(), jarakHalangan);
      lastPrintTime = millis();
    }

    if (millis() - lastOffsetReport > 5000) {
      Serial.printf("[PI] offset=%.2f integral=%.4f\n",
                    headingController.getLearnedOffset(),
                    headingController.getIntegral());
      lastOffsetReport = millis();
    }

    if (abs(encoderCount1) >= jarak || abs(encoderCount2) >= jarak) {
      Serial.printf("[MAJU] done L:%ld R:%ld hdg:%.2f° offset:%.2f\n",
                    encoderCount1, encoderCount2, putaran,
                    headingController.getLearnedOffset());
      break;
    }

    if (isObstacleDetected()) handleObstacle(isRunningRoute, agvStatus);

    if (!isRunningRoute && agvStatus.indexOf("route") >= 0) break;

    delay(20);
  }

  currentMovementMode = "idle";
  isRotating = false;
  stopMotors();
  isMoving = false;


  {
    float prevPut     = putaran;
    int   stableCount = 0;
    unsigned long settleStart = millis();

    while (millis() - settleStart < 400) {
      if (gyroReadNeeded) { gyroReadNeeded = false; updateGyro(); }
      if (abs(putaran - prevPut) < 0.02) {
        if (++stableCount >= 8) break;   
      } else {
        stableCount = 0;
      }
      prevPut = putaran;
      delay(5);
    }

    Serial.printf("[MAJU] settle done: hdg=%.2f°\n", putaran);
  }

  odometry.updateContinuous(putaran);
  odometry.reset();
  agvStatus = isRunningRoute ? "running_route" : "idle";
}

// ===================================================================
// ROTASI
// ===================================================================
void putar(int derajat, bool &isRunningRoute, String &agvStatus, unsigned long &lastPrintTime) {
  currentMovementMode = "rotating";
  isRotating = true;

  long encoderLeftBeforeRotation  = encoderCount1;
  long encoderRightBeforeRotation = encoderCount2;

  float savedLeftSpeed  = baseLeftSpeed;
  float savedRightSpeed = baseRightSpeed;

  setMotorSpeeds(ROTATION_SPEED, ROTATION_SPEED);
  setMotorDelays(leftMotorDelayMs, rightMotorDelayMs);

  putaran = 0.0; lastPutaran = 0.0;
  resetGyroCorruptionState(derajat > 0);  
  isMoving       = true;
  agvStatus      = "rotating";
  targetRotation = derajat;
  lastGyroTime   = micros();

  unsigned long startTime = millis();
  const unsigned long MAX_ROTATION_TIME = 10000;
  float targetAbs = abs(derajat);

  float earlyStopOffset = (derajat > 0) ? EARLY_STOP_OFFSET_CW : EARLY_STOP_OFFSET_CCW;
  float earlyStopTarget = max(0.0f, targetAbs - earlyStopOffset);

  Serial.printf("[PUTAR] %d° | rot=%.0f | stopAt=%.2f° (%s)\n",
                derajat, ROTATION_SPEED, earlyStopTarget,
                (derajat > 0) ? "CW" : "CCW");

  if (derajat > 0) turnRight(); else turnLeft();

  while (isMoving) {
    if (gyroReadNeeded) { gyroReadNeeded = false; updateGyro(); }

    if (millis() - lastPrintTime > 1000) {
      Serial.printf("[ROT] %.2f/%d°\n", putaran, derajat);
      lastPrintTime = millis();
    }

    if (abs(putaran) > 360) {
      Serial.println("[PUTAR] ERR: putaran > 360");
      stopMotors(); isMoving = false; break;
    }

    float remaining = targetAbs - abs(putaran);

    if (remaining <= SLOWDOWN_ZONE && remaining > 0) {
      float slowFactor = remaining / SLOWDOWN_ZONE;
      float slowSpeed  = SLOW_SPEED_MIN + (SLOW_SPEED_MAX - SLOW_SPEED_MIN) * slowFactor;
      leftMotorSpeed = rightMotorSpeed = slowSpeed;
      if (derajat > 0) {
        ledcWrite(0, floatToPWM(slowSpeed)); ledcWrite(1, 0);
        ledcWrite(2, floatToPWM(slowSpeed)); ledcWrite(3, 0);
      } else {
        ledcWrite(0, 0); ledcWrite(1, floatToPWM(slowSpeed));
        ledcWrite(2, 0); ledcWrite(3, floatToPWM(slowSpeed));
      }
    }

    if (abs(putaran) >= earlyStopTarget) break;

    if (millis() - startTime > MAX_ROTATION_TIME) { Serial.println("[PUTAR] timeout"); break; }
    if (abs(putaran) > targetAbs + 45) { Serial.println("[PUTAR] gross overshoot"); break; }
    if (!isRunningRoute && agvStatus.indexOf("route") >= 0) break;

    delay(5);
  }

  currentMovementMode = "idle";
  isRotating = false;
  stopMotors();
  isMoving  = false;
  agvStatus = isRunningRoute ? "running_route" : "idle";

  // Active settling: tunggu putaran stabil sebelum lanjut
  {
    float prevPutaran = putaran;
    int   stableCount = 0;
    unsigned long settleStart = millis();

    while (millis() - settleStart < 500) {
      if (gyroReadNeeded) { gyroReadNeeded = false; updateGyro(); }
      if (abs(putaran - prevPutaran) < 0.05) {
        if (++stableCount >= 10) break;
      } else {
        stableCount = 0;
      }
      prevPutaran = putaran;
      delay(5);
    }
  }

  Serial.printf("[PUTAR] done target:%d° final:%.2f° err:%+.2f°\n",
                derajat, putaran, abs(putaran) - targetAbs);
    
 long deltaCountLeft  = encoderCount1 - encoderLeftBeforeRotation;
 long deltaCountRight = encoderCount2 - encoderRightBeforeRotation;
 float deltaLeftCm  =  encoderCountsToCm((float)deltaCountLeft);
 float deltaRightCm = -encoderCountsToCm((float)deltaCountRight);  
 odometry.updateAfterRotationKinematic(deltaLeftCm, deltaRightCm);

 odometry.updateAfterRotation((float)targetRotation);

  
 baseLeftSpeed  = savedLeftSpeed;
 baseRightSpeed = savedRightSpeed;
 leftMotorSpeed  = baseLeftSpeed;
 rightMotorSpeed = baseRightSpeed;
}

void updateRotation(int derajat, unsigned long &lastPrintTime) {
  updateGyro();
  if (millis() - lastPrintTime > 500) {
    Serial.printf("[ROT] %.2f/%d°\n", putaran, derajat);
    lastPrintTime = millis();
  }
  if (abs(putaran) > 360) {
    Serial.println("[PUTAR] ERR: emergency stop");
    stopMotors(); isMoving = false;
  }
  delay(2);
}

void koreksiHeading(bool &isRunningRoute, String &agvStatus, unsigned long &lastPrintTime) {
  putaran     = initialHeadingOffset;
  lastPutaran = initialHeadingOffset;

  if (abs(putaran) < KOREKSI_DEAD_ZONE) {
    Serial.printf("[KOREKSI] skip, offset=%+.2f° sudah < %.1f°\n", putaran, KOREKSI_DEAD_ZONE);
    return;
  }

  Serial.printf("[KOREKSI] start offset=%+.2f°\n", putaran);

  float savedLeftSpeed  = baseLeftSpeed;
  float savedRightSpeed = baseRightSpeed;

  currentMovementMode = "koreksi_heading";
  isRotating = true;

  unsigned long koreksiStart = millis();
  int pulseCount = 0;

  while (abs(putaran) >= KOREKSI_DEAD_ZONE) {
    if (millis() - koreksiStart > KOREKSI_TIMEOUT_MS) {
      Serial.printf("[KOREKSI] timeout setelah %d pulsa, residual=%+.2f°\n", pulseCount, putaran);
      break;
    }
    if (!isRunningRoute && agvStatus.indexOf("route") >= 0) break;

    bool needCW = (putaran < 0);
    setMotorSpeeds(KOREKSI_PWM, KOREKSI_PWM);
    if (needCW) turnRight(); else turnLeft();

    unsigned long pulseDuration = (unsigned long)constrain(
        KOREKSI_PULSE_MS_PER_DEG * abs(putaran),
        (float)KOREKSI_PULSE_MIN_MS, (float)KOREKSI_PULSE_MAX_MS);

    unsigned long pulseStart = millis();
    while (millis() - pulseStart < pulseDuration) {
      if (gyroReadNeeded) { gyroReadNeeded = false; updateGyro(); }
      delay(1);
    }
    stopMotors();
    pulseCount++;

    unsigned long settleStart = millis();
    while (millis() - settleStart < KOREKSI_SETTLE_MS) {
      if (gyroReadNeeded) { gyroReadNeeded = false; updateGyro(); }
      delay(1);
    }

    Serial.printf("[KOREKSI] pulse %d: %+.2f°\n", pulseCount, putaran, pulseDuration);
  }

  if (abs(putaran) < KOREKSI_DEAD_ZONE) {
    Serial.printf("[KOREKSI] done, residual=%+.2f° (%d pulsa, %lums)\n",
                  putaran, pulseCount, millis() - koreksiStart);
  }

  initialHeadingOffset = putaran;   

  baseLeftSpeed  = savedLeftSpeed;
  baseRightSpeed = savedRightSpeed;
  leftMotorSpeed  = baseLeftSpeed;
  rightMotorSpeed = baseRightSpeed;
  currentMovementMode = "idle";
  isRotating = false;
}

// ===================================================================
// OBSTACLE HANDLER — berhenti, tunggu clear, lanjut
// ===================================================================
void handleObstacle(bool &isRunningRoute, String &agvStatus) {
  float savedL = leftMotorSpeed,  savedR = rightMotorSpeed;
  int savedDL  = leftMotorDelayMs, savedDR = rightMotorDelayMs;

  Serial.printf("[OBS] detected at %ld cm\n", jarakHalangan);
  stopMotors();
  agvStatus = "obstacle_detected";

  while (isObstacleDetected()) {
    jarakHalangan = readUltrasonicDistance();
    Serial.printf("[OBS] waiting... %s\n",
                  jarakHalangan == NO_OBJECT_VALUE ? "---" : String(jarakHalangan).c_str());
    delay(500);
  }

  leftMotorSpeed = savedL; rightMotorSpeed = savedR;
  leftMotorDelayMs = savedDL; rightMotorDelayMs = savedDR;
  setMotorSpeeds(leftMotorSpeed, rightMotorSpeed);
  setMotorDelays(leftMotorDelayMs, rightMotorDelayMs);

  Serial.println("[OBS] cleared, resuming");
  agvStatus = isRunningRoute ? "running_route" : "moving_forward_adaptive_pi";
  moveForward();
}

// ===================================================================
// EKSEKUSI RUTE — iterasi setiap TitikRute dan jalankan maju/putar
// ===================================================================
void jalankanRute(const TitikRute* rute, int jumlahTitik, bool &isRunningRoute,
                  int &currentRouteIndex, int &currentRouteStep, String &lastCommand,
                  String &agvStatus, unsigned long &lastPrintTime) {
  isRunningRoute = true;
  resetArrivalNotification();

  Serial.printf("[RUTE] start %d steps\n", jumlahTitik);

  for (int i = 0; i < jumlahTitik && isRunningRoute; i++) {
    currentRouteStep = i;
    lastCommand = (rute[i].jarak > 0) ? "maju" : "putar";
    agvStatus   = "running_route_" + String(currentRouteIndex) + "_step_" + String(i);

    Serial.printf("[RUTE] %d/%d: ", i + 1, jumlahTitik);

    if (rute[i].jarak > 0) {

      Serial.printf("maju %d counts\n", rute[i].jarak);
      majuDenganPI(rute[i].jarak, isRunningRoute, agvStatus, lastPrintTime);

    } else if (rute[i].derajat != 0) {

      // ---------------------------------------------------------------
      // LANGKAH PUTAR
      // ---------------------------------------------------------------
      Serial.printf("putar %d°\n", rute[i].derajat);

      float preRotationError = putaran;
      if (abs(preRotationError) > 0.05) {
        Serial.printf("[NAV] pre-rot: %.2f° (maju drift + braking)\n", preRotationError);
      }

      putar(rute[i].derajat, isRunningRoute, agvStatus, lastPrintTime);

      float rotationError = putaran - (float)rute[i].derajat;

      initialHeadingOffset = preRotationError + rotationError;

      Serial.printf("[NAV] heading seed: %+.2f° (pre=%+.2f° rot=%+.2f°)\n",
                    initialHeadingOffset, preRotationError, rotationError);
      koreksiHeading(isRunningRoute, agvStatus, lastPrintTime);
    }

    if (!isRunningRoute) { Serial.println("[RUTE] stopped"); break; }


    {
      unsigned long settleStart = millis();
      while (millis() - settleStart < 800) {
        if (gyroReadNeeded) { gyroReadNeeded = false; updateGyro(); }
        delay(5);
      }
    }
  }

  isRunningRoute = false;

  if (currentRouteStep >= jumlahTitik - 1) {
    if (currentRouteIndex > 0 && currentRouteIndex < 7) {
      notifyArrival(currentRouteIndex);
      Serial.printf("[RUTE] arrived route %d\n", currentRouteIndex);
      return;
    }
    agvStatus = "idle";
  } else {
    agvStatus = "stopped";
  }
}


void testMotor() {
  Serial.printf("[TEST] L=%.0f(PWM=%d) R=%.0f(PWM=%d)\n",
                leftMotorSpeed, floatToPWM(leftMotorSpeed),
                rightMotorSpeed, floatToPWM(rightMotorSpeed));
  setMotorSpeeds(leftMotorSpeed, rightMotorSpeed);
  setMotorDelays(leftMotorDelayMs, rightMotorDelayMs);
  resetEncoder();
  moveForward();

  unsigned long startTime = millis();
  while (millis() - startTime < 3000) {
    Serial.printf("[TEST] L=%ld R=%ld diff=%ld\n",
                  encoderCount1, encoderCount2,
                  abs(encoderCount1 - abs(encoderCount2)));
    delay(500);
  }
  stopMotors();
  Serial.printf("[TEST] done L=%ld R=%ld diff=%ld\n",
                encoderCount1, encoderCount2,
                abs(encoderCount1 - abs(encoderCount2)));
}