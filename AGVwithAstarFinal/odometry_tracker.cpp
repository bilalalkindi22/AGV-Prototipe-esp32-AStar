#include "odometry_tracker.h"

OdometryTracker odometry;

OdometryTracker::OdometryTracker()
  : currentX_cm(0), currentY_cm(0), currentHeading_deg(0),
    lastEncoderLeft(0), lastEncoderRight(0), lastUpdateTime(0) {}

void OdometryTracker::init(int gridX, int gridY, Direction heading) {
  currentX_cm = (gridX + 0.5) * CELL_SIZE_CM;
  currentY_cm = (gridY + 0.5) * CELL_SIZE_CM;

  switch(heading) {
    case DIR_UP:    currentHeading_deg = 0.0;   break;
    case DIR_RIGHT: currentHeading_deg = 90.0;  break;
    case DIR_DOWN:  currentHeading_deg = 180.0; break;
    case DIR_LEFT:  currentHeading_deg = 270.0; break;
    default:        currentHeading_deg = 0.0;   break;
  }

  lastEncoderLeft  = encoderCount1;
  lastEncoderRight = encoderCount2;
  lastUpdateTime   = millis();

  Serial.printf("[ODO] init: (%.1f,%.1f)cm hdg:%.1f°\n",
                currentX_cm, currentY_cm, currentHeading_deg);
  logPositionWithGyro();
}

void OdometryTracker::updateContinuous(float currentGyroAngle) {
  unsigned long now = millis();
  if (now - lastUpdateTime < 100) return;  

  long currentEncLeft  = encoderCount1;
  long currentEncRight = encoderCount2;
  long deltaLeft  = currentEncLeft  - lastEncoderLeft;
  long deltaRight = currentEncRight - lastEncoderRight;

  bool hasMovement  = (abs(deltaLeft) >= 1 || abs(deltaRight) >= 1);
  bool forcedUpdate = (now - lastUpdateTime >= 500);

  if (!hasMovement && !forcedUpdate) return;

  if (hasMovement) {
    float distanceCm = encoderCountsToCm((abs(deltaLeft) + abs(deltaRight)) / 2.0);
    float headingForPosition;

    if (abs(currentGyroAngle) < 10.0) {
      
      headingForPosition = currentHeading_deg + currentGyroAngle;
      if (abs(currentGyroAngle) > 0.5)
        Serial.printf("[Odometry] Using gyro correction: %.2f°\n", currentGyroAngle);
    } else {
      
      headingForPosition = currentHeading_deg;
      Serial.printf("[Odometry] Filtering rotation: gyro=%.2f°, using base heading=%.2f°\n",
                    currentGyroAngle, currentHeading_deg);
    }

    while (headingForPosition < 0)   headingForPosition += 360.0;
    while (headingForPosition >= 360) headingForPosition -= 360.0;

    float headingRad = headingForPosition * DEG_TO_RAD;
    currentX_cm += distanceCm * sin(headingRad);
    currentY_cm += distanceCm * (-cos(headingRad));

    if (distanceCm > 0.5)
      Serial.printf("[Odometry] Moved %.2fcm at %.1f° → ΔX=%.2f, ΔY=%.2f\n",
                    distanceCm, headingForPosition,
                    distanceCm * sin(headingRad),
                    distanceCm * (-cos(headingRad)));

    lastEncoderLeft  = currentEncLeft;
    lastEncoderRight = currentEncRight;
  }

  lastUpdateTime = now;
  logPositionWithGyro();
}

void OdometryTracker::updateAfterRotation(float actualDegrees) {
  currentHeading_deg += actualDegrees;
  while (currentHeading_deg < 0)    currentHeading_deg += 360.0;
  while (currentHeading_deg >= 360) currentHeading_deg -= 360.0;

  Serial.printf("[ODO] heading=%.1f° (rotated %.0f°)\n", currentHeading_deg, actualDegrees);

  lastEncoderLeft  = encoderCount1;
  lastEncoderRight = encoderCount2;
  lastUpdateTime   = millis();

  logPositionWithGyro();
}

void OdometryTracker::updateAfterRotationKinematic(float deltaLeftCm, float deltaRightCm) {
  float deltaTheta  = (deltaLeftCm - deltaRightCm) / WHEELBASE_CM;  
  float deltaCenter = (deltaLeftCm + deltaRightCm) / 2.0;            

  float dxLocal, dyLocal;
  if (abs(deltaTheta) > 0.0001) {
    float radius = deltaCenter / deltaTheta;
    dxLocal = radius * sin(deltaTheta);
    dyLocal = radius * (1.0 - cos(deltaTheta));
  } else {
    dxLocal = deltaCenter;   
    dyLocal = 0.0;
  }

  
  float headingRad = currentHeading_deg * DEG_TO_RAD;
  float dxGlobal = dxLocal * sin(headingRad) + dyLocal * cos(headingRad);
  float dyGlobal = dxLocal * (-cos(headingRad)) + dyLocal * sin(headingRad);

  currentX_cm += dxGlobal;
  currentY_cm += dyGlobal;

  if (abs(dxGlobal) > 0.0 || abs(dyGlobal) > 0.0) {
    Serial.printf("[ODO-KIN] dL=%.2fcm dR=%.2fcm dTheta=%.3frad -> geser ΔX=%.2f ΔY=%.2f\n",
                  deltaLeftCm, deltaRightCm, deltaTheta, dxGlobal, dyGlobal);
  }
}

void OdometryTracker::logPositionWithGyro() const {
  float effectiveHeading = currentHeading_deg + putaran;
  while (effectiveHeading < 0)    effectiveHeading += 360.0;
  while (effectiveHeading >= 360) effectiveHeading -= 360.0;

  Serial.printf("ACTUAL_POS:%.2f,%.2f,%.2f,%.2f,%.2f,%ld,%ld\n",
                currentX_cm, currentY_cm,
                currentHeading_deg, putaran, effectiveHeading,
                encoderCount1, encoderCount2);
}

void OdometryTracker::reset() {
  lastEncoderLeft  = encoderCount1;
  lastEncoderRight = encoderCount2;
  lastUpdateTime   = millis();
  Serial.println("[ODO] reset (position unchanged)");
}

GridPoint OdometryTracker::getCurrentGridPos() const {
  int gridX = constrain((int)round(currentX_cm / CELL_SIZE_CM), 0, GRID_WIDTH  - 1);
  int gridY = constrain((int)round(currentY_cm / CELL_SIZE_CM), 0, GRID_HEIGHT - 1);
  return GridPoint(gridX, gridY);
}