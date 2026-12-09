#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include "rute.h"

// ===== PIN MOTOR =====
extern const int R_EN1, L_EN1, RPWM1, LPWM1;
extern const int R_EN2, L_EN2, RPWM2, LPWM2;

// ===== PWM CONFIG =====
extern const int PWM_RESOLUTION_BITS;
extern const int PWM_MAX_VALUE;
extern const int PWM_FREQUENCY;

// ===== STATE MOTOR =====
extern float leftMotorSpeed, rightMotorSpeed;
extern float baseLeftSpeed, baseRightSpeed;
extern bool isMoving, isRotating;
extern volatile long encoderCount1, encoderCount2;
extern int targetRotation;
extern int leftMotorDelayMs, rightMotorDelayMs;
extern String currentMovementMode;

// ===================================================================
// initialHeadingOffset — heading seed untuk majuDenganPI().
// ===================================================================
extern float initialHeadingOffset;

// ===================================================================
// HeadingPI — PI controller untuk heading correction saat maju lurus.
// ===================================================================
class HeadingPI {
private:
  float Kp, Ki;
  float setpoint, integral, lastError, maxOutput, maxIntegral;
  unsigned long lastTime;

public:
  HeadingPI(float kp, float ki, float maxOut)
    : Kp(kp), Ki(ki), setpoint(0.0), integral(0.0),
      lastError(0.0), maxOutput(maxOut), maxIntegral(maxOut / ki) {
    lastTime = millis();
  }

  // Hitung koreksi PWM. inDeadZone=true → hanya I term aktif.
  float calculate(float currentHeading, bool inDeadZone) {
    unsigned long now = millis();
    float dt = (now - lastTime) / 1000.0;
    if (dt < 0.001) return Ki * integral;

    float error = setpoint - currentHeading;
    float P = inDeadZone ? 0.0 : (Kp * error);

    integral += error * dt;
    integral  = constrain(integral, -maxIntegral, maxIntegral);

    float output = P + Ki * integral;
    lastError = error;
    lastTime  = now;
    return constrain(output, -maxOutput, maxOutput);
  }

  void reset() {
    integral = 0.0; lastError = 0.0; setpoint = 0.0;
    lastTime = millis();
  }

  float getLearnedOffset() const { return Ki * integral; }
  float getIntegral()      const { return integral; }
  void  getGains(float &kp, float &ki) const { kp = Kp; ki = Ki; }
};

extern HeadingPI headingController;

extern const float PI_DEAD_ZONE;
extern const float PI_UPDATE_INTERVAL_MS;
extern unsigned long lastPIUpdateTime;

// ===== FUNCTIONS =====
int  floatToPWM(float speed);

void initMotorPins();
void moveForward();
void turnRight();
void turnLeft();
void stopMotorsHardware();
void stopMotors();

void setLeftMotorSpeed(float speed);
void setRightMotorSpeed(float speed);
void setMotorSpeeds(float leftSpeed, float rightSpeed);
void setMotorDelays(int leftDelayMs, int rightDelayMs);

// Overload int untuk backward compatibility
void setLeftMotorSpeed(int speed);
void setRightMotorSpeed(int speed);
void setMotorSpeeds(int leftSpeed, int rightSpeed);

void showMotorStatus();
void showPIStatus();
void testMotor();

// Maju lurus dengan PI heading correction sampai encoder target tercapai
void majuDenganPI(int jarak, bool &isRunningRoute, String &agvStatus, unsigned long &lastPrintTime);
// Rotasi ke sudut target dengan slowdown zone dan early stop
void putar(int derajat, bool &isRunningRoute, String &agvStatus, unsigned long &lastPrintTime);
void koreksiHeading(bool &isRunningRoute, String &agvStatus, unsigned long &lastPrintTime);

void updateRotation(int derajat, unsigned long &lastPrintTime);
void handleObstacle(bool &isRunningRoute, String &agvStatus);
void jalankanRute(const TitikRute* rute, int jumlahTitik,
                  bool &isRunningRoute, int &currentRouteIndex,
                  int &currentRouteStep, String &lastCommand,
                  String &agvStatus, unsigned long &lastPrintTime);

#endif