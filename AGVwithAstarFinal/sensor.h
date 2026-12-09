#ifndef SENSOR_H
#define SENSOR_H

#include <Arduino.h>
#include <Wire.h>
#include "MPU6050.h"

// ===== PIN DEFINITIONS =====
extern const int ENCODER_A1, ENCODER_B1;
extern const int ENCODER_A2, ENCODER_B2;
extern const int TRIG_PIN, ECHO_PIN;

// ===== CONSTANTS =====
extern const float GYRO_SENSITIVITY;   // LSB/(°/s) untuk range ±250°/s
extern const float THRESHOLD_DEGREES;  // Filter noise gyro (°/s)
extern const unsigned long DEBOUNCE_TIME;
extern const int OBSTACLE_DISTANCE;    // Jarak minimum sebelum AGV berhenti (cm)
extern const int MAX_VALID_DISTANCE;   // Batas atas jarak ultrasonic valid (cm)
extern const int MIN_VALID_DISTANCE;   // Batas bawah jarak ultrasonic valid (cm)
extern const int NO_OBJECT_VALUE;      // Return value jika tidak ada objek terdeteksi

// ===== GLOBAL VARIABLES =====
extern volatile long encoderCount1, encoderCount2;
extern volatile unsigned long lastTimeA1, lastTimeB1;
extern volatile unsigned long lastTimeA2, lastTimeB2;
extern bool isEncoderActive;

extern MPU6050 mpu;
extern float putaran;       // Akumulasi sudut rotasi dari gyro (derajat)
extern float lastPutaran;
extern unsigned long lastGyroTime;

extern long jarakHalangan;  // Jarak objek terdekat dari ultrasonic (cm)

// ISR timer flag — di-set setiap 5ms oleh hardware timer untuk sampling gyro
extern volatile bool gyroReadNeeded;
extern hw_timer_t* gyroTimer;

// ===== FUNCTIONS =====
void initEncoderPins();
void initUltrasonicSensor();
void initMPU6050();
void initGyroTimer();

void updateSensors(unsigned long &lastPrintTime, unsigned long PRINT_INTERVAL);
void resetEncoder();
void calibrateGyro();
void updateGyro();           // Integrasikan gyro rate ke variabel putaran
long readUltrasonicDistance();
bool isObstacleDetected();

void IRAM_ATTR readEncoder1A();
void IRAM_ATTR readEncoder1B();
void IRAM_ATTR readEncoder2A();
void IRAM_ATTR readEncoder2B();

#endif