#include "sensor.h"

// ===== PIN DEFINITIONS =====
const int ENCODER_A1 = 4,  ENCODER_B1 = 15;
const int ENCODER_A2 = 18, ENCODER_B2 = 19;
const int TRIG_PIN = 33, ECHO_PIN = 32;

// ===== CONSTANTS =====
const float GYRO_SENSITIVITY  = 131.0;   
const float THRESHOLD_DEGREES = 0.0;     
const unsigned long DEBOUNCE_TIME = 200000; 
const int OBSTACLE_DISTANCE   = 10;
const int MAX_VALID_DISTANCE  = 400;
const int MIN_VALID_DISTANCE  = 2;
const int NO_OBJECT_VALUE     = 999;

// ===== GLOBAL VARIABLES =====
volatile long encoderCount1 = 0, encoderCount2 = 0;
volatile unsigned long lastTimeA1 = 0, lastTimeB1 = 0;
volatile unsigned long lastTimeA2 = 0, lastTimeB2 = 0;
bool isEncoderActive = true;

MPU6050 mpu;
float putaran     = 0.0;
float lastPutaran = 0.0;
unsigned long lastGyroTime = 0;

long jarakHalangan = 0;

volatile bool gyroReadNeeded = false;
hw_timer_t* gyroTimer = NULL;

// ===== I2C CORRUPTION DETECTION =====
extern bool isRotating;
static int16_t lastValidGx  = 0;  
static int16_t fullSpeedGx  = 0;   
static int     zeroReadCount = 0;

static const int16_t CORRUPT_THRESHOLD    = 500;
static const int16_t FULL_SPEED_THRESHOLD = 3500;
static const float   CORRUPT_RATIO        = 3.0;

// ===================================================================
// ISR: Set flag setiap 5ms. I2C tidak boleh dipanggil dari ISR.
// ===================================================================
void IRAM_ATTR onGyroTimer() {
  gyroReadNeeded = true;
}

// Hardware timer ESP32 untuk sampling gyro 200Hz (5ms interval)
void initGyroTimer() {
  gyroTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(gyroTimer, &onGyroTimer, true);
  timerAlarmWrite(gyroTimer, 5000, true);
  timerAlarmEnable(gyroTimer);
  Serial.println("[OK] Gyro timer: 200Hz");
}

// ===================================================================
// INISIALISASI
// ===================================================================
void initEncoderPins() {
  pinMode(ENCODER_A1, INPUT_PULLUP); pinMode(ENCODER_B1, INPUT_PULLUP);
  pinMode(ENCODER_A2, INPUT_PULLUP); pinMode(ENCODER_B2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A1), readEncoder1A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B1), readEncoder1B, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A2), readEncoder2A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B2), readEncoder2B, CHANGE);
  resetEncoder();
}

void initUltrasonicSensor() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
}

void initMPU6050() {
  Wire.begin(13, 21);
  Wire.setClock(100000);  
  mpu.initialize();
  if (mpu.testConnection()) {
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
    calibrateGyro();
    Serial.println("[OK] MPU6050 ready");
  } else {
    Serial.println("[ERR] MPU6050 connection failed!");
    while (1) delay(10);
  }
  lastGyroTime = micros();
}

// ===================================================================
// SENSOR UPDATE
// ===================================================================

void updateSensors(unsigned long &lastPrintTime, unsigned long PRINT_INTERVAL) {
  if (millis() - lastPrintTime > PRINT_INTERVAL) {
    jarakHalangan = readUltrasonicDistance();
    updateGyro();
    if (jarakHalangan == NO_OBJECT_VALUE) {
      Serial.printf("ENC1:%ld ENC2:%ld DIST:--- ROT:%.2f\r\n",
                    encoderCount1, encoderCount2, putaran);
    } else {
      Serial.printf("ENC1:%ld ENC2:%ld DIST:%ld ROT:%.2f\r\n",
                    encoderCount1, encoderCount2, jarakHalangan, putaran);
    }
    lastPrintTime = millis();
  }
}

void resetEncoder() {
  encoderCount1 = 0;
  encoderCount2 = 0;
}

void calibrateGyro() {
  mpu.CalibrateGyro(6);
  putaran      = 0.0;
  lastPutaran  = 0.0;
  lastGyroTime = micros();
}

void resetGyroCorruptionState(bool isCW) {
  
  int16_t bootRef = (abs(fullSpeedGx) > abs(lastValidGx)) ? fullSpeedGx : lastValidGx;

  if (bootRef != 0) {
    bool prevWasCW = (bootRef < 0);
    if (prevWasCW != isCW) bootRef = -bootRef;  
    lastValidGx = bootRef;
  }
  zeroReadCount = 0;
}

void updateGyro() {
  int16_t gx, gy, gz;
  unsigned long currentTime = micros();
  float deltaTime = (currentTime - lastGyroTime) / 1000000.0;
  lastGyroTime = currentTime;

  if (deltaTime < 0.0 || deltaTime > 0.5) {
    lastGyroTime = micros();
    return;
  }
  mpu.getRotation(&gx, &gy, &gz);
  bool allZero = (gx == 0 && gy == 0 && gz == 0);
  int16_t thresholdRef = (abs(fullSpeedGx) > CORRUPT_THRESHOLD) ? fullSpeedGx : lastValidGx;
  bool nearZero = isRotating &&
                  abs(thresholdRef) > CORRUPT_THRESHOLD &&
                  (abs(gx) < CORRUPT_THRESHOLD ||
                  abs(gx) < (int16_t)(abs(thresholdRef) / CORRUPT_RATIO));
  if ((allZero || nearZero) && isRotating && lastValidGx != 0) {
    int16_t originalGx = gx;
    gx = lastValidGx;
    zeroReadCount++;
    if (zeroReadCount == 1 || zeroReadCount % 20 == 0) {
      Serial.printf("[GYRO] corrupt x%d gx:%d->%d\n", zeroReadCount, originalGx, lastValidGx);
    }
  } 
  else {
    zeroReadCount = 0;
    if (abs(gx) > CORRUPT_THRESHOLD) {
      bool sameSign = (lastValidGx == 0) || ((gx > 0) == (lastValidGx > 0));
      if (sameSign) {
        if (abs(gx) > FULL_SPEED_THRESHOLD) {
          lastValidGx = gx;
          fullSpeedGx = gx;
        }
      } else if (isRotating && lastValidGx != 0) {
        gx = lastValidGx;
      }
    }
  }
  float gyroRate = -(float)gx / GYRO_SENSITIVITY;
  if (abs(gyroRate) > THRESHOLD_DEGREES) {
    putaran += gyroRate * deltaTime;
  }
  lastPutaran = putaran;
}

long readUltrasonicDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  if (duration == 0) return NO_OBJECT_VALUE;

  long distance = duration * 0.034 / 2;
  if (distance < MIN_VALID_DISTANCE || distance > MAX_VALID_DISTANCE) return NO_OBJECT_VALUE;
  return distance;
}

bool isObstacleDetected() {
  return (jarakHalangan != NO_OBJECT_VALUE && jarakHalangan <= OBSTACLE_DISTANCE);
}

void IRAM_ATTR readEncoder1A() {
  if (isEncoderActive && micros() - lastTimeA1 > DEBOUNCE_TIME) {
    encoderCount1 += (digitalRead(ENCODER_A1) == digitalRead(ENCODER_B1)) ? 1 : -1;
    lastTimeA1 = micros();
  }
}
void IRAM_ATTR readEncoder1B() {
  if (isEncoderActive && micros() - lastTimeB1 > DEBOUNCE_TIME) {
    encoderCount1 += (digitalRead(ENCODER_B1) == digitalRead(ENCODER_A1)) ? -1 : 1;
    lastTimeB1 = micros();
  }
}
void IRAM_ATTR readEncoder2A() {
  if (isEncoderActive && micros() - lastTimeA2 > DEBOUNCE_TIME) {
    encoderCount2 += (digitalRead(ENCODER_A2) == digitalRead(ENCODER_B2)) ? 1 : -1;
    lastTimeA2 = micros();
  }
}
void IRAM_ATTR readEncoder2B() {
  if (isEncoderActive && micros() - lastTimeB2 > DEBOUNCE_TIME) {
    encoderCount2 += (digitalRead(ENCODER_B2) == digitalRead(ENCODER_A2)) ? -1 : 1;
    lastTimeB2 = micros();
  }
}