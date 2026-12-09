#ifndef ODOMETRY_TRACKER_H
#define ODOMETRY_TRACKER_H

#include <Arduino.h>
#include "config.h"
#include "route_converter.h"
#include "sensor.h"

// ===================================================================
// OdometryTracker — continuous position tracking AGV.
//
// Posisi dihitung dari delta encoder (jarak) dan heading dari gyro.
// Gyro angle < 10° dianggap drift navigasi → digunakan untuk koreksi.
// Gyro angle ≥ 10° dianggap gerakan rotasi → diabaikan untuk posisi.
//
// Output ke Serial (dibaca Python visualizer):
// ACTUAL_POS:x_cm,y_cm,base_heading,gyro_deviation,eff_heading,enc1,enc2
// ===================================================================
class OdometryTracker {
private:
  float currentX_cm, currentY_cm;
  float currentHeading_deg;    // 0°=UP, 90°=RIGHT, 180°=DOWN, 270°=LEFT
  long  lastEncoderLeft, lastEncoderRight;
  unsigned long lastUpdateTime;

public:
  OdometryTracker();

  // Inisialisasi posisi dari koordinat grid dan heading awal
  void init(int gridX, int gridY, Direction heading);

  // Update posisi secara kontinu. Dipanggil tiap loop saat maju.
  void updateContinuous(float currentGyroAngle);

  // Update heading setelah rotasi selesai
  void updateAfterRotation(float plannedDegrees);

  void updateAfterRotationKinematic(float deltaLeftCm, float deltaRightCm);

  // Cetak posisi ke Serial dalam format ACTUAL_POS untuk Python visualizer
  void logPositionWithGyro() const;

  // Reset encoder reference (posisi tidak berubah)
  void reset();

  GridPoint getCurrentGridPos() const;
};

extern OdometryTracker odometry;

#endif // ODOMETRY_TRACKER_H