#ifndef ROUTE_CONVERTER_H
#define ROUTE_CONVERTER_H

#include <Arduino.h>
#include "config.h"
#include "map.h"
#include "astar.h"
#include "rute.h"

// Hasil konversi path grid ke instruksi motor
struct ConvertedRoute {
  TitikRute* steps;      // Array langkah (rotate + move)
  int        stepCount;
  float      totalDistance;  // Total jarak dalam cm
  bool       success;

  ConvertedRoute() : steps(nullptr), stepCount(0), totalDistance(0), success(false) {}
  // Caller wajib delete[] steps setelah selesai menyalin data
};

enum Direction {
  DIR_NONE  = -1,
  DIR_UP    = 0,   // -Y
  DIR_DOWN  = 1,   // +Y
  DIR_LEFT  = 2,   // -X
  DIR_RIGHT = 3    // +X
};

// ===================================================================
// RouteConverter — mengubah grid path dari A* menjadi array TitikRute.
//
// Proses:
// 1. Iterasi setiap pasang titik berurutan untuk dapatkan arah segmen
// 2. Hitung rotasi dari heading saat ini ke arah segmen (lookup table)
// 3. Gabungkan sel-sel berurutan searah menjadi satu langkah maju
// ===================================================================
class RouteConverter {
private:
  Direction currentDirection;

public:
  RouteConverter();

  // Konversi path ke TitikRute. startDirection = heading awal AGV.
  ConvertedRoute convertPath(const GridPoint* path, int pathLength,
                             Direction startDirection = DIR_RIGHT);

  // Hitung derajat rotasi dari oldDir ke newDir. Positif=CW, negatif=CCW.
  int calculateRotation(Direction oldDir, Direction newDir);

  Direction getDirection(const GridPoint& from, const GridPoint& to);
  void printRoute(const ConvertedRoute& route);

private:
  void simplifyPath(const GridPoint* path, int pathLength,
                    GridPoint*& simplified, int& simplifiedLength);
};

#endif // ROUTE_CONVERTER_H