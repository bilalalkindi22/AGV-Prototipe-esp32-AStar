#include "route_converter.h"

RouteConverter::RouteConverter() : currentDirection(DIR_RIGHT) {}

ConvertedRoute RouteConverter::convertPath(const GridPoint* path, int pathLength,
                                           Direction startDirection) {
  ConvertedRoute result;

  if (path == nullptr || pathLength < 2) {
    Serial.println("[RC] invalid path input");
    return result;
  }

  currentDirection = startDirection;

  const int MAX_STEPS = pathLength * 2;
  TitikRute* tempSteps = new TitikRute[MAX_STEPS];
  if (!tempSteps) { Serial.println("[RC] alloc failed"); return result; }

  int stepCount = 0;
  float totalDistance = 0.0;
  int i = 0;

  while (i < pathLength - 1) {
    Direction segmentDir = getDirection(path[i], path[i + 1]);

    if (segmentDir == DIR_NONE) { i++; continue; }

    // Tambah langkah rotasi jika arah berubah
    int rotation = calculateRotation(currentDirection, segmentDir);
    if (rotation != 0) {
      tempSteps[stepCount++] = {0, rotation};
      currentDirection = segmentDir;
    }

    // Gabungkan sel-sel berurutan dengan arah yang sama
    int moveCount = 1, j = i + 1;
    while (j < pathLength - 1 && getDirection(path[j], path[j + 1]) == segmentDir) {
      moveCount++; j++;
    }

    tempSteps[stepCount++] = {(int)(moveCount * ENCODER_COUNTS_PER_CELL), 0};
    totalDistance += moveCount * CELL_SIZE_CM;
    i = j;
  }

  if (stepCount > 0) {
    result.steps = new TitikRute[stepCount];
    if (!result.steps) {
      Serial.println("[RC] final alloc failed");
      delete[] tempSteps;
      return result;
    }
    for (int k = 0; k < stepCount; k++) result.steps[k] = tempSteps[k];
    result.stepCount     = stepCount;
    result.totalDistance = totalDistance;
    result.success       = true;
  }

  delete[] tempSteps;
  return result;
}

// Lookup table rotasi: rotationTable[from][to] = derajat
// Positif = CW, negatif = CCW. Urutan enum: UP=0, DOWN=1, LEFT=2, RIGHT=3
int RouteConverter::calculateRotation(Direction oldDir, Direction newDir) {
  if (oldDir == newDir) return 0;
  static const int rotationTable[4][4] = {
    //         UP   DOWN  LEFT  RIGHT
    /* UP    */ {  0,  180,  -90,   90 },
    /* DOWN  */ {180,    0,   90,  -90 },
    /* LEFT  */ { 90,  -90,    0,  180 },
    /* RIGHT */ {-90,   90, -180,    0 }
  };
  return rotationTable[(int)oldDir][(int)newDir];
}

Direction RouteConverter::getDirection(const GridPoint& from, const GridPoint& to) {
  int dx = to.x - from.x, dy = to.y - from.y;
  if (abs(dx) + abs(dy) != 1) return DIR_NONE;
  if (dx ==  1) return DIR_RIGHT;
  if (dx == -1) return DIR_LEFT;
  if (dy ==  1) return DIR_DOWN;
  if (dy == -1) return DIR_UP;
  return DIR_NONE;
}

void RouteConverter::printRoute(const ConvertedRoute& route) {
  if (!route.success || !route.steps) { Serial.println("[RC] no route"); return; }
  Serial.printf("[RC] %d steps | %.0fcm\n", route.stepCount, route.totalDistance);
  for (int i = 0; i < route.stepCount; i++) {
    if (route.steps[i].derajat != 0)
      Serial.printf("  [%d] rotate %d°\n", i + 1, route.steps[i].derajat);
    if (route.steps[i].jarak != 0)
      Serial.printf("  [%d] move %d counts (%.0fcm)\n",
                    i + 1, route.steps[i].jarak,
                    encoderCountsToCm(route.steps[i].jarak));
  }
}