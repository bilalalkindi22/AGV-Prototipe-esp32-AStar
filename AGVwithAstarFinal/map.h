#ifndef MAP_H
#define MAP_H

#include <Arduino.h>
#include "config.h"

// Koordinat grid pada peta
struct GridPoint {
  int x, y;
  GridPoint() : x(0), y(0) {}
  GridPoint(int _x, int _y) : x(_x), y(_y) {}
  bool operator==(const GridPoint& o) const { return x == o.x && y == o.y; }
  bool operator!=(const GridPoint& o) const { return !(*this == o); }
};

// ===================================================================
// Map — representasi grid gedung Digital Center UNNES (78×17 sel).
// Data peta disimpan di PROGMEM untuk menghemat RAM ESP32.
// Nilai sel: 0=obstacle, 1=path, 2=start, 3-12=destinasi.
// ===================================================================
class Map {
private:
  static const uint8_t mapData[GRID_HEIGHT][GRID_WIDTH] PROGMEM;

  GridPoint startPosition;

  struct DestinationInfo {
    int cellValue;
    GridPoint position;
    bool found;
  };
  DestinationInfo destinations[10];
  int destinationCount;

public:
  Map();

  int   getCellValue(int x, int y) const;
  int   getCellValue(const GridPoint& point) const;
  bool  isWalkable(int x, int y) const;
  bool  isWalkable(const GridPoint& point) const;
  bool  isValid(int x, int y) const;
  bool  isValid(const GridPoint& point) const;

  GridPoint getStartPosition() const;

  // Cari posisi destinasi berdasarkan nilai sel (3-12). Return false jika tidak ditemukan.
  bool findDestination(int cellValue, GridPoint& outPoint) const;

  // Isi array neighbors dengan sel-sel walkable yang bersebelahan. Return jumlah tetangga.
  int getNeighbors(const GridPoint& point, GridPoint* neighbors) const;

  int   manhattanDistance(const GridPoint& a, const GridPoint& b) const;
  float euclideanDistance(const GridPoint& a, const GridPoint& b) const;

  void printMapSection(const GridPoint& center, int radius) const;
  void printFullMap() const;
  void printMapInfo() const;

private:
  void initializeDestinations();
  void findStartPosition();
};

extern Map globalMap;

#endif // MAP_H