#ifndef NAVIGASI_ASTAR_H
#define NAVIGASI_ASTAR_H

#include <Arduino.h>
#include "config.h"
#include "map.h"
#include "astar.h"
#include "route_converter.h"

// Hasil perencanaan rute lengkap — route tersimpan di static buffer
struct NavigationResult {
  TitikRute route[MAX_ROUTE_STEPS];
  int  stepCount;
  bool success;
  String errorMessage;

  int  pathLength;        // Panjang path grid (jumlah sel)
  float pathDistanceCm;   // Total jarak fisik (cm)
  int  nodesExplored;     // Jumlah node A* yang dieksplorasi
  unsigned long planTimeMs;       // Total waktu planRoute: A* + konversi (millis)
  unsigned long generatePathUs;   // Waktu murni komputasi A* findPath (mikrodetik)

  NavigationResult() : stepCount(0), success(false),
                       pathLength(0), pathDistanceCm(0),
                       nodesExplored(0), planTimeMs(0),
                       generatePathUs(0) {}
};

class AStarNavigation {
private:
  Map*           map;
  AStar*         pathfinder;
  RouteConverter* converter;
  Direction      currentHeading;

  // --- State tracking waktu ---
  unsigned long  travelStartMs;       // Timestamp millis() saat perjalanan dimulai
  unsigned long  lastTravelTimeMs;    // Waktu tempuh AGV terakhir (ms)
  bool           travelTimerActive;   // True selama timer perjalanan berjalan
  unsigned long  lastGeneratePathUs;  // Waktu generate path A* terakhir (mikrodetik)

  const char* getDirectionName(Direction dir) const;

public:
  AStarNavigation();
  ~AStarNavigation();

  void begin();

  // Rencanakan rute ke destinasi berdasarkan cell value (3-12)
  NavigationResult planToDestination(int destCellValue);

  // Rencanakan rute antara dua titik grid
  NavigationResult planRoute(const GridPoint& from, const GridPoint& to);

  void      setHeading(Direction heading);
  Direction getHeading() const;
  void      printMapInfo();

  void          mulaiWaktuTempuh();
  void          selesaiWaktuTempuh();
  void          batalkanWaktuTempuh();           // reset timer tanpa mencatat hasil
  unsigned long getWaktuTempuhMs() const;         // waktu tempuh terakhir (ms)
  unsigned long getWaktuGeneratePathUs() const;   // waktu generate path A* (mikrodetik)
};

extern AStarNavigation astarNav;

#endif // NAVIGASI_ASTAR_H