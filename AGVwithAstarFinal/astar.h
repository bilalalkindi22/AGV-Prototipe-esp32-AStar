#ifndef ASTAR_H
#define ASTAR_H

#include <Arduino.h>
#include "config.h"
#include "map.h"

// Node dalam graph A* — menyimpan posisi, biaya, dan pointer ke parent
struct AStarNode {
  GridPoint position;
  float gCost, hCost, fCost;
  AStarNode* parent;

  AStarNode() : position(), gCost(0), hCost(0), fCost(0), parent(nullptr) {}
  AStarNode(const GridPoint& pos) : position(pos), gCost(0), hCost(0), fCost(0), parent(nullptr) {}
};

// Hasil pencarian path. Array path dialokasikan secara dinamis.
// PENTING: Destructor dinonaktifkan untuk mencegah double-free saat return by value.
// Caller wajib memanggil delete[] path setelah selesai menggunakan.
struct PathResult {
  GridPoint* path;
  int pathLength;
  bool success;
  String errorMessage;
  int nodesExplored;
  float pathCost;
  unsigned long timeMs;

  PathResult() : path(nullptr), pathLength(0), success(false),
                 nodesExplored(0), pathCost(0), timeMs(0) {}
};

// ===================================================================
// AStar — implementasi A* pathfinding pada grid Map.
// Menggunakan static node pool untuk menghindari fragmentasi heap ESP32.
// Open list: linear array (O(n) per pop) — cukup untuk grid 78×17.
// Closed list: 2D boolean array untuk lookup O(1).
// ===================================================================
class AStar {
private:
  const Map* map;

  static const int MAX_NODES = 500;
  AStarNode  nodePool[MAX_NODES];
  int        nodePoolIndex;

  AStarNode* openList[MAX_NODES];
  int        openListSize;

  bool closedList[GRID_HEIGHT][GRID_WIDTH];

public:
  AStar(const Map* mapPtr);

  PathResult findPath(const GridPoint& start, const GridPoint& goal);
  float calculateHeuristic(const GridPoint& from, const GridPoint& to) const;
  float getMovementCost(const GridPoint& from, const GridPoint& to) const;

private:
  void        reset();
  bool        addToOpenList(AStarNode* node);
  AStarNode*  popLowestFCost();
  bool        isInClosedList(const GridPoint& pos) const;
  void        addToClosedList(const GridPoint& pos);
  AStarNode*  findInOpenList(const GridPoint& pos);
  PathResult  reconstructPath(AStarNode* goalNode, unsigned long searchTimeMs);
  AStarNode*  allocateNode(const GridPoint& pos);
};

#endif // ASTAR_H