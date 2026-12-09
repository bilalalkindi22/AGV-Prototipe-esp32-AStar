#include "astar.h"
#include <math.h>

AStar::AStar(const Map* mapPtr) : map(mapPtr), nodePoolIndex(0), openListSize(0) {
  reset();
}

PathResult AStar::findPath(const GridPoint& start, const GridPoint& goal) {
  unsigned long startTime = millis();
  PathResult result;

  if (!map->isValid(start) || !map->isValid(goal)) {
    if (DEBUG_ASTAR) Serial.println("A*: invalid start/goal");
    result.errorMessage = "Invalid start or goal position";
    return result;
  }
  if (!map->isWalkable(start)) {
    if (DEBUG_ASTAR) Serial.println("A*: start not walkable");
    result.errorMessage = "Start position not walkable";
    return result;
  }
  if (!map->isWalkable(goal)) {
    if (DEBUG_ASTAR) Serial.println("A*: goal not walkable");
    result.errorMessage = "Goal position not walkable";
    return result;
  }

  if (start == goal) {
    result.path = new GridPoint[1];
    result.path[0] = start;
    result.pathLength = 1;
    result.success    = true;
    result.pathCost   = 0;
    result.timeMs     = millis() - startTime;
    return result;
  }

  if (DEBUG_ASTAR)
    Serial.printf("A*: (%d,%d)->(%d,%d)\n", start.x, start.y, goal.x, goal.y);

  reset();

  AStarNode* startNode = allocateNode(start);
  if (!startNode) { result.errorMessage = "Alloc failed"; return result; }

  startNode->gCost  = 0;
  startNode->hCost  = calculateHeuristic(start, goal);
  startNode->fCost  = startNode->hCost;
  startNode->parent = nullptr;

  if (!addToOpenList(startNode)) { result.errorMessage = "Open list full"; return result; }

  int nodesExplored = 0;

  while (openListSize > 0) {
    AStarNode* current = popLowestFCost();
    if (!current) break;
    nodesExplored++;

    if (current->position == goal) {
      if (DEBUG_ASTAR) Serial.printf("A*: found in %d nodes\n", nodesExplored);
      result = reconstructPath(current, millis() - startTime);
      result.nodesExplored = nodesExplored;
      return result;
    }

    addToClosedList(current->position);

    GridPoint neighbors[8];
    int neighborCount = map->getNeighbors(current->position, neighbors);

    for (int i = 0; i < neighborCount; i++) {
      GridPoint& neighbor = neighbors[i];
      if (isInClosedList(neighbor)) continue;

      float tentativeGCost = current->gCost + getMovementCost(current->position, neighbor);
      AStarNode* neighborNode = findInOpenList(neighbor);

      if (neighborNode) {
        if (tentativeGCost < neighborNode->gCost) {
          neighborNode->gCost  = tentativeGCost;
          neighborNode->fCost  = neighborNode->gCost + neighborNode->hCost;
          neighborNode->parent = current;
        }
      } else {
        neighborNode = allocateNode(neighbor);
        if (!neighborNode) {
          if (DEBUG_ASTAR) Serial.printf("A*: pool exhausted at %d nodes\n", nodesExplored);
          result.errorMessage  = "Node pool exhausted";
          result.nodesExplored = nodesExplored;
          return result;
        }
        neighborNode->gCost  = tentativeGCost;
        neighborNode->hCost  = calculateHeuristic(neighbor, goal);
        neighborNode->fCost  = neighborNode->gCost + neighborNode->hCost;
        neighborNode->parent = current;

        if (!addToOpenList(neighborNode)) {
          result.errorMessage  = "Open list full";
          result.nodesExplored = nodesExplored;
          return result;
        }
      }
    }

    if (DEBUG_ASTAR && nodesExplored % 50 == 0)
      Serial.printf("A*: explored=%d open=%d\n", nodesExplored, openListSize);
  }

  if (DEBUG_ASTAR) Serial.printf("A*: no path, explored=%d\n", nodesExplored);
  result.errorMessage  = "No path found";
  result.nodesExplored = nodesExplored;
  result.timeMs        = millis() - startTime;
  return result;
}

float AStar::calculateHeuristic(const GridPoint& from, const GridPoint& to) const {
  switch (HEURISTIC) {
    case MANHATTAN:  return (float)map->manhattanDistance(from, to);
    case EUCLIDEAN:  return map->euclideanDistance(from, to);
    case CHEBYSHEV: {
      int dx = abs(from.x - to.x), dy = abs(from.y - to.y);
      return (float)max(dx, dy);
    }
    default: return (float)map->manhattanDistance(from, to);
  }
}

float AStar::getMovementCost(const GridPoint& from, const GridPoint& to) const {
  int dx = abs(to.x - from.x), dy = abs(to.y - from.y);
  return (dx + dy == 1) ? ASTAR_STRAIGHT_COST : ASTAR_DIAGONAL_COST;
}

void AStar::reset() {
  nodePoolIndex = 0;
  openListSize  = 0;
  memset(closedList, 0, sizeof(closedList));
  for (int i = 0; i < MAX_NODES; i++) openList[i] = nullptr;
}

bool AStar::addToOpenList(AStarNode* node) {
  if (openListSize >= MAX_NODES) return false;
  openList[openListSize++] = node;
  return true;
}

AStarNode* AStar::popLowestFCost() {
  if (openListSize == 0) return nullptr;
  int lowestIndex = 0;
  for (int i = 1; i < openListSize; i++) {
    if (openList[i]->fCost < openList[lowestIndex]->fCost) lowestIndex = i;
  }
  AStarNode* result = openList[lowestIndex];
  for (int i = lowestIndex; i < openListSize - 1; i++) openList[i] = openList[i + 1];
  openListSize--;
  return result;
}

bool AStar::isInClosedList(const GridPoint& pos) const {
  if (!map->isValid(pos)) return true;
  return closedList[pos.y][pos.x];
}

void AStar::addToClosedList(const GridPoint& pos) {
  if (map->isValid(pos)) closedList[pos.y][pos.x] = true;
}

AStarNode* AStar::findInOpenList(const GridPoint& pos) {
  for (int i = 0; i < openListSize; i++) {
    if (openList[i]->position == pos) return openList[i];
  }
  return nullptr;
}

PathResult AStar::reconstructPath(AStarNode* goalNode, unsigned long searchTimeMs) {
  PathResult result;
  int length = 0;
  AStarNode* current = goalNode;
  while (current) { length++; current = current->parent; }

  result.path       = new GridPoint[length];
  result.pathLength = length;
  result.success    = true;
  result.pathCost   = goalNode->gCost;
  result.timeMs     = searchTimeMs;

  current = goalNode;
  int index = length - 1;
  while (current) { result.path[index--] = current->position; current = current->parent; }
  return result;
}

AStarNode* AStar::allocateNode(const GridPoint& pos) {
  if (nodePoolIndex >= MAX_NODES) return nullptr;
  AStarNode* node = &nodePool[nodePoolIndex++];
  node->position = pos;
  node->gCost = node->hCost = node->fCost = 0;
  node->parent = nullptr;
  return node;
}