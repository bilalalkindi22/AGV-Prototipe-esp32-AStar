#include "map.h"

const uint8_t Map::mapData[17][78] PROGMEM = {
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,3,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,0},
  {0,1,1,1,1,1,1,1,1,1,1,9,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,5,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,4,1,0,0,0,0,0,0,0,0,0,1,1,0},
  {0,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,8,1,1,1,7,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,6,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,0,0,0,0,0,0,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,0,0,0,0,0,0,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1,1,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1,1,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1,1,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1,1,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1,1,1,1,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,2,1,1,1,1,0}
};

Map globalMap;

Map::Map() : destinationCount(0) {
  findStartPosition();
  initializeDestinations();
}

int Map::getCellValue(int x, int y) const {
  if (!isValid(x, y)) return CELL_OBSTACLE;
  return pgm_read_byte(&mapData[y][x]);
}
int Map::getCellValue(const GridPoint& point) const { return getCellValue(point.x, point.y); }

bool Map::isWalkable(int x, int y) const       { return getCellValue(x, y) != CELL_OBSTACLE; }
bool Map::isWalkable(const GridPoint& p) const  { return isWalkable(p.x, p.y); }
bool Map::isValid(int x, int y) const           { return x >= 0 && x < GRID_WIDTH && y >= 0 && y < GRID_HEIGHT; }
bool Map::isValid(const GridPoint& p) const     { return isValid(p.x, p.y); }
GridPoint Map::getStartPosition() const         { return startPosition; }

bool Map::findDestination(int cellValue, GridPoint& outPoint) const {
  for (int i = 0; i < destinationCount; i++) {
    if (destinations[i].cellValue == cellValue && destinations[i].found) {
      outPoint = destinations[i].position;
      return true;
    }
  }
  return false;
}

int Map::getNeighbors(const GridPoint& point, GridPoint* neighbors) const {
  int count = 0;
  const int dx[] = {0, 0, -1, 1};
  const int dy[] = {-1, 1, 0, 0};

  for (int i = 0; i < 4; i++) {
    int nx = point.x + dx[i], ny = point.y + dy[i];
    if (isValid(nx, ny) && isWalkable(nx, ny))
      neighbors[count++] = GridPoint(nx, ny);
  }
  return count;
}

int Map::manhattanDistance(const GridPoint& a, const GridPoint& b) const {
  return abs(a.x - b.x) + abs(a.y - b.y);
}
float Map::euclideanDistance(const GridPoint& a, const GridPoint& b) const {
  int dx = a.x - b.x, dy = a.y - b.y;
  return sqrt(dx * dx + dy * dy);
}

void Map::printMapSection(const GridPoint& center, int radius) const {
  int minY = max(0, center.y - radius), maxY = min(GRID_HEIGHT - 1, center.y + radius);
  int minX = max(0, center.x - radius), maxX = min(GRID_WIDTH  - 1, center.x + radius);

  Serial.printf("MAP (%d,%d) r=%d:\n", center.x, center.y, radius);
  for (int y = minY; y <= maxY; y++) {
    Serial.printf("%2d:", y);
    for (int x = minX; x <= maxX; x++) {
      int val = getCellValue(x, y);
      if (x == center.x && y == center.y) Serial.print("X");
      else if (val == CELL_OBSTACLE)       Serial.print("#");
      else if (val == CELL_PATH)           Serial.print(".");
      else if (val == CELL_START)          Serial.print("S");
      else                                 Serial.printf("%X", val);
    }
    Serial.println();
  }
}

void Map::printFullMap() const {
  for (int y = 0; y < GRID_HEIGHT; y++) {
    Serial.printf("%2d:", y);
    for (int x = 0; x < GRID_WIDTH; x++) {
      int val = getCellValue(x, y);
      if      (val == CELL_OBSTACLE) Serial.print("#");
      else if (val == CELL_PATH)     Serial.print(".");
      else if (val == CELL_START)    Serial.print("S");
      else                           Serial.printf("%X", val);
    }
    Serial.println();
  }
}

void Map::printMapInfo() const {
  Serial.printf("MAP: %dx%d cells | %dcm/cell | start:(%d,%d)\n",
                GRID_WIDTH, GRID_HEIGHT, CELL_SIZE_CM,
                startPosition.x, startPosition.y);
  for (int i = 0; i < destinationCount; i++) {
    if (destinations[i].found)
      Serial.printf("  [%d] %s (%d,%d)\n",
                    destinations[i].cellValue,
                    getLocationName(destinations[i].cellValue),
                    destinations[i].position.x,
                    destinations[i].position.y);
  }
}

void Map::findStartPosition() {
  for (int y = 0; y < GRID_HEIGHT; y++)
    for (int x = 0; x < GRID_WIDTH; x++)
      if (getCellValue(x, y) == CELL_START) { startPosition = GridPoint(x, y); return; }
  Serial.println("[WARN] No START cell found in map");
  startPosition = GridPoint(0, 0);
}

void Map::initializeDestinations() {
  destinationCount = 0;
  for (int cellVal = CELL_LIFT; cellVal <= CELL_SECOND_FLOOR; cellVal++) {
    for (int y = 0; y < GRID_HEIGHT; y++) {
      for (int x = 0; x < GRID_WIDTH; x++) {
        if (getCellValue(x, y) == cellVal && destinationCount < 10) {
          destinations[destinationCount++] = {cellVal, GridPoint(x, y), true};
          goto next;
        }
      }
    }
    next:;
  }
}