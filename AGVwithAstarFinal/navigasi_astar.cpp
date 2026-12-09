#include "navigasi_astar.h"

AStarNavigation astarNav;

AStarNavigation::AStarNavigation()
  : map(nullptr), pathfinder(nullptr), converter(nullptr),
    currentHeading(DIR_UP),
    travelStartMs(0), lastTravelTimeMs(0),
    travelTimerActive(false), lastGeneratePathUs(0) {}

AStarNavigation::~AStarNavigation() {
  if (pathfinder) delete pathfinder;
  if (converter)  delete converter;
}

void AStarNavigation::begin() {
  map = &globalMap;
  map->printMapInfo();

  pathfinder = new AStar(map);
  converter  = new RouteConverter();

  currentHeading = DIR_UP;  // AGV menghadap ke LIFT saat start

  Serial.println("[NAV] A* ready | heading=UP");
  Serial.printf("[NAV] encoder=%.2f counts/cm\n", ENCODER_COUNTS_PER_CM);
}

NavigationResult AStarNavigation::planToDestination(int destCellValue) {
  NavigationResult result;
  GridPoint destPos;

  if (!map->findDestination(destCellValue, destPos)) {
    result.success      = false;
    result.errorMessage = "Destination not found";
    Serial.printf("[NAV] ERR: dest %d (%s) not in map\n",
                  destCellValue, getLocationName(destCellValue));
    return result;
  }

  GridPoint startPos = map->getStartPosition();
  Serial.printf("[NAV] plan: (%d,%d)->(%d,%d) dest=%s\n",
                startPos.x, startPos.y, destPos.x, destPos.y,
                getLocationName(destCellValue));

  return planRoute(startPos, destPos);
}

NavigationResult AStarNavigation::planRoute(const GridPoint& from, const GridPoint& to) {
  NavigationResult result;
  unsigned long startTime = millis();

  // Ukur waktu murni komputasi A* dengan resolusi mikrodetik.
  // Pengurangan unsigned tetap benar walau micros() overflow (~71 menit).
  unsigned long astarStartUs = micros();
  PathResult pathResult = pathfinder->findPath(from, to);
  unsigned long generatePathUs = micros() - astarStartUs;
  lastGeneratePathUs = generatePathUs;

  if (!pathResult.success) {
    result.success      = false;
    result.errorMessage = pathResult.errorMessage;
    result.nodesExplored = pathResult.nodesExplored;
    return result;
  }

  ConvertedRoute convertedRoute = converter->convertPath(
    pathResult.path, pathResult.pathLength, currentHeading);

  if (!convertedRoute.success) {
    result.success      = false;
    result.errorMessage = "Route conversion failed";
    if (pathResult.path) { delete[] pathResult.path; pathResult.path = nullptr; }
    return result;
  }

  result.stepCount = min(convertedRoute.stepCount, MAX_ROUTE_STEPS);
  for (int i = 0; i < result.stepCount; i++) result.route[i] = convertedRoute.steps[i];

  if (convertedRoute.steps) { delete[] convertedRoute.steps; convertedRoute.steps = nullptr; }
  if (pathResult.path)      { delete[] pathResult.path;      pathResult.path      = nullptr; }

  result.success        = true;
  result.pathLength     = pathResult.pathLength;
  result.pathDistanceCm = convertedRoute.totalDistance;
  result.nodesExplored  = pathResult.nodesExplored;
  result.planTimeMs     = millis() - startTime;
  result.generatePathUs = generatePathUs;

  Serial.printf("[NAV] route: %d cells | %d steps | %.0fcm | %d nodes | %lums\n",
                result.pathLength, result.stepCount, result.pathDistanceCm,
                result.nodesExplored, result.planTimeMs);

  // Baris khusus tracking waktu — diparse oleh program Python (errortracking).
  Serial.printf("[TIMING] generate_path_us=%lu\n", result.generatePathUs);

  for (int i = 0; i < result.stepCount; i++) {
    if (result.route[i].derajat != 0)
      Serial.printf("  [%d] rotate %d°\n", i + 1, result.route[i].derajat);
    if (result.route[i].jarak != 0)
      Serial.printf("  [%d] move %d counts (%.0fcm)\n",
                    i + 1, result.route[i].jarak,
                    encoderCountsToCm(result.route[i].jarak));
  }

  return result;
}

void AStarNavigation::setHeading(Direction heading) {
  currentHeading = heading;
  Serial.printf("[NAV] heading=%s\n", getDirectionName(heading));
}

Direction AStarNavigation::getHeading() const { return currentHeading; }

void AStarNavigation::printMapInfo() { map->printMapInfo(); }

const char* AStarNavigation::getDirectionName(Direction dir) const {
  switch(dir) {
    case DIR_UP:    return "UP";
    case DIR_DOWN:  return "DOWN";
    case DIR_LEFT:  return "LEFT";
    case DIR_RIGHT: return "RIGHT";
    default:        return "UNKNOWN";
  }
}

void AStarNavigation::mulaiWaktuTempuh() {
  travelStartMs     = millis();
  travelTimerActive = true;
  Serial.println("[TIMING] travel_start");
}

void AStarNavigation::selesaiWaktuTempuh() {
  if (!travelTimerActive) {
    Serial.println("[TIMING] WARN: selesaiWaktuTempuh() dipanggil tanpa mulaiWaktuTempuh()");
    return;
  }
  lastTravelTimeMs  = millis() - travelStartMs;
  travelTimerActive = false;
  Serial.printf("[TIMING] waktu_tempuh_ms=%lu\n", lastTravelTimeMs);
}

void AStarNavigation::batalkanWaktuTempuh() {
  travelTimerActive = false;
}

unsigned long AStarNavigation::getWaktuTempuhMs() const {
  return lastTravelTimeMs;
}

unsigned long AStarNavigation::getWaktuGeneratePathUs() const {
  return lastGeneratePathUs;
}