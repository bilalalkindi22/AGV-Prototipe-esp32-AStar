#ifndef CONFIG_H
#define CONFIG_H

// ===== DIMENSI PETA =====
// Gedung Digital Center UNNES — grid 78×17 sel, 60cm per sel
const int MAP_WIDTH_CM  = 4680;
const int MAP_HEIGHT_CM = 1020;
const int CELL_SIZE_CM  = 60;
const int GRID_WIDTH    = 78;
const int GRID_HEIGHT   = 17;
const int MAX_ROUTE_STEPS = 90;

// Dimensi fisik AGV (cm)
const int AGV_WIDTH_CM  = 40;
const int AGV_HEIGHT_CM = 40;

// Kalibrasi encoder: hitung dari jarak fisik 1000 counts / jarak_cm
const float ENCODER_COUNTS_PER_CM   = 0.48;
const float ENCODER_COUNTS_PER_CELL = ENCODER_COUNTS_PER_CM * CELL_SIZE_CM;
const float WHEELBASE_CM = 40.0;
// ===== NILAI SEL PETA =====
const int CELL_OBSTACLE      = 0;
const int CELL_PATH          = 1;
const int CELL_START         = 2;
const int CELL_LIFT          = 3;
const int CELL_ROOM_1A       = 4;
const int CELL_ROOM_1B       = 5;
const int CELL_MEETING_ROOM  = 6;
const int CELL_HUMAS         = 7;
const int CELL_HUMAS2        = 8;
const int CELL_MEETING_ROOM2 = 9;
const int CELL_TOILET        = 10;
const int CELL_EXIT          = 11;
const int CELL_SECOND_FLOOR  = 12;

// ===== PARAMETER A* =====
const float ASTAR_STRAIGHT_COST = 1.0;
const float ASTAR_DIAGONAL_COST = 1.414;
const bool  ALLOW_DIAGONAL      = false;

enum HeuristicType { MANHATTAN, EUCLIDEAN, CHEBYSHEV };
const HeuristicType HEURISTIC = MANHATTAN;

// ===== SAFETY =====
const int MIN_CLEARANCE_CM    = 10;
const int SAFETY_MARGIN_CELLS = 0;

// ===== DEBUG FLAGS =====
// Set true hanya saat debugging — menambah Serial output signifikan
const bool DEBUG_ASTAR = true;
const bool DEBUG_PATH  = true;
const bool DEBUG_ROUTE = true;

// ===== HELPER FUNCTIONS =====
inline bool isValidGridCoord(int x, int y) {
  return (x >= 0 && x < GRID_WIDTH && y >= 0 && y < GRID_HEIGHT);
}
inline bool isDestinationCell(int value) {
  return (value >= CELL_LIFT && value <= CELL_SECOND_FLOOR);
}
inline float cmToEncoderCounts(float cm)       { return cm * ENCODER_COUNTS_PER_CM; }
inline float encoderCountsToCm(float counts)   { return counts / ENCODER_COUNTS_PER_CM; }
inline int   cellsToEncoderCounts(int cells)   { return (int)(cells * ENCODER_COUNTS_PER_CELL); }

inline const char* getLocationName(int cellValue) {
  switch(cellValue) {
    case CELL_START:         return "START";
    case CELL_LIFT:          return "LIFT";
    case CELL_ROOM_1A:       return "ROOM 1A";
    case CELL_ROOM_1B:       return "ROOM 1B";
    case CELL_MEETING_ROOM:  return "MEETING ROOM";
    case CELL_HUMAS:         return "HUMAS";
    case CELL_HUMAS2:        return "HUMAS 2";
    case CELL_MEETING_ROOM2: return "MEETING ROOM 2";
    case CELL_TOILET:        return "TOILET";
    case CELL_EXIT:          return "EXIT";
    case CELL_SECOND_FLOOR:  return "2ND FLOOR";
    default:                 return "UNKNOWN";
  }
}

#endif // CONFIG_H