#ifndef RUTE_H
#define RUTE_H

struct TitikRute {
  int jarak;    // Distance in encoder counts (0 = no movement)
  int derajat;  // Rotation angle in degrees (0 = no rotation)
                // Positive = clockwise (right turn)
                // Negative = counter-clockwise (left turn)
};

#endif // RUTE_H