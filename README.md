# AGV Prototype Using ESP32 and A*

Firmware for a small indoor **Automated Guided Vehicle (AGV)** that plans a route on a grid map with **A\*** and drives it using **encoder + gyroscope dead reckoning**. Written in C++ for the ESP32 (Arduino framework).

## DEMO
[Watch the demo video on Instagram](https://www.instagram.com/p/DcQDWK4GbWe/?utm_source=ig_web_copy_link&knvt=MzRlODBiNWFlZA==&avpt=MzRlODBiNWFlZA==)
## Features

- **A\* path planning** on a 78×17 grid (60 cm per cell), 4-directional movement, Manhattan heuristic
- **Route converter** that turns the grid path into compact steps: rotate (±90°/180°) and move-forward segments
- **Dead-reckoning odometry** from quadrature encoders and an MPU-6050 gyro
- **PI heading controller** that keeps the robot straight while driving
- **Controlled rotation** with slow-down zone and gyro settling
- **Gyro I2C corruption detection** to keep rotation stable in a noisy (EMI) environment
- **Obstacle stop** using an HC-SR04 ultrasonic sensor
- Serial telemetry (`ACTUAL_POS`, `[TIMING]`) for debugging

## Hardware

| Part | Notes |
|---|---|
| ESP32 dev board | |
| 2× DC gear motor with encoder | 24 V, differential drive |
| 2× BTS7960 motor driver | one per motor |
| MPU-6050 | I2C gyroscope |
| HC-SR04 | ultrasonic obstacle sensor |

### Pin mapping

| Function | GPIO |
|---|---|
| Encoder 1 (left) A / B | 4 / 15 |
| Encoder 2 (right) A / B | 18 / 19 |
| Ultrasonic TRIG / ECHO | 33 / 32 |
| MPU-6050 SDA / SCL | 13 / 21 |
| Driver 1 (left) R_EN / L_EN | 27 / 14 |
| Driver 1 (left) RPWM / LPWM | 25 / 26 |
| Driver 2 (right) R_EN / L_EN | 22 / 23 |
| Driver 2 (right) RPWM / LPWM | 16 / 17 |

## Software requirements

- Arduino IDE (or arduino-cli)
- **ESP32 Arduino core 2.x** (the code uses the 2.x `ledcSetup` / `timerBegin` APIs; core 3.x needs porting)
- Library: **MPU6050** from [I2Cdevlib](https://github.com/jrowberg/i2cdevlib) by Jeff Rowberg

## Build and flash

1. Clone this repository.
2. Open `agv_navigation/agv_navigation.ino` in Arduino IDE.
3. Select your ESP32 board and port, then upload.
4. Open Serial Monitor to follow the planner and motion logs.

## Project structure

| File | Role |
|---|---|
| `config.h` | Map size, cell values, encoder calibration, A\* and debug settings |
| `map.h/.cpp` | Grid map stored in PROGMEM, destination lookup, neighbours |
| `astar.h/.cpp` | A\* with a static node pool (no heap fragmentation during search) |
| `route_converter.h/.cpp` | Grid path to rotate/move steps |
| `navigasi_astar.h/.cpp` | Planning facade: destination to ready-to-run route |
| `motor.h/.cpp` | Motor control, PI heading, rotation, route execution |
| `sensor.h/.cpp` | Encoders, gyro, ultrasonic |
| `odometry_tracker.h/.cpp` | Position tracking and telemetry |
| `rute.h` | `TitikRute` step type |

## Configuration

- **Map:** edit `mapData` in `map.cpp`. Cell values: `0` obstacle, `1` path, `2` start, `3–12` destinations (see `config.h`).
- **Cell size and grid size:** `CELL_SIZE_CM`, `GRID_WIDTH`, `GRID_HEIGHT` in `config.h`.
- **Encoder calibration:** `ENCODER_COUNTS_PER_CM` in `config.h`. Drive a known distance and compute `counts / cm`.
- **Motor balance:** `baseLeftSpeed`, `baseRightSpeed` and start delays in `motor.cpp`. Every motor pair is different, so tune these for your hardware.
- **Debug output:** set `DEBUG_ASTAR`, `DEBUG_PATH`, `DEBUG_ROUTE` in `config.h`.

## How it works

1. `AStarNavigation::planToDestination()` finds a path from the start cell to a destination cell.
2. `RouteConverter` merges consecutive same-direction cells into one forward step and inserts rotation steps where the direction changes.
3. `jalankanRute()` executes the steps: `putar()` for rotation, `majuDenganPI()` for straight driving with heading correction.
4. `OdometryTracker` integrates encoder distance with gyro heading and prints the position over Serial.

## Known limitations

- Motors are never identical, so straight-line accuracy depends on per-robot tuning.
- The gyro is sensitive to electrical noise from the motors; keep I2C wires short and away from motor power lines.
- Pathfinding is limited to 500 nodes (`MAX_NODES` in `astar.h`) and 90 route steps (`MAX_ROUTE_STEPS`).
- No absolute localisation: position drifts over long routes.

## License

MIT. See [LICENSE](LICENSE).
