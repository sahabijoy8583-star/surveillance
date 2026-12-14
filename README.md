# NIDAR: Autonomous UAV Search & Surveillance System

[![C++20](https://img.shields.io/badge/C%2B%2B-20-blue.svg)](https://en.wikipedia.org/wiki/C%2B%2B20)
[![CUDA](https://img.shields.io/badge/CUDA-11.4%2B-green.svg)](https://developer.nvidia.com/cuda-toolkit)
[![MAVSDK](https://img.shields.io/badge/MAVSDK-v1.4%2B-orange.svg)](https://mavsdk.mavlink.io/)
[![TensorRT](https://img.shields.io/badge/NVIDIA-TensorRT-red.svg)](https://developer.nvidia.com/tensorrt)

**NIDAR** (National / Integrated Drone Autonomous Reconnaissance) is an end-to-end autonomous UAV aerial search, surveillance, and target localization suite designed for embedded edge compute platforms (NVIDIA Jetson Orin) interfaced with PX4 autopilots.

The system plans mathematically optimized lawnmower search sweeps over arbitrary polygonal geofences, streams and infers real-time aerial video using TensorRT-accelerated YOLO models, projects visual survivor detections onto Digital Elevation Models (DEM) via geodetic ray marching, and dynamically maneuvers the drone and gimbal for target inspection.

---

## System Architecture

```mermaid
graph TD
    A[KML Geofence Polygon] --> B[Path Parser & Inset Generator]
    B --> C[Lawnmower Sweep & Boundary TSP Planner]
    C --> D[MAVSDK Mission & Fence Upload]
    D --> E[PX4 Autopilot / Flight Controller]

    F[RTSP / Camera Video Stream] --> G[YOLO TensorRT Inference]
    G --> H[Bounding Box Detection]

    E --> I[Telemetry & Gimbal Attitude]
    H --> J[Geodetic Ray Marcher & DEM Sampler]
    I --> J
    K[GDAL Digital Elevation Model] --> J

    J --> L[Survivor GeoTarget Coordinates]
    L --> M[Mission Controller & Divert Routine]
    M --> E
```

---

## Core Modules & Directory Layout

The codebase follows the Pitchfork project layout with public headers under `include/Drishti/`, source implementations under `src/`, configurations in `config/`, and geospatial assets in `data/`:

```
├── CMakeLists.txt              # Build configuration with CUDA & library links
├── config/
│   └── sys.conf                # MAVLink Router configuration (UART/UDP)
├── data/
│   └── geofence.kml            # Default KML geofence polygon boundary
├── include/Drishti/             # Public C++ headers
│   ├── control/                # Flight control, mission, geotag & gimbal headers
│   ├── geometry/               # Computational geometry & curve fitting headers
│   ├── geotag/                 # Vision, YOLO, locator & DEM sampler headers
│   ├── handler/                # Primary thread daemons (mission, vision, geotag)
│   ├── logger/                 # Telemetry, diagnostics & health monitoring headers
│   ├── planner/                # Geofencing, KML parser & path planner headers
│   └── utility/                # Mathematics, transformations & parameter headers
└── src/                        # Implementation files
    ├── surveillance.cpp        # Top-level application coordinator & main entry point
    │
    ├── handler/                # Thread Handlers
    │   ├── mission.cpp         # Public procedural mission daemon control API (<75 lines)
    │   ├── mission_state.cpp   # State machine transitions, queries & callbacks (<95 lines)
    │   ├── mission_daemon.cpp  # Background worker loop & command processing (<99 lines)
    │   └── mission_divert.cpp  # Survivor divert, inspection loiter & return (<46 lines)
    │
    ├── control/                # Autonomous Flight & Gimbal Control
    │   ├── mission.cpp         # Waypoint upload, arming, mission execution, pause/resume
    │   ├── geotag.cpp          # Survivor divert routine, position holding, mission resumption
    │   └── gimbal.cpp          # 3-axis gimbal control, attitude querying, lock/release
    │
    ├── geometry/               # Computational Geometry & Curve Fitting
    │   ├── bound.cpp           # Boundary transit routing and polyline densification
    │   ├── polygon.cpp         # GEOS polygon wrapper, point-in-polygon tests
    │   └── spline.cpp          # Ring index, arclength projections, forward arc traversal
    │
    ├── geotag/                 # Vision & Geodetic Target Localization
    │   ├── yolo.cpp            # GStreamer/OpenCV video capture & TensorRT YOLO detector
    │   ├── locate.cpp          # 3D line-of-sight ray marching against terrain elevations
    │   └── sampler.cpp         # GDAL raster DEM loader & bilinear elevation interpolation
    │
    ├── logger/                 # Telemetry, Diagnostics & Progress Monitoring
    │   └── health.cpp          # Gyro, accelerometer, magnetometer, and GPS health checks
    │
    ├── planner/                # Geofencing & Lawnmower Path Planning
    │   ├── parser.cpp          # KML polygon coordinate parsing & inward buffer shrinkage
    │   ├── fence.cpp           # Inclusion geofence upload and sweep line intersections
    │   └── planner.cpp         # Lawnmower trajectory generation and boundary transit TSP
    │
    └── utility/                # Mathematics, Coordinate Transformations & Parameters
        ├── utility.cpp         # UTM zone calculation, WGS84 <-> UTM projection, deduplication
        ├── euler.cpp           # Rotation matrices, camera-to-gimbal-to-NED ray transformations
        └── param.cpp           # PX4 parameter file parser and MAVLink parameter synchronization
```

---

## Detailed Functional Walkthrough

### 1. Autonomous Flight & Lawnmower Path Planning (`src/planner/`, `src/geometry/`, `src/handler/`)

- **Mission Daemon (`src/handler/mission.cpp`)**: Manages the autonomous flight lifecycle in an asynchronous `std::jthread` daemon with state machine transitions (`PREARMING` -> `PLANNING` -> `STARTING` -> `SEARCHING` <-> `PAUSED` / `DIVERTING` -> `COMPLETED`).
- **KML Ingestion**: Reads KML files via `pugi::xml` to extract geofence boundaries.
- **Inward Polygon Buffer**: Shrinks the boundary inwards by an acceptance margin using GEOS buffer operations with mitre joins.
- **Sweep Generation**: Selects the optimal sweep axis (horizontal or vertical based on aspect ratio) and generates sweep lines spaced according to camera field of view, flight altitude, and swath overlap percentage.
- **Boundary Transit (TSP Heuristic)**: Intersects sweep lines with the polygon and solves transit connections along the boundary ring using arclength distance metrics to minimize non-survey flight time.

### 2. Vision Pipeline & Object Detection (`src/geotag/yolo.cpp`)

- **GStreamer Hardware Decoding**: Ingests RTSP H.264 video streams accelerated via NVIDIA Jetson `nvv4l2decoder` and `nvvidconv`.
- **TensorRT Detection Engine**: High-throughput YOLO object detection executed via TensorRT bindings with zero CPU copy overhead.

### 3. Geodetic Survivor Localization (`src/geotag/locate.cpp`, `src/geotag/sampler.cpp`)

- **Optical Ray Projection**: Maps 2D pixel coordinates (bounding box base) into a unit ray vector in camera optical space.
- **Gimbal & Drone Attitude Transformation**: Transforms the optical ray into North-East-Down (NED) frame using drone attitude telemetry and gimbal angles.
- **Terrain Ray Marching**: Marches along the line-of-sight ray in 3D local Cartesian space against a Digital Elevation Model (DEM) loaded via GDAL.
- **Linear Refinement**: Calculates the exact intersection point where the optical ray pierces the ground surface and converts the coordinates back to WGS84 latitude, longitude, and MSL altitude.

---

## Hardware & Software Prerequisites

### Hardware

- **Processor**: NVIDIA Jetson Orin (Nano / NX / AGX) or Linux x86_64 host with NVIDIA GPU.
- **Flight Controller**: Pixhawk / PX4 Autopilot connected via serial UART (`/dev/ttyACM0` or `/dev/ttyTHS1`).
- **Camera / Gimbal**: 3-axis stabilized gimbal camera with RTSP or CSI video feed.

### Dependencies

- **C++ Compiler**: GCC 10+ or Clang 12+ supporting C++20.
- **CUDA Toolkit & TensorRT**: CUDA 11.4+ / 12.x and TensorRT 8.5+.
- **MAVSDK**: C++ library for MAVLink autopilot communication.
- **GEOS**: Geometry Engine Open Source (`libgeos_c`).
- **PROJ**: Cartographic projections library (`libproj`).
- **GeographicLib**: Geodetic and local Cartesian coordinate transformations.
- **GDAL**: Geospatial Data Abstraction Library for DEM raster access.
- **OpenCV 4**: Computer vision and video I/O.
- **Eigen3**: Linear algebra and 3D transformations.
- **pugixml**: Fast XML/KML parser.

---

## Build & Compilation

1. **Clone the repository**:

    ```bash
    git clone --recurse-submodules https://github.com/V-A-Y-U/Surveillance.git
    cd Surveillance
    ```

2. **Configure with CMake**:

    ```bash
    cmake -B build -S . -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CUDA_ARCHITECTURES=87
    ```

    _(Note: Architecture `87` corresponds to Jetson Orin. Use `86` for Ampere RTX 30xx or `89` for Ada RTX 40xx)._

3. **Compile**:
    ```bash
    cmake --build build -j$(nproc)
    ```

---

## Running the Application

### 1. Launch MAVLink Router

Ensure telemetry traffic is multiplexed between the flight controller, ground station, and NIDAR using `mavlink-routerd`:

```bash
mavlink-routerd -c config/sys.conf   # or root symlink: sys.conf
```

- Autopilot UART: `/dev/ttyACM0` at `57600` baud.
- QGroundControl (QGC): UDP `127.0.0.1:14550`.
- NIDAR Application: UDP `127.0.0.1:14540`.

### 2. Execute NIDAR

Run the main surveillance executable:

```bash
./build/nidar [path_to_geofence.kml] [connection_url]
```

Default arguments:

- Geofence: `data/geofence.kml` (or symlinked `geofence.kml`)
- Autopilot Connection: `udp://:14540`
