# Autonomous Systems — Unity Autonomous Vehicle Simulation (DRZN)

An autonomous driving simulation built with Unity `6000.3.8f1`, featuring lane-aware global path planning (`Hybrid A*`, `2D A*`, `Dijkstra`), real-time local obstacle avoidance and trajectory tracking (`Dynamic Window Approach` + Pure Pursuit), multi-sensor fusion (`2D LiDAR`, `Front Radar`, `Ultrasonic`, `Vision Occupancy Mapping`), and two-way NPC urban traffic.

## Key Features

- **Lane-Aware Global Path Planning (`HybridAStarPlanner`):**
  - 2D Euclidean Distance Transform (`ObstacleDistMeters`) and directional lane field classification (`Lane`, `Intersection`, `DeadEnd`, `Offroad`).
  - Right-hand traffic enforcement; targets in the opposite lane route to the nearest intersection for a safe turnaround (C2-smooth keyhole U-turn).
  - Real-time P1 algorithm benchmark comparing `Hybrid A* (Kinematic)`, `2D A* (8-Way)`, and `Dijkstra (8-Way)` by runtime, expanded nodes, and path length.
- **Local Control & Safe Overtaking (`DynamicWindowPlanner` + `AutonomousDriver`):**
  - Rear-axle Ackermann bicycle kinematics (`VehicleKinematics`), 3-circle swept-body collision checks, and Pure Pursuit reverse recovery maneuvers.
  - Default cruise speed of `30 km/h` (`8.33 m/s`) with a `60 km/h` (`16.67 m/s`) ceiling for overtaking maneuvers.
  - Intersection/turn overtaking lockout, oncoming-lane safety checks, and intersection cross-traffic yielding.
- **Two-Way Urban Traffic (`TrafficVehicleAgent` + `TrafficIntersectionZone`):**
  - 5 intersection priority zones (`Z_Center`, `Z_TopT`, `Z_BotT`, `Z_East`, `Z_West`) and 7 NPC vehicles (4 counter-clockwise + 3 opposite-direction clockwise `CW_Loop` agents).
- **Interactive Minimap, 8 Camera Presets & Telemetry HUD:**
  - Click-to-navigate minimap with automatic lane-center snapping, cursor-anchored scroll zoom, left-drag panning, middle-click reset, and `M` follow mode.
  - 8 camera modes (`Follow`, `Close Follow`, `Driver FPS`, `Hood`, `Rear View`, `Side`, `Bird's-Eye`, `Top-Down`), `F5` scene reset, and CSV benchmark report export.

## 5 Deterministic Seeded Scenarios (`S1–S5`)

| Scenario | Seed | Start (`X, Z`, Yaw) | Goal (`X, Z`) | Focus |
| --- | :---: | --- | --- | --- |
| **S1** (`S1_DoguBati_KarsiSerit_U_Donusu`) | `1001` | `(96.0, 2.63)`, `270°` | `(62.0, -2.63)` | Opposite-lane target & intersection U-turn |
| **S2** (`S2_GuneyKuzey_Kavsak_Ve_Sollama`) | `2002` | `(2.63, -48.0)`, `0°` | `(2.63, 48.0)` | 4-way intersection crossing, cross-traffic & overtaking |
| **S3** (`S3_BatiKuzey_Kavsak_SolaDonus`) | `3003` | `(-62.0, -2.63)`, `90°` | `(2.63, 46.0)` | Intersection left turn & sudden-stop test |
| **S4** (`S4_KuzeyDogu_GoruntuGurultu_P3`) | `4004` | `(-2.63, 48.0)`, `180°` | `(62.0, -2.63)` | Vision-based occupancy mapping (P3, 20% noise) |
| **S5** (`S5_CevreYolu_UzunRota_Ve_Trafik`) | `5005` | `(-55.0, -60.5)`, `90°` | `(55.0, 2.63)` | Long multi-intersection urban route with live traffic |

## Controls

- **Minimap Left-Click:** Set destination (automatically snaps to lane center)
- **Minimap Scroll / Left-Drag / Middle-Click / `M`:** Zoom / Pan / Reset view / Toggle follow ego
- **`C`:** Cycle camera mode (8 presets; right-drag mouse look in FPS mode)
- **`Space`:** Cancel mission | **`R`:** Manual replan | **`L`:** Toggle path line | **`F1`:** Toggle HUD | **`F5`:** Reset scene

## Running the Project

- **Standalone Build (Windows x64):** Run `Builds/Otonom_Sistemler_Win64/Otonom_Sistemler.exe`.
- **Unity Editor:** Open the project in Unity `6000.3.8f1`, load `Assets/Scenes/SampleScene.unity`, and press Play.


