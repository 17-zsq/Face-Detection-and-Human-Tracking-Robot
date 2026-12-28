# System Architecture: Face Detection and Human Tracking Robot

## 1. Simulation architecture mapped to Project #214 hardware

Official Project #214 defines a two-board Microchip architecture:
- **Board A — PolarFire SoC Video Kit**: video pre-processing and deep-learning face/person detection
- **Board B — ATSAME70-XULT**: real-time supervisor, motion control, and motor drive

This Global Student Challenge submission is simulation-first. The same split is preserved so the interfaces can later move onto hardware.

```
Recorded / virtual camera
        |
        v
Perception node  [PolarFire / CoreVectorBlox]
  - Cascade + KLT face tracking
  - MATLAB YOLOv8n ONNX or native YOLOv4 person detection
        |
        | 12-byte CRC-8 UART frame
        v
Control node  [ATSAME70]
  - 4-state polar Kalman filter
  - Stateflow 6-state supervisor
  - PI/PD + feedforward + APF + coasting speed cap
        |
        v
Differential-drive plant  (L = 0.30 m, r = 0.05 m)
```

## 2. Perception to control loop

1. A detector returns a bounding box on a real video frame.
2. Pinhole geometry converts the box into range and normalized bearing.
3. `encode_uart_frame` packs the measurement; `decode_uart_frame` checks CRC-8.
4. The champion controller updates the Kalman filter, Stateflow/FSM state, and velocity commands.
5. The robot approaches the person and holds `d_ref = 1.50 m`.

`run_closed_loop_video_tracking.m` exercises this loop on `visionface.avi`.

## 3. Supervisor states

| ID | State | Action |
| :--- | :--- | :--- |
| 0 | SEARCH | Oscillating yaw scan before first lock |
| 1 | TRACK_FACE | Closed-loop range and bearing control |
| 2 | HOLD_DISTANCE | Hold inside the `d_ref` deadband |
| 3 | LOST_COASTING | Follow the Kalman prediction with forward speed capped at `0.35 m/s` |
| 4 | LOST_SWEEP | Oscillating search toward the last bearing |
| 5 | SAFE_STOP | Reverse trim if estimated range enters the brake gate |

The Stateflow chart is stored in `models/TrackingSupervisorChart.slx`. MATLAB Monte Carlo and benchmark runs use the same state logic through `TrackingSupervisor.m` and `ChampionController.m`.

## 4. Measured KPIs

| Metric | Champion result |
| :--- | :--- |
| S1 final distance error | `0.007 m` |
| S2 post-occlusion reacquisition | `0.02 s` |
| S5 obstacle clearance | `+0.24 m` |
| Real-video closed-loop final error | `0.033 m` |
| 200-trial Monte Carlo success / collision-free | `86.0%` / `100.0%` |
| Worst-case Monte Carlo min human distance | `1.228 m` |
