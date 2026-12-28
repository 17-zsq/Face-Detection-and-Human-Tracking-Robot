# System Architecture: Face Detection and Human Tracking Robot

## 1. Pure-Simulation Architecture Mapped to Project #214 Hardware

Official Project #214 defines a two-board Microchip hardware architecture:
- **Board A — PolarFire SoC Video Kit (RISC-V + FPGA + CoreVectorBlox NNA)**: Video pre-processing and Deep Learning face/human detection.
- **Board B — ATSAME70-XULT (Arm Cortex-M7 MCU)**: Real-time tracking supervisor, motion control, and motor drive.

In our **simulation-only** Global Student Challenge submission, we mirror this exact separation of concerns so the system is cleanly deployable in future work:

```
┌──────────────────────────────────────────────────────────────────────┐
│                   Virtual Environment & Target                       │
│   Human Walking Trajectory (x_h(t), y_h(t)) + Optional Occlusions    │
└───────────────────────────────┬──────────────────────────────────────┘
                                │ (Ground-Truth Relative Pose)
                                ▼
┌──────────────────────────────────────────────────────────────────────┐
│   Perception Node  [Maps to PolarFire SoC Video Kit / CoreVectorBlox]│
│   - Phase 1: Virtual camera projection (FOV, pixel noise, dropout)   │
│   - Phase 2+: YOLO person detector + Face detector (MATLAB/CV TB)    │
└───────────────────────────────┬──────────────────────────────────────┘
                                │ Standardized Message Bus
                                │ [detected, bearing_norm, est_range, conf]
                                │ [Maps to UART / SPI Inter-Board Link]
                                ▼
┌──────────────────────────────────────────────────────────────────────┐
│   Control & Supervisor Node  [Maps to ATSAME70-XULT / Embedded Coder]│
│   - Phase 1: Saturated P/PD range & bearing controller + loss gate   │
│   - Phase 2: Stateflow state machine (SEARCH/TRACK/HOLD/RECOVERY)    │
│   - Phase 3: Kalman Filter / EKF + tuned PID / MPC + obstacle safety │
└───────────────────────────────┬──────────────────────────────────────┘
                                │ (v_cmd, w_cmd)
                                ▼
┌──────────────────────────────────────────────────────────────────────┐
│   Robot Plant  [Differential-Drive Mobile Robot]                     │
│   dx/dt = v cos(theta),  dy/dt = v sin(theta),  dtheta/dt = w        │
│   Wheelbase L, wheel radius r, actuator velocity & accel saturation  │
└──────────────────────────────────────────────────────────────────────┘
```

## 2. Phase 1 Coordinate Frames & Signal Definitions

- **World frame**: $(x, y, \theta)$ in meters and radians.
- **Robot-to-human vector**:
  $$\Delta x = x_h - x_r, \quad \Delta y = y_h - y_r$$
  $$d = \sqrt{\Delta x^2 + \Delta y^2}, \quad \psi_{\text{rel}} = \text{atan2}(\Delta y, \Delta x) - \theta_r \in (-\pi, \pi]$$
- **Virtual camera model**:
  - Horizontal Field of View (FOV): $60^\circ$ ($\pm 30^\circ$)
  - Detection range: $[0.4, 8.0]$ m
  - Normalized image horizontal error: $e_u = \psi_{\text{rel}} / (\text{FOV}/2) \in [-1, 1]$
  - Target detected (`detected = 1`) iff $|\psi_{\text{rel}}| \le \text{FOV}/2$, $d \in [d_{\min}, d_{\max}]$, and outside scheduled occlusion window.
- **Control law (Phase 1 baseline)**:
  - Distance error: $e_d = \hat{d} - d_{\text{ref}}$ (default $d_{\text{ref}} = 1.5$ m)
  - Linear velocity command: $v_{\text{cmd}} = \text{sat}(K_{p,v} e_d, [v_{\min}, v_{\max}])$ (only positive forward motion when target is in front & detected; smooth stop at $d_{\text{ref}}$)
  - Angular velocity command: $\omega_{\text{cmd}} = \text{sat}(K_{p,\omega} e_u, [-\omega_{\max}, \omega_{\max}])$
  - Target lost (`detected = 0`): hold stop or slow search turn (`SEARCH_W`) depending on scenario flag.

## 3. Target Key Performance Indicators (KPIs)
| Metric | Phase 1 Baseline Target | Final Target (Phase 3–4) |
| :--- | :--- | :--- |
| Final steady-state distance error | $< 0.25$ m | $< 0.10$ m |
| Tracking bearing RMSE (when detected) | $< 10^\circ$ | $< 5^\circ$ |
| Minimum human-robot distance (safety) | $> 0.50$ m | $> 0.60$ m |
| Target detection ratio (no-occlusion run) | $> 90\%$ | $> 95\%$ |
| Re-acquisition time after 2 s occlusion | Evaluated in Phase 2 | $< 2.0$ s |
