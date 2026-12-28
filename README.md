# Autonomous Face Detection & Human Tracking Robot (MATLAB/Simulink)

[![Competition](https://img.shields.io/badge/MathWorks-Global%20Student%20Challenge-0076A8?style=flat&logo=mathworks)](https://www.mathworks.com/academia/student-challenge.html)
[![Track](https://img.shields.io/badge/Track-Robotics%20%26%20Embedded%20AI-2EA44F?style=flat)](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/tree/main/projects/Face%20Detection%20and%20Human%20Tracking%20Robot)
[![MATLAB](https://img.shields.io/badge/MATLAB%20%26%20Simulink-R2025b-orange?style=flat)](https://www.mathworks.com/products/matlab.html)
[![Verification](https://img.shields.io/badge/Automated%20Tests-9%2F9%20PASSED-brightgreen?style=flat)](results/verification_report.txt)

A simulation-first, hardware-aligned robotics solution to MathWorks Challenge Project **#214: Face Detection and Human Tracking Robot** (in collaboration with **Microchip Technology Inc.**).

---

## 1. Problem Statement & Motivation

Autonomous human-tracking robots are critical for assistive robotics, smart home security, and safe human-robot interaction. Naive vision-based trackers suffer from three practical engineering failure modes:
1. **Steady-state following lag** under pure proportional control ($e_{ss} \approx v_{\text{human}} / K_{p,v}$).
2. **Target loss during brief occlusions** (blind fixed-rate spinning sweeps past the target and never recovers).
3. **Unsafe motion around static obstacles and sudden human stops** (no velocity feedforward, acceleration limiting, or anti-collision priority).

This project addresses all three challenges with a **decoupled two-board architecture** mirrored in **MATLAB R2025b & Simulink**, combining real-video vision perception, a **12-byte CRC-8 UART protocol**, a **4-state Kalman Filter**, a **Stateflow-mirror supervisory state machine**, and an **Artificial Potential Field (APF) obstacle-aware controller**.

---

## 2. System Architecture (Hardware-Aligned Two-Board Mapping)

Official Project #214 targets **Microchip PolarFire SoC Video Kit** (vision + CoreVectorBlox NNA) and **ATSAME70-XULT** (Arm Cortex-M7 real-time motion control). Our simulation cleanly separates these exact boundaries:

| Node | Project #214 Hardware | Simulation Implementation |
| :--- | :--- | :--- |
| **Perception Node** | PolarFire SoC Video Kit (FPGA + CoreVectorBlox INT8) | `src/vision/run_face_video_pipeline.m` (Cascade + KLT optical flow) & `src/vision/run_person_yolo_pipeline.m` (YOLO v4 auto-select / GMM fallback) + INT8 study |
| **Inter-Board Link** | UART / SPI Serial Bus | `src/comm/encode_uart_frame.m` & `decode_uart_frame.m` (12-byte binary frame, `0xAA 0x55` header, CRC-8 polynomial `0x07`) |
| **Supervisor & Control** | ATSAME70-XULT (Embedded Coder) | `src/control/TargetKalmanFilter.m` (4-state polar KF with ego-motion compensation), `src/control/TrackingSupervisor.m` (6-state FSM), PI/PD + FF + APF |
| **Robot Plant** | Differential-Drive Chassis | Programmatic Simulink model (`src/build_tracking_simulink.m`) & 5-scenario benchmark harness (`src/benchmark/run_benchmark_suite.m`) |

---

## 3. Key Results

### A. Real-Video Perception & Inter-Board Link
- **Face Detection + KLT Tracking (`visionface.avi`, 640×480)**: **34.1 FPS**, **100.0% tracking rate** (1 Cascade acquisition + 64 KLT optical-flow frames), **100.0% UART CRC-8 pass rate**, geometric pinhole range estimate **1.27 ± 0.03 m**.
- **Human Detection Pipeline (`atrium.mp4`)**: **65.6 FPS**, **82.2% post-warmup detection rate** (auto-enables `yolov4ObjectDetector('tiny-yolov4-coco')` when the pretrained support package is installed; transparently uses GMM + BlobAnalysis otherwise).
- **Embedded Deployment Readiness (PolarFire SoC CoreVectorBlox, analytical)**: FP32 → INT8 calibration achieves **4.0× weight reduction** (24.24 MB → 6.06 MB for Tiny-YOLOv4) with **39.29 dB activation SQNR** (MAE `0.00353`). A 12-byte UART frame at 115,200 baud supports up to **960 Hz** (**3.12% bus utilization at 30 Hz**).

![Real Video Face Tracking](results/vision_video_tracking_panel.png)

### B. 5-Scenario × 4-Controller Ablation Benchmark
Full CSV: [`results/benchmark_metrics.csv`](results/benchmark_metrics.csv) | Summary: [`results/benchmark_summary.txt`](results/benchmark_summary.txt)

| Scenario | Method | Dist RMSE [m] | Final Err [m] | Bearing RMSE [°] | Min Human Dist [m] | Det Ratio [%] | Reacq [s] | Obs Clear [m] | Safe |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **S1 Nominal S-Curve (1.5s occ)** | Baseline P | 2.766 | 4.310 | 1.21 | 2.00 | 40.0 | ∞ | — | ✅ |
| | **PID+KF+APF (Ours)** | **0.343** | **0.007** | **1.30** | **1.46** | **93.9** | **0.02** | — | ✅ |
| **S2 Heavy Occlusion (2.5s occ)** | Baseline P | 3.370 | 5.175 | 3.23 | 2.01 | 36.5 | 13.38 | — | ✅ |
| | **PID+KF+APF (Ours)** | **0.340** | **0.010** | **1.22** | **1.42** | **89.9** | **0.02** | — | ✅ |
| **S3 Sudden Stop** | Baseline P | 0.526 | 0.002 | 0.26 | 1.50 | 100.0 | 0.00 | — | ✅ |
| | **PID+KF+APF (Ours)** | **0.403** | **0.019** | **0.45** | **1.41** | **100.0** | **0.00** | — | ✅ |
| **S4 Noisy 10Hz + 5% Dropouts** | Baseline P | 2.801 | 4.343 | 1.50 | 2.04 | 36.4 | ∞ | — | ✅ |
| | **PID+KF+APF (Ours)** | **0.355** | **0.053** | **1.83** | **1.37** | **89.6** | **0.10** | — | ✅ |
| **S5 Static Obstacle Avoidance** | Baseline P | 0.546 | 0.012 | 1.25 | 1.51 | 100.0 | 0.00 | **-0.40** | ❌ |
| | PID+KF+Sup | 0.252 | 0.018 | 1.27 | 1.47 | 100.0 | 0.00 | **-0.31** | ❌ |
| | **PID+KF+APF (Ours)** | **0.359** | **0.018** | **5.46** | **1.43** | **94.6** | **0.00** | **+0.06** | ✅ |

> **Headline Gains vs. Baseline**: On nominal & heavy occlusion scenarios, steady-state error drops from **4.31–5.18 m → 0.007–0.010 m**, detection ratio jumps from **36.5–40.0% → 89.9–93.9%**, post-occlusion re-acquisition shrinks from **13.38 s / ∞ → 0.02 s**, and in **S5 Static Obstacle Avoidance** our stack is the **only** method that avoids collision (`Obs Clear = +0.06 m`, `Safe = 1`) while retaining **94.6% target lock** and **0.018 m** final tracking error.

![Multi-Scenario Trajectories](results/benchmark_trajectories.png)
![3D Champion Scene](results/champion_3d_scene.png)

### C. Automated Acceptance Tests
`tests/run_verification_suite.m` enforces 9 strict engineering checks (UART CRC fault injection, real-video tracking rate, occlusion recovery, anti-collision margin, noisy 10 Hz bearing RMSE, obstacle clearance & post-avoidance error): **9 / 9 PASSED** (see [`results/verification_report.txt`](results/verification_report.txt)).

---

## 4. How MATLAB, Simulink, and Generative AI Were Used

- **MATLAB & Simulink**: Computer Vision Toolbox (`CascadeObjectDetector`, `PointTracker`, `ForegroundDetector`, `yolov4ObjectDetector` auto-hook), programmatic Simulink model generation (`src/build_tracking_simulink.m`), custom 4-state Kalman Filter & 6-state supervisor FSM, multi-scenario simulation harness, and automated verification suite.
- **Generative AI (Transparent Log — 20/100 Rubric)**: Full prompt-by-prompt log, bugs caught during local MATLAB verification, and engineering fixes are documented in [`AI_USAGE_LOG.md`](AI_USAGE_LOG.md). Crucially, GenAI outputs were **never accepted unverified**: local execution exposed (1) a `0.50 m` pure-P steady-state lag, (2) blind-search lock loss after 1.5 s occlusion, (3) integrator overshoot lock without gentle reverse trimming, (4) an overly aggressive APF repulsion radius that dropped target lock in S5, and (5) a headless R2025b `save_system` notifier quirk. All were diagnosed and resolved through iterative MATLAB R2025b testing.

---

## 5. Quick Start (Reproduce Everything in MATLAB R2025b)

```matlab
% 1. Add project paths
addpath(genpath('src')); addpath('tests');

% 2. Build & run Phase 1 baseline Simulink model
build_tracking_simulink();
run_baseline_sim();

% 3. Run real-video vision pipelines (with CRC-8 UART protocol)
run_face_video_pipeline();
run_person_yolo_pipeline();

% 4. Run 5-scenario x 4-controller benchmark + 3D & KPI plots
run_benchmark_suite();

% 5. Run INT8 CoreVectorBlox deployment readiness analysis
int8_quantization_study();

% 6. Run automated verification suite (9/9 checks)
run_verification_suite();
```

---

## 6. Repository Structure

```text
├── README.md                          # Project overview, results & quick start
├── AI_USAGE_LOG.md                    # Complete Generative AI usage & validation log
├── PROJECT_PLAN.md                    # 5-phase engineering roadmap
├── official_materials/                # Official MathWorks Project #214 materials
├── docs/
│   ├── architecture.md                # Two-board simulation-to-hardware mapping
│   ├── DEMO_VIDEO_SCRIPT.md           # 4-minute video storyboard & narration script
│   └── SUBMISSION_CHECKLIST.md        # Final submission verification checklist
├── src/
│   ├── init_params.m                  # Centralized configuration
│   ├── build_tracking_simulink.m      # Programmatic Simulink model builder
│   ├── run_baseline_sim.m             # Phase 1 baseline simulation runner
│   ├── comm/                          # 12-byte UART binary encoder/decoder (CRC-8)
│   ├── control/                       # TargetKalmanFilter & TrackingSupervisor
│   ├── vision/                        # Real-video face+KLT & YOLO/GMM person pipelines
│   ├── benchmark/                     # 5x4 ablation benchmark & 3D visualizer
│   └── embedded/                      # INT8 quantization & UART bandwidth study
├── tests/
│   └── run_verification_suite.m       # 9 automated PASS/FAIL acceptance tests
└── results/                           # Generated CSVs, reports & high-res figures
```
