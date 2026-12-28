# Autonomous Face Detection & Human Tracking Robot (MATLAB/Simulink + SolidCraft CAD + INT8 YOLO)

[![Competition](https://img.shields.io/badge/MathWorks-Global%20Student%20Challenge-0076A8?style=flat&logo=mathworks)](https://www.mathworks.com/academia/student-challenge.html)
[![Track](https://img.shields.io/badge/Track-Robotics%20%26%20Embedded%20AI-2EA44F?style=flat)](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/tree/main/projects/Face%20Detection%20and%20Human%20Tracking%20Robot)
[![MATLAB](https://img.shields.io/badge/MATLAB%20%26%20Simulink-R2025b-orange?style=flat)](https://www.mathworks.com/products/matlab.html)
[![CAD](https://img.shields.io/badge/3D%20CAD-SolidCraft%20STEP%20%2B%20.sc-7C3AED?style=flat)](cad/HumanTrackingRobot.step)
[![Verification](https://img.shields.io/badge/Core%20Tests-9%2F9%20PASSED%20(16%2F16%20Extended)-brightgreen?style=flat)](results/verification_report.txt)

A simulation-first, hardware-aligned robotics solution to MathWorks Challenge Project **#214: Face Detection and Human Tracking Robot** (in collaboration with **Microchip Technology Inc.**).

---

## 1. Problem Statement & Motivation

Autonomous human-tracking robots are vital for assistive robotics, smart home security, and safe human-robot interaction. Naive vision-based trackers suffer from three practical engineering failure modes:
1. **Steady-state following lag** under pure proportional control ($e_{ss} \approx v_{\text{human}} / K_{p,v} = 0.50\text{ m}$).
2. **Target loss during brief occlusions** (blind fixed-rate spinning sweeps past the target and never recovers).
3. **Unsafe motion around static obstacles and sudden human stops** (no velocity feedforward, acceleration limiting, or anti-collision priority).

This repository solves all three challenges in **MATLAB R2025b & Simulink**, backed by **real pretrained YOLOv8n / YOLO11n + Static INT8 ONNX quantization**, a **12-byte CRC-8 UART protocol**, a **4-state Polar Kalman Filter**, a **6-state supervisory FSM**, **Artificial Potential Field (APF) obstacle avoidance**, a **14-body parametric SolidCraft 3D CAD assembly (`.step` + `.sc`)**, and a **4:00 Full-HD narrated MP4 demo video**.

---

## 2. Parametric 3D Robot Design (SolidCraft CAD + STEP Export)

Designed parametrically in **SolidCraft** (`cad/HumanTrackingRobot.sc` and ISO 10303-21 `cad/HumanTrackingRobot.step`) to match our exact Simulink kinematic parameters (`wheelbase = 300 mm`, `wheel_d = 100 mm`, `chassis = 320 × 240 mm`) and Project #214's two-board Microchip hardware layout:

- **14 Discrete Functional Bodies, 0 Mechanical Interferences (`inspect.interference = 0`)**:
  - `Chassis_Base` (anodized aluminum deck, integrated motor brackets, drive axles, rear caster housing, 8 PCB standoffs, 4 canopy pillars)
  - `Wheel_Tire_L/R` & `Wheel_Hub_L/R` (100 mm rubber tires + anodized alloy hubs on 300 mm track) + `Caster_Wheel` (rear ground-contact support at $Z = 0$)
  - **Dual-Board Electronics Bay**: `PolarFire_SoC_Board` (emerald PCB) + `PolarFire_Heatsink` (CoreVectorBlox FPGA/SoC finned heatsink) + `ATSAME70_MCU_Board` (crimson real-time motor control PCB) + `Battery_Pack` (4S LiPo)
  - `Upper_Shell` (4 mm hollowed translucent polycarbonate protective canopy)
  - `Camera_Mast` + `Camera_Gimbal_Head` + `Camera_Optic_Glass` (elevated AI vision pod with RGB face/person lens + twin ToF rangefinders)

| Translucent Canopy Isometric Render | Internal Dual-Board Layout (0 Overlaps) |
| :---: | :---: |
| ![SolidCraft Isometric Render](results/robot_cad_iso.png) | ![SolidCraft Internal Labeled Render](results/robot_cad_internal.png) |

---

## 3. System Architecture & Persisted Simulink Models

Both Simulink `.slx` models are **persisted on disk** under `models/` and verified to load and simulate cleanly via `load_system` + `sim`:
- [`models/HumanTrackingRobotSim.slx`](models/HumanTrackingRobotSim.slx) — Phase 1 pure-proportional baseline model ([diagram](results/simulink_model_diagram.png)).
- [`models/ChampionTrackingRobotSim.slx`](models/ChampionTrackingRobotSim.slx) — Full two-board closed-loop architecture with 50 Hz discrete ZOH sampling, `PolarFire_Perception_UART_TX` (12-byte CRC-8 framing), and `ATSAME70_KF_Supervisor_APF` (`FinalErr = 0.009 m`, `MinObsClr = +0.038 m`, `CRC = 100.0%`).

![Champion Simulink Block Diagram](results/champion_simulink_diagram.png)

| Subsystem Node | Project #214 Hardware | Implementation |
| :--- | :--- | :--- |
| **Perception Node** | PolarFire SoC Video Kit (FPGA + CoreVectorBlox INT8) | `src/vision/run_face_video_pipeline.m` (Cascade + KLT) & `src/vision/yolo_real_comparison.py` (YOLOv8n, YOLO11n, Per-Channel Conv Static INT8 ONNX) |
| **Inter-Board Link** | UART / SPI Serial Bus | `src/comm/encode_uart_frame.m` & `decode_uart_frame.m` (12-byte binary frame, `0xAA 0x55` header, CRC-8 poly `0x07`, 3.12% bus load @ 30 Hz / 115,200 baud) |
| **Supervisor & Control** | ATSAME70-XULT (Arm Cortex-M7) | `src/control/TargetKalmanFilter.m` (4-state polar KF with ego-motion compensation), `src/control/TrackingSupervisor.m` (6-state FSM), conditional-integral PI/PD + FF + APF |
| **3D Chassis & Plant** | Differential-Drive Robot | `cad/HumanTrackingRobot.step` (`L = 0.30 m`, `r = 0.05 m`), `models/ChampionTrackingRobotSim.slx` |

---

## 4. Key Experimental Results

### A. Real-Video Deep-Learning YOLO Comparison & Static INT8 Quantization
Full metrics JSON: [`results/yolo_benchmark_metrics.json`](results/yolo_benchmark_metrics.json)

| Pipeline / Model | Target Video | Model Size | Det / Lock Rate | Mean Conf / Agreement | Speed (CPU) | Key Finding |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| **Cascade + KLT Face Tracker** (MATLAB) | `visionface.avi` | Built-in | **100.0%** (65/65) | Range `1.27 ± 0.03 m` | **34.1 FPS** | 100% UART CRC-8 pass |
| **Classical GMM + Blob** (MATLAB) | `atrium.mp4` | — | 82.2% | — | 65.6 FPS | Merges close pedestrians; sensitive to pauses |
| **YOLOv8n (FP32 PyTorch)** | `atrium.mp4` | 6.25 MB (`.pt`) | **82.22%** (76 inst)* | Conf `0.776` | **37.1 FPS** | Clean individual boxes (100% of active person frames) |
| **YOLO11n (FP32 PyTorch)** | `atrium.mp4` | 5.35 MB (`.pt`) | **82.22%** (74 inst)* | Conf `0.790` | **32.2 FPS** | Highest single-stage person confidence |
| **YOLOv8n (FP32 ONNX opset 17)** | `atrium.mp4` | 12.23 MB | **82.22%** (75 inst)* | Conf `0.782` | 24.6 FPS | Exported to `models/yolov8n.onnx` |
| **YOLOv8n (Per-Channel Static INT8 ONNX)** | `atrium.mp4` | **3.43 MB (3.56× smaller)** | **82.22%** (74 inst)* | **FP32-INT8 IoU = `0.9409`** (`Δconf = 0.0187`) | **25.5 FPS** | Zero detection-rate drop after excluding DFL decode head |
| **Two-Stage YOLOv8n-INT8 + Face Lock** | `visionface.avi` | **3.43 MB** | **100.0% Dual Lock** | Person + Face simultaneous | Real-time | Ready for CoreVectorBlox NNA + ROI face lock |

*\*Note: In `atrium.mp4` evaluation frames 31–120 (90 frames), frames 31–46 show an empty atrium walkway before the pedestrian enters at frame 47 (74/90 = 82.22% = **100% recall on all frames containing a human**).*

![Real YOLO vs GMM & INT8 Verification](results/yolo_vs_gmm_comparison.png)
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
| | **PID+KF+APF (Ours)** | **0.359** | **0.018** | **5.46** | **1.43** | **94.6** | **0.00** | **+0.063** | ✅ |

![Multi-Scenario Trajectories](results/benchmark_trajectories.png)
![3D Champion Scene](results/champion_3d_scene.png)

### C. Narrated 4-Minute Demo Video & Automated Acceptance Tests
- **Full-HD Narrated Demo Video (`04:00`, 1920×1080, H.264 + AAC + SRT)**: Generated automatically via [`src/video/generate_demo_video.py`](src/video/generate_demo_video.py) into `results/GlobalStudentChallenge2026_DemoVideo.mp4` alongside [`results/GlobalStudentChallenge2026_Subtitles.srt`](results/GlobalStudentChallenge2026_Subtitles.srt) and [`docs/DEMO_VIDEO_SCRIPT.md`](docs/DEMO_VIDEO_SCRIPT.md).
- **Cover and GIF**: [`results/video_cover_thumbnail.png`](results/video_cover_thumbnail.png), [`results/hero_live_demo.gif`](results/hero_live_demo.gif).
- **Automated Verification Suite ([`results/verification_report.txt`](results/verification_report.txt))**: **9 / 9 Core KPIs PASSED** + **7 / 7 Extended Championship Deliverables PASSED (16 / 16 Total)**.

### D. Monte Carlo Robustness, Multi-Person ID, Energy and Safety
These numbers come from the local result files. The 2/200 and 4/200 violation counts were recomputed from `results/monte_carlo_results.mat`.

| Check | Measured result | Source |
| :--- | :--- | :--- |
| 200-trial Monte Carlo | Success `88.0%`, collision-free `97.0%`, median final error `0.015 m` | [`results/monte_carlo_summary.txt`](results/monte_carlo_summary.txt) |
| Worst-case min human distance in those 200 trials | `0.347 m` | same file; **2 / 200** trials went to `<= 0.55 m` |
| Obstacle collisions in those 200 trials | **4 / 200** trials had obstacle clearance `<= 0` | recomputed from `results/monte_carlo_results.mat` |
| Multi-person ID retention | Retention `99.1%`, final lock `100.0%`, mean ID switches `3.06` | [`results/multiperson_id_summary.txt`](results/multiperson_id_summary.txt) |
| Energy and barrier | Mean power `7.98 W`, runtime `7.88 h`, S1–S5 barrier margin `+0.75 m` | [`results/energy_safety_summary.txt`](results/energy_safety_summary.txt) |

The S1–S5 barrier check and the 200-trial Monte Carlo are different tests. The formal barrier result does **not** mean every randomized trial stayed outside `0.55 m`.

![Monte Carlo robustness](results/monte_carlo_robustness.png)
![Multi-person ID retention](results/multiperson_id_retention.png)
![Energy and safety barrier](results/energy_and_safety_barrier.png)
![Demo video cover](results/video_cover_thumbnail.png)

---

## 5. Generative AI Usage & Engineering Validation (20/100 Rubric)

Full audit trail: [`AI_USAGE_LOG.md`](AI_USAGE_LOG.md). Every AI-assisted script, Simulink model, SolidCraft 3D CAD feature, and quantized neural network was executed and verified locally—catching and resolving real engineering bugs including:
1. Pure-P steady-state velocity lag ($0.50\text{ m}$) and blind-search occlusion lock loss.
2. Integrator overshoot lock when the human stops (fixed via conditional leak + `-0.35 m/s` gentle reverse trimming).
3. APF obstacle repulsion vs. camera FOV target-lock trade-off in S5.
4. YOLOv8 concatenated Detect-head `[0..640]` box vs. `[0..1]` probability scale collapse under naive full-graph INT8 quantization (resolved via Per-Channel Conv QDQ quantization + letterbox preprocessing, restoring **IoU = 0.941** and **100% recall**).
5. Headless R2025b `save_system` Java `FileSystemNotifier` rename recovery to persist both `.slx` models cleanly on disk.

---

## 6. Quick Start (Reproduce Everything)

```matlab
% Inside MATLAB R2025b:
addpath(genpath('src')); addpath('tests');

build_tracking_simulink();      % Persist & verify models/HumanTrackingRobotSim.slx
build_champion_simulink();      % Persist & verify models/ChampionTrackingRobotSim.slx
run_baseline_sim();             % Phase 1 baseline metrics & plots
run_face_video_pipeline();      % Real-video Cascade + KLT + CRC-8 UART
run_person_yolo_pipeline();     % MATLAB person detection pipeline
run_benchmark_suite();          % 5-scenario x 4-controller benchmark + 3D view
run_monte_carlo_suite(200);     % 200-trial robustness study
run_multiperson_id_test();      % 100-trial multi-person ID retention
run_energy_and_safety_analysis(); % endurance + kinematic barrier
int8_quantization_study();      % CoreVectorBlox INT8 & UART link budget
run_verification_suite();       % 9/9 Core + 7/7 Extended checks (16/16 PASS)
```

```powershell
# Optional: Re-run real YOLOv8n/YOLO11n + Static INT8 QDQ benchmark & 4:00 1080p MP4 generator
E:\miniconda\envs\yolo\python.exe src/vision/yolo_real_comparison.py
E:\miniconda\envs\yolo\python.exe src/video/generate_demo_video.py
```

---

## 7. Repository Structure

```text
├── README.md                          # Project overview, CAD, YOLO INT8, results & quick start
├── AI_USAGE_LOG.md                    # Complete Generative AI usage & validation audit log
├── PROJECT_PLAN.md                    # 5-phase engineering roadmap
├── cad/
│   ├── HumanTrackingRobot.sc          # Parametric 14-body SolidCraft native 3D CAD assembly
│   ├── HumanTrackingRobot.step        # ISO 10303-21 STEP export (0 interferences)
│   └── HumanTrackingRobot_script.json # Replayable parametric feature build script
├── models/
│   ├── HumanTrackingRobotSim.slx      # Persisted Phase 1 baseline Simulink model
│   ├── ChampionTrackingRobotSim.slx   # Persisted full two-board Champion Simulink model
│   └── yolov8n_int8.onnx              # Calibrated Static INT8 QDQ YOLOv8n model (3.43 MB)
├── official_materials/                # Official MathWorks Project #214 reference docs
├── docs/
│   ├── architecture.md                # Two-board simulation-to-hardware mapping
│   ├── DEMO_VIDEO_SCRIPT.md           # 4-minute video storyboard & narration script
│   └── SUBMISSION_CHECKLIST.md        # Final submission verification checklist
├── src/
│   ├── init_params.m                  # Centralized parameters (L=0.30m, r=0.05m)
│   ├── build_tracking_simulink.m      # Baseline Simulink builder & .slx persister
│   ├── build_champion_simulink.m      # Champion Simulink builder & .slx persister
│   ├── run_baseline_sim.m             # Baseline runner
│   ├── comm/                          # 12-byte UART binary encoder/decoder (CRC-8)
│   ├── control/                       # TargetKalmanFilter & TrackingSupervisor
│   ├── vision/                        # KLT face pipeline + real YOLOv8n/11n/INT8 benchmark
│   ├── benchmark/                     # 5x4 ablation benchmark & 3D visualizer
│   ├── embedded/                      # INT8 quantization & UART bandwidth study
│   └── video/                         # Automated 4:00 1080p narrated MP4 video generator
├── tests/
│   └── run_verification_suite.m       # 9/9 Core + 4/4 Extended automated acceptance tests
└── results/                           # Generated CSVs, JSONs, diagrams, renders & MP4/SRT
```
