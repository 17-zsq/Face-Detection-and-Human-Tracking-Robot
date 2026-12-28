# Project Plan: Face Detection and Human Tracking Robot

- **Competition**: MathWorks Global Student Challenge (Theme: *Solving Engineered Systems Problems with Generative AI*)
- **Track**: Robotics
- **Base Challenge Project**: [Face Detection and Human Tracking Robot (Project #214)](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/tree/main/projects/Face%20Detection%20and%20Human%20Tracking%20Robot) — in collaboration with Microchip Technology Inc.
- **Submission Deadline**: **2027-03-05 13:00 EST** (~9.5 weeks from 2026-12-28)
- **Simulation Policy**: Pure simulation (MATLAB/Simulink) with clear hardware-software co-design mapping to PolarFire SoC Video Kit + ATSAME70-XULT.
- **Deliverables**:
  1. Public English GitHub repository with complete code, Simulink models, reproducible results, and `README.md`
  2. Explicit Generative AI usage documentation (`AI_USAGE_LOG.md` + README summary) — **20/100 rubric weight**
  3. Demo video (3–5 min recommended, strictly < 6 min) tagged `#GlobalStudentChallenge2026`, showing problem overview, Simulink demo, and GenAI integration

---

## Phased Roadmap

### Phase 1: Project Setup, Official Materials & Baseline Simulink Loop (Week 1: Dec 28 – Jan 03) — *Current Step*
- [x] Retrieve official Project #214 README, Robotics megatrend, and hub guidelines into `official_materials/`.
- [x] Audit local environment: MATLAB R2025b (full toolbox suite incl. Computer Vision, Deep Learning, Robotics System, Navigation, Sensor Fusion, Stateflow, Embedded Coder, Simulink 3D Animation).
- [x] Initialize `AI_USAGE_LOG.md` and `docs/architecture.md`.
- [x] Build centralized parameter script `src/init_params.m`.
- [x] Programmatically generate baseline closed-loop Simulink model `models/HumanTrackingRobotSim.slx` (target trajectory → virtual camera/face sensor → tracking controller → differential-drive kinematics).
- [x] Run baseline simulation and generate quantitative metrics & summary plots in `results/`.
- [x] Create vision perception module check & demo script `src/vision/detect_face_human_demo.m`.

### Phase 2: Vision Perception Pipeline (YOLO + Face Detection) & Stateflow Supervisor (Weeks 2–3: Jan 04 – Jan 17)
- Integrate YOLO-based person detection (`yolov4ObjectDetector` or `yolov2ObjectDetector` with built-in/pretrained weights) + face detection (`vision.CascadeObjectDetector` / CNN face detector) for two-stage human & face perception.
- Validate offline on recorded test video / synthetic rendered frames; measure FPS, detection rate, precision/recall, and bounding-box jitter.
- Replace simple gating logic in Simulink with a **Stateflow** supervisory state machine (`SEARCH`, `TRACK_FACE`, `TRACK_BODY`, `HOLD_DISTANCE`, `LOST_RECOVERY`, `SAFE_STOP`).
- Define explicit UART/SPI-like binary message bus struct (simulating PolarFire SoC → ATSAME70-XULT link).

### Phase 3: Advanced Estimation, Control & 3D Simulation Environment (Weeks 4–6: Jan 18 – Feb 07)
- Add **Kalman Filter / EKF** (`trackingKF` / `trackingEKF`) to smooth noisy vision bearing/range measurements and predict target pose during brief occlusions.
- Upgrade tracking controller (PID tuning via Control System Toolbox or MPC / Pure Pursuit comparison) and add obstacle avoidance (e.g., VFH / LiDAR or ultrasonic safety ring).
- Build quantitative benchmark suite comparing:
  - Baseline P/PD vs. Tuned PID vs. PID + KF under occlusion and noisy detections.
  - Scenarios: straight walk, S-curve, sudden stop, rapid turn, 2-second occlusion, multi-person distractor.
- Optional: 3D visualization with `Simulink 3D Animation` or `Simscape Multibody` / custom SolidCraft chassis export.

### Phase 4: Embedded Readiness, Testing & Quantitative Verification (Week 7: Feb 08 – Feb 14)
- Show INT8 quantization / export readiness concept (`Deep Learning Toolbox` / `Fixed-Point Designer`) referencing CoreVectorBlox deployment path.
- Add automated verification scripts (`MATLAB Test` / regression checks) for key KPIs:
  - Steady-state distance error ($< 0.10$ m)
  - Heading tracking RMSE ($< 5^\circ$)
  - Safe stopping margin (never collide, min distance $> 0.6$ m)
  - Occlusion re-acquisition time ($< 2.0$ s)

### Phase 5: Polish, English GitHub Repo & Demo Video (Weeks 8–9: Feb 15 – Mar 05)
- Translate/finalize English `README.md`, architecture diagrams, and `AI_USAGE_LOG.md`.
- Record and edit 3.5–4.5 min demo video (Problem → Simulink Live Demo → Vision/YOLO Integration → Quantitative Results → GenAI Workflow & Validation).
- Push to public GitHub repository, verify **Open in MATLAB Online** compatibility / clean reproduction from scratch.
- Submit before **2027-03-05 13:00 EST** (target early submission by 2027-03-02).
