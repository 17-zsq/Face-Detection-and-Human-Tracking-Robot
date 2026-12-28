# Final Submission Checklist (Deadline: 2027-03-05 13:00 EST)

- [x] **Official Project #214 materials** downloaded to `official_materials/`
- [x] **Modular MATLAB & Simulink code** created and verified in R2025b (`src/`)
- [x] **Real-video face detection + KLT tracking** validated (`results/vision_video_tracking_panel.png`, 34.1 FPS, 100% track rate)
- [x] **Person detection pipeline** with `yolov4ObjectDetector` auto-select + GMM fallback (`results/vision_person_pipeline_panel.png`, 65.6 FPS)
- [x] **12-byte UART binary protocol + CRC-8 fault rejection** verified (`src/comm/`)
- [x] **5-scenario × 4-controller ablation benchmark + 3D visualization** completed (`results/benchmark_metrics.csv`, `benchmark_trajectories.png`, `benchmark_kpi_comparison.png`, `champion_3d_scene.png`)
- [x] **INT8 CoreVectorBlox deployment readiness study** completed (`results/int8_quantization_readiness.png`)
- [x] **Automated acceptance test suite**: 9/9 PASSED (`results/verification_report.txt`)
- [x] **English `README.md`** and complete **`AI_USAGE_LOG.md`** finalized
- [x] **4-minute video script & storyboard** ready (`docs/DEMO_VIDEO_SCRIPT.md`)
- [ ] *(User action)* Run `build_tracking_simulink()` once inside **MATLAB Desktop GUI** to persist `models/HumanTrackingRobotSim.slx` (optional, since `-batch` builds in memory cleanly)
- [ ] *(User action)* Push this local Git repo to a **public GitHub repository** (`git remote add origin <URL> && git push -u origin main`)
- [ ] *(User action)* Record 4-minute video following `docs/DEMO_VIDEO_SCRIPT.md`, upload to YouTube/BiliBili with `#GlobalStudentChallenge2026` in title
- [ ] *(User action)* Submit GitHub URL + Video URL via the official MathWorks Global Student Challenge form **before 2027-03-05 13:00 EST** (recommended: 2027-03-02)
