# Project Plan: Face Detection and Human Tracking Robot

- **Competition**: MathWorks Global Student Challenge 2026 (Theme: *Solving Engineered Systems Problems with Generative AI*)
- **Track**: Robotics
- **Base Challenge Project**: [Face Detection and Human Tracking Robot (Project #214)](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/tree/main/projects/Face%20Detection%20and%20Human%20Tracking%20Robot)
- **Submission Deadline**: **2027-03-05 13:00 EST**
- **Current status**: Simulation deliverables are implemented and locally verified. Remaining user actions are video upload and the official GSC submission form.

## Completed engineering work

- Official Project #214 materials stored in `official_materials/`
- Baseline and champion Simulink models persisted under `models/`
- MATLAB Cascade + KLT face tracking on `visionface.avi`
- MATLAB person detection via YOLOv8n ONNX, with native YOLOv4 as the Computer Vision Toolbox path
- Real-video closed loop: face measurements -> CRC-8 UART -> champion controller
- Stateflow 6-state supervisor chart
- 5-scenario x 4-controller benchmark, 200-trial Monte Carlo, multi-person Re-ID, energy/safety analysis
- INT8 readiness report aligned to measured YOLOv8n ONNX numbers
- SolidCraft 14-body CAD, English README, AI usage log, 4:00 demo video

## Remaining submission actions

- Upload the demo video to YouTube or BiliBili with `#GlobalStudentChallenge2026`
- Register and submit on the Global Student Challenge page, not the older Excellence in Innovation forms
- Optional future work: PolarFire SoC + ATSAME70 hardware bring-up if the boards become available
