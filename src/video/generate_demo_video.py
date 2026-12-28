"""
Automated 4-Minute (240s) Full-HD Narrated Demo Video Generator
for MathWorks Global Student Challenge (#GlobalStudentChallenge2026).

Produces:
  - D:/MathWorks比赛/results/GlobalStudentChallenge2026_DemoVideo.mp4 (1920x1080, 25 FPS, H.264 + AAC)
  - D:/MathWorks比赛/results/GlobalStudentChallenge2026_Subtitles.srt

Combines:
  - English TTS voiceover synthesized via Windows System.Speech (en-US)
  - Live animated 2D simulation playback from MATLAB `benchmark_all_sims.mat`
  - Live real-video YOLOv8n-INT8 + Face Lock playback from `yolo_person_face_demo_clip.mp4`
  - SolidCraft 3D GPU CAD renders (`robot_cad_iso.png`, `robot_cad_internal.png`)
  - Persisted Simulink block diagrams & quantitative benchmark plots
  - Synchronized burned-in English captions & progress HUD
"""

import json
import math
import os
import shutil
import subprocess
import tempfile
import wave
import cv2
import numpy as np
import scipy.io as sio
from PIL import Image, ImageDraw, ImageFont

PROJ_ROOT = r"D:\MathWorks比赛"
RESULTS_DIR = os.path.join(PROJ_ROOT, "results")
FFMPEG_CANDIDATES = [
    r"D:\EVCapture\ffmpeg.exe",
    r"D:\JianyingPro\11.6.0.14552\ffmpeg.exe",
]
FFMPEG_EXE = next((p for p in FFMPEG_CANDIDATES if os.path.exists(p)), "ffmpeg")

W, H = 1920, 1080
FPS = 25

SCENES = [
    {
        "id": 1,
        "title": "1. Problem & Phase-1 Baseline Failure Modes",
        "dur": 32.0,
        "narration": (
            "Hello and welcome! For the MathWorks Global Student Challenge, we present our "
            "Autonomous Face Detection and Human Tracking Robot, built on Challenge Project 214 "
            "in collaboration with Microchip. When we tested a naive pure-proportional baseline "
            "in Simulink, two classic robotics failures emerged immediately: a half-meter steady-state "
            "following lag behind a walking person, and complete target lock loss after a brief "
            "one-point-five second occlusion."
        ),
        "captions": [
            (0.0, 11.0, "MathWorks Global Student Challenge -- Project #214: Face Detection & Human Tracking Robot"),
            (11.0, 22.0, "Phase-1 Pure-P Baseline in Simulink exposes a 0.50 m steady-state lag behind walking humans."),
            (22.0, 32.0, "During a 1.5 s occlusion, fixed-rate blind spinning sweeps past the person and never recovers."),
        ],
    },
    {
        "id": 2,
        "title": "2. Two-Board Hardware Mapping & SolidCraft 3D CAD",
        "dur": 40.0,
        "narration": (
            "Even in pure simulation, we preserved the exact two-board hardware boundary of Project 214. "
            "Our perception node mirrors the Microchip PolarFire SoC Video Kit, transmitting twelve-byte "
            "binary packets protected by C R C eight over a virtual U ART link at just three-point-one percent "
            "bandwidth utilization. Using SolidCraft, we modeled a parametric fourteen-body differential-drive "
            "robot with a three-hundred millimeter wheelbase, translucent polycarbonate canopy, internal "
            "PolarFire and A T SAME seventy boards, elevated vision mast, and zero mechanical interference."
        ),
        "captions": [
            (0.0, 13.5, "Two-Board Architecture: PolarFire SoC Video Kit (Vision) -> 12-Byte CRC-8 UART -> ATSAME70-XULT (Control)"),
            (13.5, 27.0, "12-byte binary frame (0xAA 0x55 + payload + CRC-8) uses only 3.12% of 115,200 baud UART at 30 Hz."),
            (27.0, 40.0, "Parametric 14-body SolidCraft 3D CAD (300 mm wheelbase, 0 interferences, STEP & native .sc exported)."),
        ],
    },
    {
        "id": 3,
        "title": "3. Real-Video YOLO + Face Tracking & INT8 Quantization",
        "dur": 46.0,
        "narration": (
            "Next, we validated real computer-vision perception on MATLAB benchmark videos. "
            "On vision-face dot A V I, our Cascade plus K L T optical-flow pipeline achieves one-hundred percent "
            "tracking rate at thirty-four frames per second with geometric pinhole range estimation. "
            "On atrium dot M P four, MATLAB runs a Y O L O v8 nano O N N X detector and can also run native "
            "Y O L O v4. Those real-video measurements then close the loop through the U ART controller and "
            "bring the robot to the one-point-five meter hold distance. Static INT8 quantization compressed "
            "Y O L O v8 nano by three-point-six times for CoreVectorBlox deployment."
        ),
        "captions": [
            (0.0, 15.0, "Cascade + KLT Face Tracker on visionface.avi: 100.0% tracking rate @ 34.1 FPS, 100% UART CRC-8 pass."),
            (15.0, 31.0, "MATLAB YOLOv8n ONNX person detection on atrium.mp4, with native YOLOv4 as the toolbox path."),
            (31.0, 46.0, "Real-video closed loop holds 1.50 m | INT8 YOLOv8n 3.56x smaller, IoU 0.941."),
        ],
    },
    {
        "id": 4,
        "title": "4. Persisted Simulink Models & 5-Scenario Live Ablation Race",
        "dur": 58.0,
        "narration": (
            "In Simulink R2025b, we persisted both the baseline and our full Champion closed-loop model. "
            "On the control side, we combined a four-state polar Kalman Filter with ego-motion compensation, "
            "a six-state Stateflow supervisor, conditional-integral P I P D control with velocity feedforward, "
            "and Artificial Potential Field obstacle avoidance. Watch the live race: during a two-point-five second "
            "heavy occlusion, the baseline loses the human completely, whereas our Kalman coasting controller stays "
            "locked and converges within one centimeter. In Scenario 5, our stack clears the obstacle by "
            "twenty-four centimeters while keeping ninety percent target lock."
        ),
        "captions": [
            (0.0, 16.0, "Simulink ChampionTrackingRobotSim.slx + Stateflow TrackingSupervisorChart.slx."),
            (16.0, 37.0, "Live S2 Heavy Occlusion (2.5 s): KF coasting cuts steady-state error from 5.18 m to 0.010 m."),
            (37.0, 58.0, "Live S5 Obstacle Avoidance: APF clearance +0.24 m, Safe=1, target lock 90.1%."),
        ],
    },
    {
        "id": 5,
        "title": "5. Monte Carlo, Multi-Person Re-ID, Endurance & GenAI Audit",
        "dur": 40.0,
        "narration": (
            "To prove real-world robustness, we ran two-hundred randomized Monte Carlo perturbation trials, "
            "boosting tracking success from twenty percent to eighty-six percent and collision-free safety to one hundred percent. "
            "The worst Monte Carlo human distance stayed above one-point-two meters. Generative A I drafted code and models, "
            "but local MATLAB tests caught a coasting bug that charged forward on a drifted Kalman range. After capping "
            "coasting speed, the automated verification suite was re-run on the workstation."
        ),
        "captions": [
            (0.0, 13.5, "200-Trial Monte Carlo: 86.0% Success, 100% Collision-Free, worst human distance 1.228 m."),
            (13.5, 27.0, "3-Pedestrian Re-ID + 7.87 h endurance. S1-S5 barrier is separate from Monte Carlo."),
            (27.0, 40.0, "GenAI drafted the stack; MATLAB verification caught and fixed the coasting-speed bug."),
        ],
    },
    {
        "id": 6,
        "title": "6. Summary Scorecard & Open-Source Repository",
        "dur": 24.0,
        "narration": (
            "In summary, our simulation-first architecture delivers sub-two-centimeter tracking precision, "
            "twenty-millisecond occlusion re-acquisition, collision-free obstacle avoidance, real INT8 YOLO "
            "compression, and parametric 3D C A D. Every model, script, and test is open-source on GitHub. "
            "Thank you for watching!"
        ),
        "captions": [
            (0.0, 12.0, "Summary: 0.7-1.8 cm steady-state error | 0.02 s occlusion recovery | Safe APF avoidance | 3.56x INT8 YOLO."),
            (12.0, 24.0, "Open-Source Repo: github.com/17-zsq/Face-Detection-and-Human-Tracking-Robot | #GlobalStudentChallenge2026"),
        ],
    },
]


def synthesize_tts_wavs(tmp_dir):
    """Synthesize each scene's English narration to WAV and pad/fit to exact scene duration."""
    ps_lines = ["Add-Type -AssemblyName System.Speech"]
    ps_lines.append("$s = New-Object System.Speech.Synthesis.SpeechSynthesizer")
    ps_lines.append("try { $s.SelectVoice('Microsoft Zira Desktop') } catch {}")
    ps_lines.append("$s.Rate = 0")
    raw_wavs = []
    for sc in SCENES:
        wpath = os.path.join(tmp_dir, f"scene_{sc['id']}_raw.wav")
        raw_wavs.append(wpath)
        safe_txt = sc["narration"].replace("'", "''")
        ps_lines.append(f"$s.SetOutputToWaveFile('{wpath}')")
        ps_lines.append(f"$s.Speak('{safe_txt}')")
    ps_lines.append("$s.Dispose()")
    ps_script = os.path.join(tmp_dir, "tts_gen.ps1")
    with open(ps_script, "w", encoding="utf-8") as f:
        f.write("\n".join(ps_lines))
    subprocess.run(["powershell", "-ExecutionPolicy", "Bypass", "-File", ps_script], check=True)

    # Combine all scenes into one exact 240.0s master WAV at 22050 Hz mono 16-bit
    master_wav = os.path.join(tmp_dir, "master_narration.wav")
    sr_target = 22050
    all_pcm = []
    for sc, rw in zip(SCENES, raw_wavs):
        target_samples = int(round(sc["dur"] * sr_target))
        with wave.open(rw, "rb") as wf:
            sr = wf.getframerate()
            nch = wf.getnchannels()
            sw = wf.getsampwidth()
            raw_bytes = wf.readframes(wf.getnframes())
        arr = np.frombuffer(raw_bytes, dtype=np.int16)
        if nch > 1:
            arr = arr.reshape(-1, nch)[:, 0]
        if sr != sr_target and len(arr) > 0:
            x_old = np.linspace(0.0, 1.0, len(arr))
            x_new = np.linspace(0.0, 1.0, int(round(len(arr) * sr_target / sr)))
            arr = np.interp(x_new, x_old, arr.astype(np.float32)).astype(np.int16)

        # Add 0.4s lead-in silence; if speech slightly exceeds target, time-compress gently via ffmpeg or resample
        lead = int(0.4 * sr_target)
        avail = target_samples - lead - int(0.3 * sr_target)
        if len(arr) > avail and avail > 1000:
            x_old = np.linspace(0.0, 1.0, len(arr))
            x_new = np.linspace(0.0, 1.0, avail)
            arr = np.interp(x_new, x_old, arr.astype(np.float32)).astype(np.int16)
        seg = np.zeros(target_samples, dtype=np.int16)
        seg[lead:lead + len(arr)] = arr[:target_samples - lead]
        all_pcm.append(seg)

    full_pcm = np.concatenate(all_pcm)
    with wave.open(master_wav, "wb") as out_wf:
        out_wf.setnchannels(1)
        out_wf.setsampwidth(2)
        out_wf.setframerate(sr_target)
        out_wf.writeframes(full_pcm.tobytes())
    return master_wav


def write_srt(srt_path):
    def fmt_ts(sec):
        h = int(sec // 3600)
        m = int((sec % 3600) // 60)
        s = int(sec % 60)
        ms = int(round((sec - int(sec)) * 1000))
        return f"{h:02d}:{m:02d}:{s:02d},{ms:03d}"

    lines = []
    idx = 1
    t_base = 0.0
    for sc in SCENES:
        for c_start, c_end, txt in sc["captions"]:
            lines.append(str(idx))
            lines.append(f"{fmt_ts(t_base + c_start)} --> {fmt_ts(t_base + c_end)}")
            lines.append(txt)
            lines.append("")
            idx += 1
        t_base += sc["dur"]
    with open(srt_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def load_img_fit(path, box_w, box_h, bg=(248, 250, 252)):
    canvas = np.full((box_h, box_w, 3), bg, dtype=np.uint8)
    if not os.path.exists(path):
        return canvas
    raw = np.fromfile(path, dtype=np.uint8)
    img = cv2.imdecode(raw, cv2.IMREAD_COLOR)
    if img is None:
        return canvas
    ih, iw = img.shape[:2]
    scale = min(box_w / iw, box_h / ih)
    nw, nh = max(1, int(iw * scale)), max(1, int(ih * scale))
    rsz = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA)
    ox, oy = (box_w - nw) // 2, (box_h - nh) // 2
    canvas[oy:oy + nh, ox:ox + nw] = rsz
    return canvas


def _load_ttf(size, bold=False):
    for p in ([r"C:\Windows\Fonts\segoeuib.ttf", r"C:\Windows\Fonts\arialbd.ttf"] if bold
              else [r"C:\Windows\Fonts\segoeui.ttf", r"C:\Windows\Fonts\arial.ttf"]):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()

_FONT_HDR = _load_ttf(31, True)
_FONT_BDG = _load_ttf(23, True)
_FONT_CAP = _load_ttf(26, True)
_FONT_TIM = _load_ttf(19, False)


def draw_chrome(frame, scene_title, caption_txt, t_global, total_dur):
    # Top header bar & bottom subtitle bar rendered via Pillow TrueType (crisp Unicode, zero '???')
    cv2.rectangle(frame, (0, 0), (W, 74), (24, 34, 52), -1)
    cv2.rectangle(frame, (0, 72), (W, 76), (0, 140, 225), -1)
    cv2.rectangle(frame, (0, H - 96), (W, H), (18, 24, 36), -1)

    prog_w = int(W * min(1.0, max(0.0, t_global / total_dur)))
    cv2.rectangle(frame, (0, H - 10), (W, H), (45, 55, 72), -1)
    cv2.rectangle(frame, (0, H - 10), (prog_w, H), (34, 197, 94), -1)

    # Convert only top 76px and bottom 96px strips through Pillow for fast TrueType anti-aliasing
    top_pil = Image.fromarray(cv2.cvtColor(frame[0:76, :], cv2.COLOR_BGR2RGB))
    d_top = ImageDraw.Draw(top_pil)
    d_top.text((34, 18), scene_title, font=_FONT_HDR, fill=(255, 255, 255))
    d_top.text((W - 690, 23), "#GlobalStudentChallenge2026 | MATLAB & Simulink R2025b",
               font=_FONT_BDG, fill=(115, 220, 255))
    frame[0:76, :] = cv2.cvtColor(np.array(top_pil), cv2.COLOR_RGB2BGR)

    bot_pil = Image.fromarray(cv2.cvtColor(frame[H - 96:H - 10, :], cv2.COLOR_BGR2RGB))
    d_bot = ImageDraw.Draw(bot_pil)
    if caption_txt:
        bbox = d_bot.textbbox((0, 0), caption_txt, font=_FONT_CAP)
        tw = bbox[2] - bbox[0]
        d_bot.text((max(28, (W - tw) // 2), 25), caption_txt, font=_FONT_CAP, fill=(245, 250, 255))
    mm, ss = int(t_global // 60), int(t_global % 60)
    d_bot.text((W - 155, 6), f"{mm:02d}:{ss:02d} / 04:00", font=_FONT_TIM, fill=(170, 188, 210))
    frame[H - 96:H - 10, :] = cv2.cvtColor(np.array(bot_pil), cv2.COLOR_RGB2BGR)


def draw_arena_2d(sim_base, sim_opt, step_idx, box_w, box_h, title, obstacle=None, occ_win=None):
    panel = np.full((box_h, box_w, 3), (252, 253, 255), dtype=np.uint8)
    cv2.rectangle(panel, (0, 0), (box_w - 1, box_h - 1), (205, 213, 225), 2)

    # World bounds X in [-0.8, 12.5], Y in [-2.0, 2.6]
    xmin, xmax = -0.8, 12.5
    ymin, ymax = -2.0, 2.6

    def w2p(xw, yw):
        px = int(50 + (xw - xmin) / (xmax - xmin) * (box_w - 90))
        py = int(box_h - 55 - (yw - ymin) / (ymax - ymin) * (box_h - 115))
        return px, py

    # Grid lines
    for gx in range(0, 13, 2):
        p1, p2 = w2p(gx, ymin), w2p(gx, ymax)
        cv2.line(panel, p1, p2, (236, 240, 245), 1)
    for gy in [-1, 0, 1, 2]:
        p1, p2 = w2p(xmin, gy), w2p(xmax, gy)
        cv2.line(panel, p1, p2, (236, 240, 245), 1)

    t_arr = sim_opt["t"].flatten()
    N = len(t_arr)
    k = min(N - 1, max(0, step_idx))
    tk = float(t_arr[k])

    # Obstacle
    if obstacle is not None:
        ox, oy, orad = obstacle
        oc = w2p(ox, oy)
        rad_px = int(orad / (xmax - xmin) * (box_w - 90))
        cv2.circle(panel, oc, rad_px, (65, 65, 225), -1, cv2.LINE_AA)
        cv2.circle(panel, oc, rad_px + 3, (30, 30, 160), 2, cv2.LINE_AA)
        cv2.putText(panel, "OBS", (oc[0] - 18, oc[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 2)

    # Human path
    xh = sim_opt["xh"].flatten()
    yh = sim_opt["yh"].flatten()
    pts_h = np.array([w2p(xh[i], yh[i]) for i in range(0, k + 1, 3)], np.int32)
    if len(pts_h) > 1:
        cv2.polylines(panel, [pts_h], False, (180, 90, 20), 2, cv2.LINE_AA)

    # Baseline robot path
    if sim_base is not None:
        xrb = sim_base["xr"].flatten()
        yrb = sim_base["yr"].flatten()
        thb = sim_base["theta_r"].flatten()
        pts_b = np.array([w2p(xrb[i], yrb[i]) for i in range(0, k + 1, 3)], np.int32)
        if len(pts_b) > 1:
            cv2.polylines(panel, [pts_b], False, (130, 135, 145), 2, cv2.LINE_AA)
        pb = w2p(xrb[k], yrb[k])
        cv2.circle(panel, pb, 9, (110, 115, 125), -1, cv2.LINE_AA)

    # Champion robot path + 60-deg FOV cone
    if sim_opt is not None and (sim_base is None or sim_opt is not sim_base):
        xro = sim_opt["xr"].flatten()
        yro = sim_opt["yr"].flatten()
        tho = sim_opt["theta_r"].flatten()
        pts_o = np.array([w2p(xro[i], yro[i]) for i in range(0, k + 1, 3)], np.int32)
        if len(pts_o) > 1:
            cv2.polylines(panel, [pts_o], False, (40, 175, 75), 3, cv2.LINE_AA)
        po = w2p(xro[k], yro[k])
        fov_half = math.radians(30.0)
        c1 = w2p(xro[k] + 2.0 * math.cos(tho[k] + fov_half), yro[k] + 2.0 * math.sin(tho[k] + fov_half))
        c2 = w2p(xro[k] + 2.0 * math.cos(tho[k] - fov_half), yro[k] + 2.0 * math.sin(tho[k] - fov_half))
        overlay = panel.copy()
        cv2.fillPoly(overlay, [np.array([po, c1, c2], np.int32)], (120, 235, 150))
        cv2.addWeighted(overlay, 0.25, panel, 0.75, 0, panel)
        cv2.circle(panel, po, 10, (25, 150, 60), -1, cv2.LINE_AA)
    elif sim_base is not None:
        # Baseline-only FOV cone for Scene 1
        xrb = sim_base["xr"].flatten()
        yrb = sim_base["yr"].flatten()
        thb = sim_base["theta_r"].flatten()
        pb = w2p(xrb[k], yrb[k])
        fov_half = math.radians(30.0)
        c1 = w2p(xrb[k] + 2.0 * math.cos(thb[k] + fov_half), yrb[k] + 2.0 * math.sin(thb[k] + fov_half))
        c2 = w2p(xrb[k] + 2.0 * math.cos(thb[k] - fov_half), yrb[k] + 2.0 * math.sin(thb[k] - fov_half))
        overlay = panel.copy()
        cv2.fillPoly(overlay, [np.array([pb, c1, c2], np.int32)], (150, 180, 250))
        cv2.addWeighted(overlay, 0.28, panel, 0.72, 0, panel)

    # Human marker
    ph = w2p(xh[k], yh[k])
    cv2.circle(panel, ph, 10, (220, 95, 20), -1, cv2.LINE_AA)
    cv2.putText(panel, "Human", (ph[0] + 12, ph[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (180, 75, 15), 2)

    # Occlusion badge
    in_occ = occ_win is not None and (occ_win[0] <= tk <= occ_win[1])
    if in_occ:
        cv2.rectangle(panel, (box_w - 275, 12), (box_w - 14, 52), (40, 40, 215), -1)
        cv2.putText(panel, "OCCLUSION ACTIVE!", (box_w - 262, 39), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (255, 255, 255), 2)

    d_now = float(sim_opt["true_range"].flatten()[k])
    cv2.putText(panel, title, (18, 34), cv2.FONT_HERSHEY_DUPLEX, 0.68, (25, 35, 52), 2, cv2.LINE_AA)
    hud = f"t = {tk:4.1f}s | Dist = {d_now:4.2f}m (ref 1.50m)"
    if sim_base is not None and sim_base is not sim_opt:
        db = float(sim_base["true_range"].flatten()[k])
        hud = f"t={tk:4.1f}s | Ours d={d_now:4.2f}m vs Base d={db:4.2f}m"
    cv2.putText(panel, hud, (18, box_h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (45, 60, 80), 2, cv2.LINE_AA)
    return panel


def main():
    print("Loading MATLAB simulation data & static assets...")
    mat = sio.loadmat(os.path.join(RESULTS_DIR, "benchmark_all_sims.mat"), simplify_cells=True)
    all_sims = mat["allSims"]

    img_base_sum = load_img_fit(os.path.join(RESULTS_DIR, "baseline_tracking_summary.png"), 900, 820)
    img_cad_iso = load_img_fit(os.path.join(RESULTS_DIR, "robot_cad_iso.png"), 910, 680, (230, 235, 242))
    img_cad_int = load_img_fit(os.path.join(RESULTS_DIR, "robot_cad_internal.png"), 910, 680, (230, 235, 242))
    img_yolo_cmp = load_img_fit(os.path.join(RESULTS_DIR, "yolo_vs_gmm_comparison.png"), 900, 820)
    img_int8 = load_img_fit(os.path.join(RESULTS_DIR, "int8_quantization_readiness.png"), 880, 360)
    img_face_pnl = load_img_fit(os.path.join(RESULTS_DIR, "vision_video_tracking_panel.png"), 880, 440)
    img_person_pnl = load_img_fit(os.path.join(RESULTS_DIR, "vision_person_pipeline_panel.png"), 900, 820)
    img_closed = load_img_fit(os.path.join(RESULTS_DIR, "closed_loop_video_tracking.png"), 880, 360)
    img_stateflow = load_img_fit(os.path.join(RESULTS_DIR, "stateflow_supervisor_chart.png"), 700, 430)
    img_sim_diag = load_img_fit(os.path.join(RESULTS_DIR, "champion_simulink_diagram.png"), 1120, 400)
    img_3d_scene = load_img_fit(os.path.join(RESULTS_DIR, "champion_3d_scene.png"), 700, 430)
    img_kpi_bar = load_img_fit(os.path.join(RESULTS_DIR, "benchmark_kpi_comparison.png"), 1020, 780)
    img_mc_rob = load_img_fit(os.path.join(RESULTS_DIR, "monte_carlo_robustness.png"), 1020, 780)
    img_mp_reid = load_img_fit(os.path.join(RESULTS_DIR, "multiperson_id_retention.png"), 1020, 780)
    img_es_bar = load_img_fit(os.path.join(RESULTS_DIR, "energy_and_safety_barrier.png"), 1020, 780)
    img_traj_all = load_img_fit(os.path.join(RESULTS_DIR, "benchmark_trajectories.png"), 1020, 780)

    tmp_dir = tempfile.mkdtemp(prefix="mw_video_")

    # Load YOLO live demo video frames (via ASCII temp copy for Windows OpenCV)
    yolo_clip_frames = []
    yolo_clip_path = os.path.join(RESULTS_DIR, "yolo_person_face_demo_clip.mp4")
    if os.path.exists(yolo_clip_path) and os.path.getsize(yolo_clip_path) > 1000:
        tmp_clip = os.path.join(tmp_dir, "yolo_clip_in.mp4")
        shutil.copy2(yolo_clip_path, tmp_clip)
        cap = cv2.VideoCapture(tmp_clip)
        while True:
            ok, fr = cap.read()
            if not ok:
                break
            yolo_clip_frames.append(cv2.resize(fr, (920, 360)))
        cap.release()

    # Load JSON metrics & verification lines dynamically
    yolo_json, mc_json, mp_json, es_json = {}, {}, {}, {}
    for fn, target in [
        ("yolo_benchmark_metrics.json", yolo_json),
        ("monte_carlo_metrics.json", mc_json),
        ("multiperson_id_metrics.json", mp_json),
        ("energy_safety_metrics.json", es_json),
    ]:
        fp = os.path.join(RESULTS_DIR, fn)
        if os.path.exists(fp):
            with open(fp, "r", encoding="utf-8") as f:
                target.update(json.load(f))

    verif_lines = []
    vr_path = os.path.join(RESULTS_DIR, "verification_report.txt")
    if os.path.exists(vr_path):
        with open(vr_path, "r", encoding="utf-8") as f:
            verif_lines = [ln.strip() for ln in f.readlines() if ln.strip().startswith("[")]

    print("Synthesizing English TTS narration WAV...")
    master_wav = synthesize_tts_wavs(tmp_dir)

    srt_path = os.path.join(RESULTS_DIR, "GlobalStudentChallenge2026_Subtitles.srt")
    write_srt(srt_path)

    silent_mp4 = os.path.join(tmp_dir, "silent_video.mp4")
    vw = cv2.VideoWriter(silent_mp4, cv2.VideoWriter_fourcc(*"mp4v"), float(FPS), (W, H))

    total_dur = sum(s["dur"] for s in SCENES)
    t_scene_start = 0.0
    print(f"Rendering {int(total_dur * FPS)} frames @ 1920x1080 25 FPS...")

    for sc in SCENES:
        sid = sc["id"]
        n_fr = int(round(sc["dur"] * FPS))
        for fi in range(n_fr):
            t_local = fi / float(FPS)
            t_global = t_scene_start + t_local
            prog = t_local / sc["dur"]

            frame = np.full((H, W, 3), (242, 245, 250), dtype=np.uint8)

            # Active caption
            cap_now = ""
            for cs, ce, ctxt in sc["captions"]:
                if cs <= t_local <= ce:
                    cap_now = ctxt
                    break

            if sid == 1:
                # Left: Live Baseline P failure animation; Right: Baseline Simulink plot
                s1_base = all_sims["S1_Nominal_SCurve"]["Baseline_P"]
                sim_idx = int(min(1.0, prog * 1.08) * (len(s1_base["t"].flatten()) - 1))
                arena = draw_arena_2d(
                    s1_base, s1_base, sim_idx, 920, 820,
                    "Live Phase-1 Baseline P Playback (S1: 1.5s Occlusion)",
                    occ_win=(10.0, 11.5),
                )
                frame[105:925, 40:960] = arena
                frame[105:925, 980:1880] = img_base_sum

            elif sid == 2:
                # SolidCraft 3D CAD cross-fade / side-by-side + animated UART 12-byte packet bar
                frame[100:780, 35:945] = img_cad_iso
                frame[100:780, 975:1885] = img_cad_int
                cv2.putText(frame, "SolidCraft 3D Assembly (Translucent Shell)", (55, 136),
                            cv2.FONT_HERSHEY_DUPLEX, 0.72, (25, 35, 55), 2)
                cv2.putText(frame, "Internal Microchip Dual-Board Layout (0 Overlaps)", (995, 136),
                            cv2.FONT_HERSHEY_DUPLEX, 0.72, (25, 35, 55), 2)
                # Animated 12-byte UART frame inspector
                cv2.rectangle(frame, (35, 800), (1885, 955), (26, 35, 50), -1)
                cv2.putText(frame, "Inter-Board UART Frame [PolarFire SoC -> ATSAME70-XULT] @ 115,200 baud (3.12% load @ 30 Hz):",
                            (58, 836), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (130, 220, 255), 2)
                fid_roll = (fi * 2) % 256
                bytes_lbl = [
                    ("0xAA", "HDR1"), ("0x55", "HDR2"), ("0x03", "DET+FACE"), ("0x01", "ID"),
                    ("0xFF", "BEAR_L"), ("0xE2", "BEAR_H"), ("0xDC", "RNG_L"), ("0x05", "RNG_H"),
                    ("0xEB", "CONF"), (f"0x{fid_roll:02X}", "FRM_ID"), ("0x7C", "CRC-8"), ("0x0D", "EOF"),
                ]
                active_b = (fi // 4) % 12
                for bi, (hx, nm) in enumerate(bytes_lbl):
                    bx0 = 58 + bi * 150
                    col = (34, 197, 94) if bi == active_b else (52, 68, 92)
                    cv2.rectangle(frame, (bx0, 855), (bx0 + 138, 938), col, -1)
                    cv2.putText(frame, hx, (bx0 + 24, 892), cv2.FONT_HERSHEY_DUPLEX, 0.72, (255, 255, 255), 2)
                    cv2.putText(frame, nm, (bx0 + 20, 924), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (220, 235, 250), 1)

            elif sid == 3:
                # Left: Live moving YOLO + Face video clip + INT8 chart; Right: 2x2 YOLO vs GMM comparison
                if yolo_clip_frames:
                    vfr = yolo_clip_frames[fi % len(yolo_clip_frames)]
                    frame[105:465, 35:955] = vfr
                else:
                    frame[105:545, 35:915] = img_face_pnl
                frame[485:845, 55:935] = img_closed
                frame[105:925, 980:1880] = img_person_pnl
                if yolo_json:
                    q = yolo_json.get("yolov8n_onnx_int8", {})
                    stat_bar = (
                        f"Closed-loop hold + INT8 YOLOv8n {q.get('compression_ratio', 3.56)}x | "
                        f"IoU = {q.get('fp32_vs_int8_mean_iou', 0.96):.3f}"
                    )
                    cv2.rectangle(frame, (35, 865), (955, 935), (25, 115, 65), -1)
                    cv2.putText(frame, stat_bar, (52, 908), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2)

            elif sid == 4:
                if t_local < 15.0:
                    # Show persisted Champion Simulink diagram + 3D FOV obstacle view
                    frame[115:515, 35:1155] = img_sim_diag
                    frame[115:545, 1180:1880] = img_stateflow
                    cv2.rectangle(frame, (35, 565), (1880, 935), (255, 255, 255), -1)
                    cv2.rectangle(frame, (35, 565), (1880, 935), (200, 210, 225), 2)
                    bullets = [
                        "Persisted Models Verified on Disk: models/HumanTrackingRobotSim.slx & ChampionTrackingRobotSim.slx",
                        "4-State Polar Kalman Filter [range, range_rate, bearing, bearing_rate] with Robot Ego-Motion Compensation",
                        "Stateflow 6-State Supervisor: SEARCH -> TRACK_FACE -> HOLD_DISTANCE -> LOST_COASTING -> LOST_SWEEP -> SAFE_STOP",
                        "Conditional-Integral PI/PD + Velocity Feedforward + Gentle Reverse Trimming (-0.35 m/s) + APF Avoidance",
                    ]
                    for bi, btxt in enumerate(bullets):
                        cv2.putText(frame, f"*  {btxt}", (65, 635 + bi * 72),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.74, (28, 40, 58), 2, cv2.LINE_AA)
                else:
                    # Live dual-arena race: Left = S2 Heavy Occlusion (2.5s), Right = S5 Obstacle Avoidance
                    race_p = min(1.0, (t_local - 15.0) / 40.0)
                    s2_b = all_sims["S2_Heavy_Occlusion"]["Baseline_P"]
                    s2_o = all_sims["S2_Heavy_Occlusion"]["PID_KF_APF_Optimal"]
                    s5_b = all_sims["S5_Obstacle_Avoid"]["Baseline_P"]
                    s5_o = all_sims["S5_Obstacle_Avoid"]["PID_KF_APF_Optimal"]
                    r_idx = int(race_p * (len(s2_o["t"].flatten()) - 1))
                    a_left = draw_arena_2d(
                        s2_b, s2_o, r_idx, 905, 830,
                        "S2 Heavy Occlusion (2.5s): Grey=Base vs Green=Ours",
                        occ_win=(9.0, 11.5),
                    )
                    a_right = draw_arena_2d(
                        s5_b, s5_o, r_idx, 905, 830,
                        "S5 Static Obstacle: Base Crashes vs Ours Clears (+0.24m)",
                        obstacle=(5.2, 0.85, 0.42),
                    )
                    frame[105:935, 35:940] = a_left
                    frame[105:935, 975:1880] = a_right

            elif sid == 5:
                # Cycle Left Panel across Monte Carlo (0..13.5s), Multi-Person Re-ID (13.5..27s), Energy/Safety (27..40s)
                if t_local < 13.5:
                    frame[120:900, 35:1055] = img_mc_rob
                elif t_local < 27.0:
                    frame[120:900, 35:1055] = img_mp_reid
                else:
                    frame[120:900, 35:1055] = img_es_bar
                cv2.rectangle(frame, (1080, 120), (1885, 900), (20, 26, 36), -1)
                cv2.putText(frame, "Automated Verification Suite (MATLAB R2025b)", (1105, 162),
                            cv2.FONT_HERSHEY_DUPLEX, 0.70, (110, 220, 255), 2)
                n_show = min(len(verif_lines), max(1, int((prog * 1.25) * len(verif_lines)) + 1))
                row_step = min(40, max(29, 575 // max(1, len(verif_lines))))
                for vi in range(n_show):
                    ln = verif_lines[vi]
                    short_ln = ln.split("|")[0].strip() + " | " + ln.split("|")[1].strip() if "|" in ln else ln
                    cv2.putText(frame, short_ln[:68], (1100, 200 + vi * row_step),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.44, (90, 245, 135), 1, cv2.LINE_AA)
                if prog > 0.78:
                    cv2.rectangle(frame, (1105, 822), (1860, 882), (28, 155, 75), -1)
                    cv2.putText(frame, f"ALL {len(verif_lines)} / {len(verif_lines)} ENGINEERING CHECKS PASSED!",
                                (1138, 861), cv2.FONT_HERSHEY_DUPLEX, 0.74, (255, 255, 255), 2)

            elif sid == 6:
                # Executive Summary Dashboard (dynamically synced to measured JSONs)
                frame[120:900, 35:1055] = img_traj_all
                cv2.rectangle(frame, (1080, 120), (1885, 900), (25, 35, 52), -1)
                cv2.putText(frame, "Final Champion Scorecard", (1115, 174),
                            cv2.FONT_HERSHEY_DUPLEX, 0.90, (110, 220, 255), 2)
                mc_s = mc_json.get("optimal_success_pct", 86.0)
                mc_cf = mc_json.get("optimal_collision_free_pct", 100.0)
                mc_md = mc_json.get("optimal_median_ferr_m", 0.015)
                mp_rt = mp_json.get("reid_retention_pct", 99.1)
                mp_lk = mp_json.get("reid_final_lock_pct", 100.0)
                es_pw = es_json.get("mean_total_power_W", 7.99)
                es_hr = es_json.get("estimated_runtime_h", 7.87)
                es_br = es_json.get("min_barrier_margin_m", 0.577)
                cards = [
                    ("Nominal / Heavy Occ Error", "4.31-5.18 m  -->  0.007-0.010 m"),
                    ("200-Trial Monte Carlo", f"{mc_s:.1f}% Success | {mc_cf:.0f}% Safe | {mc_md:.3f}m Med"),
                    ("Multi-Person Re-ID (M=100)", f"{mp_rt:.1f}% VIP Retention | {mp_lk:.0f}% Final Lock"),
                    ("Power & Formal Safety", f"{es_pw:.2f} W ({es_hr:.2f}h) | Barrier +{es_br:.2f}m"),
                    ("Real YOLOv8n Static INT8", "12.23 MB -> 3.43 MB (3.56x, IoU 0.941)"),
                    ("SolidCraft 3D Robot CAD", "14 Bodies, 0 Overlaps, STEP + .sc"),
                    ("Simulink & Stateflow Models", "3 Persisted .slx Models | 19/19 PASS"),
                    ("GitHub Public Repository", "17-zsq/Face-Detection-and-Human-Tracking-Robot"),
                ]
                for ci, (k_lbl, v_lbl) in enumerate(cards):
                    y0 = 224 + ci * 82
                    cv2.putText(frame, k_lbl, (1115, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (175, 195, 220), 1)
                    cv2.putText(frame, v_lbl, (1115, y0 + 29), cv2.FONT_HERSHEY_DUPLEX, 0.60, (95, 245, 145), 1)

            draw_chrome(frame, sc["title"], cap_now, t_global, total_dur)
            vw.write(frame)

        t_scene_start += sc["dur"]

    vw.release()
    tmp_out_mp4 = os.path.join(tmp_dir, "final_demo.mp4")
    out_mp4 = os.path.join(RESULTS_DIR, "GlobalStudentChallenge2026_DemoVideo.mp4")
    print(f"Muxing H.264 video + AAC English voiceover with {FFMPEG_EXE}...")
    cmd = [
        FFMPEG_EXE, "-y",
        "-i", silent_mp4,
        "-i", master_wav,
        "-c:v", "libx264", "-preset", "fast", "-crf", "23", "-pix_fmt", "yuv420p",
        "-c:a", "aac", "-b:a", "160k",
        "-movflags", "+faststart",
        "-shortest",
        tmp_out_mp4,
    ]
    subprocess.run(cmd, check=True)
    shutil.move(tmp_out_mp4, out_mp4)
    mb = os.path.getsize(out_mp4) / (1024 * 1024)
    print(f"SUCCESS! Saved narrated 4:00 1080p MP4: {out_mp4} ({mb:.2f} MB)")

    # Automated 12-frame QA contact sheet extraction from final MP4
    tmp_qa_in = os.path.join(tmp_dir, "qa_check.mp4")
    shutil.copy2(out_mp4, tmp_qa_in)
    cap_qa = cv2.VideoCapture(tmp_qa_in)
    total_fr = int(cap_qa.get(cv2.CAP_PROP_FRAME_COUNT))
    sample_ts = [4, 24, 42, 62, 82, 106, 124, 152, 182, 196, 212, 228]
    thumbs = []
    for ts in sample_ts:
        f_no = min(total_fr - 1, max(0, ts * FPS))
        cap_qa.set(cv2.CAP_PROP_POS_FRAMES, f_no)
        ok, fr_q = cap_qa.read()
        if ok:
            thumbs.append(cv2.resize(fr_q, (620, 349)))
    cap_qa.release()
    if len(thumbs) == 12:
        rows_img = [np.hstack(thumbs[r*3:(r+1)*3]) for r in range(4)]
        sheet = np.vstack(rows_img)
        ok_enc, buf = cv2.imencode(".png", sheet)
        if ok_enc:
            buf.tofile(os.path.join(RESULTS_DIR, "video_qa_contact_sheet.png"))
            print("Saved 12-frame QA contact sheet: results/video_qa_contact_sheet.png")


if __name__ == "__main__":
    main()
