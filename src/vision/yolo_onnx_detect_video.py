"""MATLAB-callable YOLOv8 ONNX person detector.

MATLAB Computer Vision YOLO support packages are optional. This helper lets the
MATLAB entry script `run_person_yolo_pipeline.m` run a real Deep Learning
detector through ONNX Runtime and then visualize / score the boxes in MATLAB.
"""

from __future__ import annotations

import argparse
import json
import os
import time

import cv2
import numpy as np
import onnxruntime as ort

PROJ_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DEFAULT_MODEL = os.path.join(PROJ_ROOT, "models", "yolov8n.onnx")


def letterbox_640(frame_bgr):
    h0, w0 = frame_bgr.shape[:2]
    r = min(640.0 / w0, 640.0 / h0)
    nw, nh = int(round(w0 * r)), int(round(h0 * r))
    dw, dh = (640 - nw) // 2, (640 - nh) // 2
    resized = cv2.resize(frame_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((640, 640, 3), 114, dtype=np.uint8)
    canvas[dh:dh + nh, dw:dw + nw] = resized
    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    blob = np.transpose(rgb, (2, 0, 1))[None, ...]
    return blob, r, dw, dh


def nms(boxes, scores, iou_thres=0.45):
    if not boxes:
        return []
    boxes = np.asarray(boxes, dtype=np.float32)
    scores = np.asarray(scores, dtype=np.float32)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(boxes[i, 0], boxes[rest, 0])
        yy1 = np.maximum(boxes[i, 1], boxes[rest, 1])
        xx2 = np.minimum(boxes[i, 2], boxes[rest, 2])
        yy2 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        area_i = max(1.0, (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1]))
        area_r = np.maximum(1.0, (boxes[rest, 2] - boxes[rest, 0]) * (boxes[rest, 3] - boxes[rest, 1]))
        iou = inter / (area_i + area_r - inter + 1e-6)
        order = rest[iou <= iou_thres]
    return keep


def detect_persons(sess, frame_bgr, conf_thres=0.40):
    h0, w0 = frame_bgr.shape[:2]
    blob, r, dw, dh = letterbox_640(frame_bgr)
    inp_name = sess.get_inputs()[0].name
    preds = sess.run(None, {inp_name: blob})[0][0]
    person_scores = preds[4, :]
    mask = person_scores >= conf_thres
    if not np.any(mask):
        return []
    boxes_xywh = preds[:4, mask].T
    scores = person_scores[mask]
    boxes_xyxy = []
    keep_scores = []
    for (cx, cy, bw, bh), score in zip(boxes_xywh, scores):
        x1 = max(0.0, ((cx - bw / 2.0) - dw) / r)
        y1 = max(0.0, ((cy - bh / 2.0) - dh) / r)
        x2 = min(float(w0 - 1), ((cx + bw / 2.0) - dw) / r)
        y2 = min(float(h0 - 1), ((cy + bh / 2.0) - dh) / r)
        if x2 - x1 < 4 or y2 - y1 < 8:
            continue
        boxes_xyxy.append([x1, y1, x2, y2])
        keep_scores.append(float(score))
    keep = nms(boxes_xyxy, keep_scores)
    dets = []
    for idx in keep:
        x1, y1, x2, y2 = boxes_xyxy[idx]
        dets.append({
            "bbox_xywh": [float(x1), float(y1), float(x2 - x1), float(y2 - y1)],
            "score": keep_scores[idx],
        })
    return dets


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--video", required=True)
    parser.add_argument("--model", default=DEFAULT_MODEL)
    parser.add_argument("--out", required=True)
    parser.add_argument("--max-frames", type=int, default=120)
    parser.add_argument("--conf", type=float, default=0.40)
    args = parser.parse_args()

    sess = ort.InferenceSession(args.model, providers=["CPUExecutionProvider"])
    cap = cv2.VideoCapture(args.video)
    frames = []
    t0 = time.time()
    idx = 0
    while cap.isOpened() and idx < args.max_frames:
        ok, frame = cap.read()
        if not ok:
            break
        idx += 1
        dets = detect_persons(sess, frame, args.conf)
        frames.append({"frame": idx, "detections": dets})
    cap.release()
    elapsed = max(time.time() - t0, 1e-6)
    payload = {
        "video": args.video,
        "model": args.model,
        "frames_total": idx,
        "processing_fps": idx / elapsed,
        "conf_thres": args.conf,
        "frames": frames,
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(payload, f)
    print(f"Wrote {args.out} | frames={idx} | fps={payload['processing_fps']:.2f}")


if __name__ == "__main__":
    main()
