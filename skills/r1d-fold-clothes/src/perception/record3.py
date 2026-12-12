"""Record the three robot views (head left eye, left wrist, right wrist) plus an external USB camera to MP4, read-only.

Runs in its own process with its own teleimager subscriber, so it never competes with the skill server.
    usage (from src/): python3 -m perception.record3 [--out DIR] [--fps 15] [--seconds N] [--ext /dev/video6|none [--ext-format nv12 --ext-rotate 180]]
    normally started and stopped by `bash r1d eef rec-start` / `rec-stop`
Stops on Ctrl+C / SIGTERM / --seconds. Writes into DIR:
    head.mp4, left_wrist.mp4, right_wrist.mp4   robot views at --fps
    ext.mp4                                     external camera, its own full frame rate (H.264, via ffmpeg)
    all.mp4                                     2x2 mosaic 1920x1080 (USB | head / left wrist | right wrist) with a time stamp
    frames.csv                                  wall-clock time of every robot/mosaic frame, for syncing later
    meta.json                                   start time, devices, sizes
If the USB camera is missing or busy, the three robot views are still recorded and the USB tile says so.
"""
import argparse
import json
import os
import shutil
import signal
import subprocess
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from perception.image_client import ImageClient
from service.paths import RUNS_DIR

VIEWS = {"head": "head_left", "left_wrist": "left_wrist", "right_wrist": "right_wrist"}
SIZE = {"head": (544, 448), "left_wrist": (640, 480), "right_wrist": (640, 480)}
TILE = (960, 540)
# The RealSense re-enumerates on every re-plug and /dev/videoN moves with it; the by-id link for colour stream 1 does not.
EXT_DEFAULT = next((str(p) for p in sorted(Path("/dev/v4l/by-id").glob("*RealSense*video-index4"))
                    if p.exists()), "/dev/video4") if Path("/dev/v4l/by-id").is_dir() else "/dev/video4"
LABEL = {"usb": "external camera (RealSense)", "head": "head camera", "left_wrist": "left wrist", "right_wrist": "right wrist"}


class ExtCam:
    """ffmpeg reads the external camera: one output is the full-quality ext.mp4, the other a small raw stream for the mosaic.
    `fmt` is the V4L2 pixel format (mjpeg for UVC webcams, yuyv422 for the RealSense colour nodes) and `rotate`
    flips the picture when the camera is mounted upside down (the RealSense D585 here is)."""

    def __init__(self, dev, out_mp4, size, fps, fmt="mjpeg", rotate=0, crop=""):
        self.frame = None
        self.n = 0
        self.error = None
        self.proc = None
        self.stopping = False
        if dev in ("", "none") or not os.path.exists(dev):
            self.error = f"no camera at {dev}"
            return
        if not shutil.which("ffmpeg"):
            self.error = "ffmpeg not found"
            return
        w, h = size
        self.tw, self.th = TILE
        rot = {0: [], 180: ["hflip", "vflip"], 90: ["transpose=1"], 270: ["transpose=2"]}[int(rotate)]
        if crop:                                     # WxH+X+Y: keep the robot and the table, drop the room
            import re
            m = re.fullmatch(r"(\d+)x(\d+)\+(\d+)\+(\d+)", crop)
            if not m:
                raise SystemExit(f"--ext-crop must look like 1000x562+180+200, got {crop!r}")
            rot = rot + ["crop={}:{}:{}:{}".format(*m.groups())]
        cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "v4l2", "-input_format", fmt,
               "-video_size", f"{w}x{h}", "-framerate", str(fps), "-i", dev,
               "-map", "0:v", *(["-vf", ",".join(rot)] if rot else []), "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p",
               "-movflags", "+frag_keyframe+empty_moov", str(out_mp4),        # stays playable even if killed hard
               "-map", "0:v", "-vf", ",".join(rot + [f"scale={self.tw}:{self.th}"]), "-f", "rawvideo", "-pix_fmt", "bgr24", "-"]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        nbytes = self.tw * self.th * 3
        while True:
            buf = self.proc.stdout.read(nbytes)
            if len(buf) < nbytes:
                if self.stopping:
                    return
                err = self.proc.stderr.read().decode(errors="replace").strip()
                self.error = err.splitlines()[-1] if err else "camera stream ended"
                self.frame = None
                return
            self.frame = np.frombuffer(buf, np.uint8).reshape(self.th, self.tw, 3)
            self.n += 1

    def stop(self):
        if not self.proc:
            return
        self.stopping = True
        try:
            self.proc.stdin.write(b"q")
            self.proc.stdin.flush()
        except Exception:
            pass
        try:
            self.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def fit(img, size):
    """Letterbox img into size (w, h), keeping its aspect ratio."""
    w, h = size
    ih, iw = img.shape[:2]
    s = min(w / iw, h / ih)
    nw, nh = int(iw * s), int(ih * s)
    out = np.zeros((h, w, 3), np.uint8)
    x, y = (w - nw) // 2, (h - nh) // 2
    out[y:y + nh, x:x + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA)
    return out


def label(img, text, org=(10, 26), scale=0.7):
    """White text on a dark box, readable on any background."""
    (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    x, y = org
    cv2.rectangle(img, (x - 6, y - th - 6), (x + tw + 6, y + base + 4), (20, 20, 20), -1)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), 1, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(RUNS_DIR / "recordings" / time.strftime("%Y%m%d-%H%M%S")))
    ap.add_argument("--fps", type=float, default=15.0)
    ap.add_argument("--seconds", type=float, default=0.0, help="0 = until stopped")
    ap.add_argument("--host", default="192.168.123.164")
    ap.add_argument("--ext", default=os.environ.get("R1D_EXT_CAM", EXT_DEFAULT), help="external camera device, or none")
    ap.add_argument("--ext-size", default=os.environ.get("R1D_EXT_SIZE", "1600x900"))
    ap.add_argument("--ext-fps", type=int, default=30)
    ap.add_argument("--ext-format", default=os.environ.get("R1D_EXT_FORMAT", "nv12"), help="mjpeg, yuyv422, ...")
    ap.add_argument("--ext-rotate", type=int, default=int(os.environ.get("R1D_EXT_ROTATE", "180")), help="0, 90, 180, 270")
    ap.add_argument("--ext-crop", default=os.environ.get("R1D_EXT_CROP", "1000x562+180+200"),
                    help="WxH+X+Y inside the rotated frame (robot + table); pass '' for the whole frame")
    a = ap.parse_args()
    for k in ("http_proxy", "https_proxy", "HTTP_PROXY", "HTTPS_PROXY", "ALL_PROXY", "all_proxy"):
        os.environ.pop(k, None)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for f in ("head.mp4", "left_wrist.mp4", "right_wrist.mp4", "ext.mp4", "all.mp4"):
        if (out / f).exists():                                # never overwrite an earlier recording
            raise SystemExit(f"{out / f} already exists; pick a new --out")

    usb = ExtCam(a.ext, out / "ext.mp4", tuple(int(v) for v in a.ext_size.split("x")), a.ext_fps,
                 a.ext_format, a.ext_rotate, a.ext_crop)
    cam = ImageClient(a.host)
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writers = {k: cv2.VideoWriter(str(out / f"{k}.mp4"), fourcc, a.fps, SIZE[k]) for k in VIEWS}
    writers["all"] = cv2.VideoWriter(str(out / "all.mp4"), fourcc, a.fps, (2 * TILE[0], 2 * TILE[1]))
    stop = {"flag": False}
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__("flag", True))
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("flag", True))
    last = {k: np.zeros((SIZE[k][1], SIZE[k][0], 3), np.uint8) for k in VIEWS}
    t0 = time.time()
    (out / "meta.json").write_text(json.dumps({
        "start_epoch": t0, "start_local": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t0)),
        "robot_fps": a.fps, "robot_sizes": SIZE, "ext_device": a.ext, "ext_size": a.ext_size, "ext_fps": a.ext_fps,
        "ext_format": a.ext_format, "ext_rotate": a.ext_rotate, "ext_crop": a.ext_crop, "ext_error": usb.error,
        "mosaic": "2x2 1920x1080: external camera | head / left_wrist | right_wrist"}, indent=1))
    csv = open(out / "frames.csv", "w")
    csv.write("frame,epoch,ext_frames\n")
    n = 0
    next_t = t0
    print(f"recording to {out} at {a.fps} fps; ext: {usb.error or a.ext} (Ctrl+C to stop)", flush=True)
    while not stop["flag"] and (a.seconds <= 0 or time.time() - t0 < a.seconds):
        try:
            frames = cam.frames()
        except Exception:
            frames = {}
        for k, src in VIEWS.items():
            f = frames.get(src)
            if f is not None:
                if (f.shape[1], f.shape[0]) != SIZE[k]:
                    f = cv2.resize(f, SIZE[k])
                last[k] = f                                  # BGR, as VideoWriter expects
        now = time.time()
        stamp = f"{time.strftime('%H:%M:%S', time.localtime(now))}  t={now - t0:6.1f}s"
        for k in VIEWS:
            img = last[k].copy()
            label(img, f"{k}  {stamp}", (8, 20), 0.5)
            writers[k].write(img)
        if usb.frame is not None:
            u = usb.frame.copy()
        else:
            u = np.zeros((TILE[1], TILE[0], 3), np.uint8)
            label(u, f"external camera: {usb.error or 'waiting'}", (20, TILE[1] // 2), 0.7)
        tiles = [u, fit(last["head"], TILE), fit(last["left_wrist"], TILE), fit(last["right_wrist"], TILE)]
        for img, k in zip(tiles, ("usb", "head", "left_wrist", "right_wrist")):
            label(img, LABEL[k], (14, TILE[1] - 16))
        mos = np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])
        label(mos, stamp, (14, 34), 0.9)
        writers["all"].write(mos)
        csv.write(f"{n},{now:.3f},{usb.n}\n")
        n += 1
        next_t += 1.0 / a.fps
        time.sleep(max(0.0, next_t - time.time()))
    for w in writers.values():
        w.release()
    usb.stop()
    csv.close()
    print(f"saved {n} frames ({time.time() - t0:.0f} s), usb {usb.n} frames{' (' + usb.error + ')' if usb.error else ''}"
          f" to {out}", flush=True)
    os._exit(0)


if __name__ == "__main__":
    main()
