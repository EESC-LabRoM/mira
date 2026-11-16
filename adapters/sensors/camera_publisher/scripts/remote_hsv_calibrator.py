#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Usage:
    python3 hsv_color_filter_standalone.py --ssh user@remote # remote webcam via SSH

"""

import argparse
import sys
import subprocess
import time

import cv2
import numpy as np

WIN_IMG = "Image"
WIN_MASK = "HSV Mask"
WIN_CTRL = "Controls (HSV / Base RGB)"

GRAD_W, GRAD_H = 400, 60

def start_remote_stream(ssh_target):
    """
    Starts the SSH tunnel and ffmpeg on the remote machine within a single connection.
    Returns the process object (so we can close it later).
    """
    print(f"Initializing SSH tunnel and remote stream with {ssh_target}...")
    
    remote_command = (
        "killall -9 ffmpeg 2>/dev/null; "
        "ffmpeg -f video4linux2 -s 640x480 -i /dev/video0 -c:v mjpeg -f mpjpeg 'tcp://127.0.0.1:8080?listen=1'"
    )
    
    ssh_command = [
        "ssh", "-L", "8080:127.0.0.1:8080", ssh_target,
        remote_command
    ]
    
    process = subprocess.Popen(ssh_command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    
    print("Waiting 3 seconds for the network to stabilize...")
    time.sleep(3)
    
    return process

class HSVColorFilterApp:
    H_TOL = 10
    S_TOL = 60
    V_TOL = 60

    def __init__(self, source):
        self._updating = False
        self.is_image = False
        self.is_local_video = False
        self.frame = None
        self.cap = None

        self._open_source(source)
        self._build_windows()

    def _open_source(self, source):
        try:
            idx = int(source)
            self.cap = cv2.VideoCapture(idx)
            if not self.cap.isOpened():
                raise RuntimeError(f"Could not open camera with index {idx}")
            return
        except ValueError:
            pass

        img = cv2.imread(source)
        if img is not None:
            self.is_image = True
            self.frame = img
            return

        self.cap = cv2.VideoCapture(source)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open source: {source}")
        
        frame_count = self.cap.get(cv2.CAP_PROP_FRAME_COUNT)
        if frame_count > 0:
            self.is_local_video = True

    def _build_windows(self):
        cv2.namedWindow(WIN_IMG, cv2.WINDOW_NORMAL)
        cv2.namedWindow(WIN_MASK, cv2.WINDOW_NORMAL)
        cv2.namedWindow(WIN_CTRL, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WIN_CTRL, GRAD_W, GRAD_H + 260)

        self._updating = True 

        cv2.createTrackbar("H_min", WIN_CTRL, 0, 179, self._on_hsv_change)
        cv2.createTrackbar("S_min", WIN_CTRL, 0, 255, self._on_hsv_change)
        cv2.createTrackbar("V_min", WIN_CTRL, 0, 255, self._on_hsv_change)
        cv2.createTrackbar("H_max", WIN_CTRL, 179, 179, self._on_hsv_change)
        cv2.createTrackbar("S_max", WIN_CTRL, 255, 255, self._on_hsv_change)
        cv2.createTrackbar("V_max", WIN_CTRL, 255, 255, self._on_hsv_change)

        cv2.createTrackbar("R_base", WIN_CTRL, 0, 255, self._on_rgb_change)
        cv2.createTrackbar("G_base", WIN_CTRL, 0, 255, self._on_rgb_change)
        cv2.createTrackbar("B_base", WIN_CTRL, 0, 255, self._on_rgb_change)

        self._updating = False
        self._refresh_rgb_and_gradient()

    def _on_hsv_change(self, _val):
        if self._updating:
            return
        self._updating = True
        try:
            self._refresh_rgb_and_gradient()
        finally:
            self._updating = False

    def _on_rgb_change(self, _val):
        if self._updating:
            return
        self._updating = True
        try:
            self._apply_rgb_to_hsv()
            self._refresh_rgb_and_gradient()
        finally:
            self._updating = False

    def _get_hsv_bounds(self):
        h_min = cv2.getTrackbarPos("H_min", WIN_CTRL)
        s_min = cv2.getTrackbarPos("S_min", WIN_CTRL)
        v_min = cv2.getTrackbarPos("V_min", WIN_CTRL)
        h_max = cv2.getTrackbarPos("H_max", WIN_CTRL)
        s_max = cv2.getTrackbarPos("S_max", WIN_CTRL)
        v_max = cv2.getTrackbarPos("V_max", WIN_CTRL)
        lower = np.array([h_min, s_min, v_min], dtype=np.uint8)
        upper = np.array([h_max, s_max, v_max], dtype=np.uint8)
        return lower, upper

    def _apply_rgb_to_hsv(self):
        r = cv2.getTrackbarPos("R_base", WIN_CTRL)
        g = cv2.getTrackbarPos("G_base", WIN_CTRL)
        b = cv2.getTrackbarPos("B_base", WIN_CTRL)

        bgr_px = np.uint8([[[b, g, r]]])
        h, s, v = [int(c) for c in cv2.cvtColor(bgr_px, cv2.COLOR_BGR2HSV)[0][0]]

        lower, upper = self._get_hsv_bounds()
        h_half = min(self.H_TOL, (int(upper[0]) - int(lower[0])) // 2)
        s_half = min(self.S_TOL, (int(upper[1]) - int(lower[1])) // 2)
        v_half = min(self.V_TOL, (int(upper[2]) - int(lower[2])) // 2)

        h_min, h_max = max(0, h - h_half), min(179, h + h_half)
        s_min, s_max = max(0, s - s_half), min(255, s + s_half)
        v_min, v_max = max(0, v - v_half), min(255, v + v_half)

        cv2.setTrackbarPos("H_min", WIN_CTRL, h_min)
        cv2.setTrackbarPos("S_min", WIN_CTRL, s_min)
        cv2.setTrackbarPos("V_min", WIN_CTRL, v_min)
        cv2.setTrackbarPos("H_max", WIN_CTRL, h_max)
        cv2.setTrackbarPos("S_max", WIN_CTRL, s_max)
        cv2.setTrackbarPos("V_max", WIN_CTRL, v_max)

    def _refresh_rgb_and_gradient(self):
        lower, upper = self._get_hsv_bounds()

        hsv_mid = np.uint8([[[
            int((int(lower[0]) + int(upper[0])) / 2),
            int((int(lower[1]) + int(upper[1])) / 2),
            int((int(lower[2]) + int(upper[2])) / 2),
        ]]])
        bgr_mid = cv2.cvtColor(hsv_mid, cv2.COLOR_HSV2BGR)[0][0]
        r, g, b = int(bgr_mid[2]), int(bgr_mid[1]), int(bgr_mid[0])
        cv2.setTrackbarPos("R_base", WIN_CTRL, r)
        cv2.setTrackbarPos("G_base", WIN_CTRL, g)
        cv2.setTrackbarPos("B_base", WIN_CTRL, b)

        grad_hsv = np.zeros((GRAD_H, GRAD_W, 3), dtype=np.uint8)
        idx = np.linspace(0.0, 1.0, GRAD_W)
        for ch in range(3):
            grad_hsv[:, :, ch] = (
                int(lower[ch]) + idx * (int(upper[ch]) - int(lower[ch]))
            ).astype(np.uint8)
        grad_bgr = cv2.cvtColor(grad_hsv, cv2.COLOR_HSV2BGR)
        cv2.imshow(WIN_CTRL, grad_bgr)

    def run(self):
        try:
            while True:
                if not self.is_image and self.cap is not None:
                    ok, frame = self.cap.read()
                    if ok:
                        self.frame = frame
                    else:
                        if self.is_local_video:
                            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                            continue
                        else:
                            if self.cap.isOpened():
                                continue
                            else:
                                break

                if self.frame is not None:
                    lower, upper = self._get_hsv_bounds()
                    hsv = cv2.cvtColor(self.frame, cv2.COLOR_BGR2HSV)
                    mask = cv2.inRange(hsv, lower, upper)

                    cv2.imshow(WIN_IMG, self.frame)
                    cv2.imshow(WIN_MASK, mask)

                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    break
        except KeyboardInterrupt:
            pass
        finally:
            if self.cap is not None:
                self.cap.release()
            cv2.destroyAllWindows()


def parse_args():
    parser = argparse.ArgumentParser(description="HSV Calibrator with remote camera support via SSH")
    parser.add_argument("--ssh", type=str, help="Remote SSH address (ex: user@140.120.173.129)", default=None)
    parser.add_argument("--source", type=str, help="Local video source", default="0")
    return parser.parse_args()


def main():
    args = parse_args()
    ssh_process = None
    
    video_source = args.source

    if args.ssh:
        ssh_process = start_remote_stream(args.ssh)
        video_source = "tcp://127.0.0.1:8080"
    
    try:
        app = HSVColorFilterApp(video_source)
        app.run()
    except RuntimeError as exc:
        print(f"Error: {exc}", file=sys.stderr)
    finally:
        if ssh_process is not None:
            print("Closing SSH connection and cleaning up remote ffmpeg...")
            ssh_process.terminate()
            ssh_process.wait()      
            if args.ssh:
                subprocess.run(["ssh", args.ssh, "killall -9 ffmpeg"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            print("Everything closed successfully.")


if __name__ == "__main__":
    main()