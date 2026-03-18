#!/usr/bin/env python3
"""
main.py — Grouper Boat Controller 
===========================================================

This is the main program that runs on the Raspberry Pi 5. It does three jobs
depending on which position the left switch (SWA) is in:

  UP   = DISARMED  — sends stop commands, motors are off, safe to handle
  MID  = MANUAL    — reads joystick via PPM and forwards it to Arduino
  DOWN = AUTO      — camera + YOLO + P"I"D takes over steering to chase balls

In all modes, the right button and right switch still fire the rake servos.

The output is always the same serial format to the Arduino:
  "A:1500,E:1500,T:xxxx,R:xxxx\\n"
The Arduino doesn't know or care whether a human or the AI is driving.
 "RAKE" and "SRAKE" are the output sent to the Arduino for the Quick Rake
 and Slow Rake commands respectively.

AUTONOMOUS MODE OVERVIEW:
  1. YOLO (a neural network) looks at each camera frame and finds "sports ball"
  2. Measure how far the ball is from the center of the frame (the "error")
  3. A PID controller converts that error into a steering command
  4. A state machine decides whether to SEEK, ALIGN, PURSUE, or CAPTURE
"""

import time
import sys
import threading


# =============================================================================
# HARDWARE SETTINGS
# =============================================================================

SERIAL_PORT     = "/dev/ttyUSB0"
SERIAL_BAUD     = 9600
GPIO_CHIP       = "/dev/gpiochip0"
PPM_PIN         = 17 # Physical Pin 11
UPDATE_INTERVAL = 0.05 # main loop runs at 20 Hz (every 50ms)


# =============================================================================
# CHANNEL MAP — T8S PPM output order (0-indexed)
#
#   Index | T8S Control          | Our Use
#   ------|----------------------|------------------------------------
#     0   | Right stick L/R      | unused
#     1   | Right stick U/D      | unused
#     2   | Left stick U/D       | THROTTLE (fwd=2000, back=1000)
#     3   | Left stick L/R       | RUDDER   (left=1000, right=2000)
#     4   | Right switch (SWB)   | SRAKE — slow rake (down=2000)
#     5   | Right button button  | RAKE  — standard "quick" rake (pressed=2000)
#     6   | Left switch (SWA)    | DISARM/ARM/AUTO (up=1000, down=2000)
#     7   | Spin dial (VRA)      | unused
# =============================================================================

CH_THROTTLE = 2
CH_RUDDER   = 3
CH_SWB      = 4
CH_RAKE_BTN = 5
CH_SWA      = 6

# PPM signal parameters
PPM_SYNC_MIN_US    = 3000   # sync gap threshold in microseconds
PPM_CHANNEL_MIN_US = 500    # minimum valid channel pulse
PPM_CHANNEL_MAX_US = 2500   # maximum valid channel pulse
PPM_NUM_CHANNELS   = 8      # T8S sends 8 channels per frame

THRESH_LOW  = 1250
THRESH_HIGH = 1750

DEFAULT_CHANNELS = [1500, 1500, 1500, 1500, 1500, 1000, 1000, 1500]

# Stop Motors
STOP_MSG = "A:1500,E:1500,T:1500,R:1500\n"


# =============================================================================
# AUTONOMOUS CONFIG
# Fine tune post tank time
# =============================================================================

# Timeout for autonomous mode since comp limit is 60 sec
AUTO_TIMEOUT_SEC = 60

AUTO_MODEL      = "yolo11n.pt"
AUTO_TARGET     = "sports ball"

# TODO: finetune confidence (camera not amazing so this is noisy, but a lot of balls could be ok)
AUTO_CONFIDENCE = 0.10

AUTO_CENTER_TOL = 150     # be within this pixel count to be "centered"
AUTO_STOP_AREA  = 30000   # bounding box area in pixels² — if bigger, ball is very close = CAPTURE

# Can fine tune these, but think it's ok to give the motors a lot of speed
# During tank time we weren't moving that fast and lower speeds might not get us enough monentum.
AUTO_MAX_TURN      = 500
AUTO_FORWARD       = 500
AUTO_CAPTURE_SPEED = 75 # Slow capture to ensure we get a ball (use momentum to get over edge)
AUTO_ALIGN_FORWARD = 200  # Lil slower when "aligning"

# SEEK starts fast to get out to the middle of the tank and then more conservative post 15 secs
# Introduce turning post 15 seconds cos we'll likely be in a pit of balls
AUTO_SEEK_PHASE1_SEC = 15
AUTO_SEEK_FAST_THROT = 500
AUTO_SEEK_FAST_TURN  = 100
AUTO_SEEK_SLOW_THROT = 150
AUTO_SEEK_SLOW_TURN  = 500

# PID gains — these control how aggressively the boat steers toward the ball
#
# From the slides:
#   T_D = e * Kp + ∫e·dt * Ki + ė * Kd
#
# In our case:
#   e   = pixel error (how far ball is from frame center)
#   T_D = rudder offset (how hard to turn)

# Proportional Gain higher = more agressive turns. Ex. off 100px rudder offset is 80.
AUTO_KP = 0.8

# Integral Gain: Disabled. Was suggested that setting this would accumulate on water
# due to currents and cause the boat to spiral. Not worth the trouble for our ball tracking.
AUTO_KI = 0.0

# Derivative Gain: dampens oscillation by reacting to error CHANGE RATE.
# If error shrinks fast reduce this to avoid overshooting
AUTO_KD = 0.1

# =============================================================================
# PPM READER
#
# Reads the PPM signal from the R8EF receiver in a background thread.
#
# PPM (Pulse Position Modulation) encodes all 8 channels on a single wire:
#   1. A long gap (>3000μs) = sync pulse, marks the start of a new frame
#   2. Then 8 shorter pulses follow, each 1000-2000μs long
#   3. The duration of each pulse = that channel's value
# =============================================================================

class PPMReader:

    def __init__(self):
        import gpiod
        from gpiod.line import Direction, Edge

        self.channels = list(DEFAULT_CHANNELS)
        self.lock = threading.Lock()
        self.running = True

        # Tells kernel to watch our PPM pin for rising edges
        self.request = gpiod.request_lines(
            GPIO_CHIP,
            consumer="ppm_reader",
            config={
                PPM_PIN: gpiod.LineSettings(
                    direction=Direction.INPUT,
                    edge_detection=Edge.RISING,
                )
            },
        )

        # Start decoding in a background thread
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()

    def _read_loop(self):
        """Continuously decode PPM frames in the background."""
        last_ts = None
        ch_idx = 0
        buf = list(DEFAULT_CHANNELS)

        while self.running:
            # Block until a rising edge arrives (or 100ms timeout so exit)
            if not self.request.wait_edge_events(timeout=0.1):
                continue

            for event in self.request.read_edge_events():
                now = event.timestamp_ns
                if last_ts is not None:
                    gap = (now - last_ts) / 1000.0  # nanoseconds → microseconds

                    if gap > PPM_SYNC_MIN_US:
                        # Sync gap detected — this frame is complete
                        if ch_idx >= PPM_NUM_CHANNELS:
                            # get all 8 channels — publish them
                            with self.lock:
                                self.channels = list(buf)
                        # Reset for the next frame
                        ch_idx = 0
                        buf = list(DEFAULT_CHANNELS)

                    elif PPM_CHANNEL_MIN_US < gap < PPM_CHANNEL_MAX_US:
                        # Normal channel pulse — store its duration
                        if ch_idx < PPM_NUM_CHANNELS:
                            buf[ch_idx] = gap
                            ch_idx += 1

                last_ts = now

    def get(self, index):
        """Read one channel's current value. Thread-safe."""
        with self.lock:
            if 0 <= index < len(self.channels):
                return self.channels[index]
            return 1500

    def get_all(self):
        """Read all 8 channel values. Returns a copy. Thread-safe."""
        with self.lock:
            return list(self.channels)

    def close(self):
        """Stop the background thread and release the GPIO pin."""
        self.running = False
        self.thread.join(timeout=1)
        self.request.release()


# =============================================================================
# PID CONTROLLER
# =============================================================================

class PID:

    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.reset()

    def reset(self):
        """Clear all accumulated state. Call when switching states."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_time = time.time()

    def compute(self, error):
        """
        Given the current error, return the PID output.
        Must be called regularly (every loop iteration) for D term to work.
        """
        now = time.time()
        dt = max(now - self._prev_time, 1e-6)  # time since last call (avoid /0)

        # P term: proportional to current error
        p_term = self.kp * error

        # I term: accumulated error over time (disabled since Ki=0)
        self._integral += error * dt
        i_term = self.ki * self._integral

        # D term: rate of change of error
        # If error was 200 last frame and is 150 now, it's shrinking → reduce turn
        # If error was 200 and is now 250, it's growing → turn harder
        derivative = (error - self._prev_error) / dt
        d_term = self.kd * derivative

        # Save state for next call
        self._prev_error = error
        self._prev_time = now

        return p_term + i_term + d_term


# =============================================================================
# BALL TRACKER
#
# This class owns the camera and the YOLO model. It handles:
#   - Loading YOLO at boot (preload_model)
#   - Opening/closing the PiCamera when entering/leaving autonomous mode
#   - Running object detection on each frame
#   - The autonomous state machine that decides how to drive
#
# The state machine has four states:
#
#   SEEK    → No ball visible. Drive around looking for one.
#             Phase 1 (0-15s): charge forward fast to cover ground.
#             Phase 2 (15s+): slow down and spin to scan the area.
#
#   ALIGN   → Ball found but it's off to one side. PID controller steers
#             toward it while driving forward at moderate speed.
#             This is where Kp matters: error × Kp = turn amount.
#
#   PURSUE  → Ball is centered in frame. Drive straight forward at full speed
#             to close the distance.
#
#   CAPTURE → Ball is very close (bounding box fills the frame).
#             Slow crawl forward to scoop it into the rake.
#
# compute_command() runs once per main loop iteration (~20 Hz) and returns
# (throttle, rudder) values in the 1000-2000 range, which get sent to the
# Arduino as the same "T:xxxx,R:xxxx" serial format used in manual mode.
# =============================================================================

class BallTracker:

    def __init__(self):
        self.model = None
        self.camera = None
        self._cam_type = None
        self.pid = PID(AUTO_KP, AUTO_KI, AUTO_KD)
        self.state = "SEEK"
        self.active = False
        self.start_time = 0

    def preload_model(self):
        """
        Load YOLO model at boot time so there's no delay when flipping to auto.
        Also runs one dummy inference to warm up the model (first inference is
        always slow because it has to allocate GPU/CPU memory).
        """
        from ultralytics import YOLO
        import numpy as np
        self.model = YOLO(AUTO_MODEL)
        dummy = np.zeros((480, 640, 3), dtype=np.uint8)
        self.model(dummy, conf=AUTO_CONFIDENCE, verbose=False)

    def activate(self):
        """Open camera and start autonomous mode."""
        try:
            from picamera2 import Picamera2
            self.camera = Picamera2()
            cfg = self.camera.create_preview_configuration(
                main={"format": "RGB888", "size": (640, 480)})
            self.camera.configure(cfg)
            self.camera.start()
            self._cam_type = "picamera"
        except Exception:
            import cv2
            self.camera = cv2.VideoCapture(0)
            self._cam_type = "usb"

        self.active = True
        self.state = "SEEK"
        self.pid.reset()
        self.start_time = time.time()

    def deactivate(self):
        """Close camera and exit autonomous mode."""
        if self.camera:
            try:
                if self._cam_type == "picamera":
                    self.camera.stop()
                    self.camera.close()
                else:
                    self.camera.release()
            except Exception:
                pass
            self.camera = None
            self._cam_type = None
            time.sleep(0.5)
        self.active = False
        self.state = "SEEK"

    def is_timed_out(self):
        """Checks has the 60-second auto timer expired."""
        if not self.active:
            return False
        return (time.time() - self.start_time) > AUTO_TIMEOUT_SEC

    def time_remaining(self):
        """Seconds left before auto timeout."""
        if not self.active:
            return 0
        return max(0, AUTO_TIMEOUT_SEC - (time.time() - self.start_time))

    def _get_frame(self):
        """Grab one frame from the camera. Returns numpy array or None."""
        if self.camera is None:
            return None
        if self._cam_type == "picamera":
            return self.camera.capture_array()
        ok, frame = self.camera.read()
        return frame if ok else None

    def _find_ball(self, frame):
        """
        Run YOLO on the frame. Find the largest "sports ball" bounding box.

        Returns:
            (box, area) where box = (x1, y1, x2, y2) in pixels
            (None, 0) if no ball detected
        """
        results = self.model(frame, conf=AUTO_CONFIDENCE, verbose=False)
        boxes = results[0].boxes
        if boxes is None or len(boxes) == 0:
            return None, 0

        # all_detections = []

        best_box, best_area = None, 0
        for box in boxes:
            name = self.model.names[int(box.cls[0])]
            # conf = float(box.conf[0])
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
            area = (x2 - x1) * (y2 - y1)

            # all_detections.append(f"{name}({conf:.2f} area={int(area)})")

            # Skip anything that isn't our target class
            if name != AUTO_TARGET:
                continue
            # Keep the largest (closest) ball
            if area > best_area:
                best_area = area
                best_box = (x1, y1, x2, y2)

        # if all_detections:
        #     print(f"\n[YOLO] Detected: {', '.join(all_detections)}")

        return best_box, best_area


    def compute_command(self):
        """
        Handles state machine.
        """

        if self.model is None:
            # print("\n Model is None!")
            return 1500, 1500

        frame = self._get_frame()
        if frame is None:
            # print("\n No frame from camera!")
            return 1500, 1500

        # Run YOLO detection on frame
        ball, area = self._find_ball(frame)

        # Seek
        if ball is None:
            if self.state != "SEEK":
                self.state = "SEEK"
                self.pid.reset()

            elapsed = time.time() - self.start_time

            if elapsed < AUTO_SEEK_PHASE1_SEC:
                thr = 1500 + AUTO_SEEK_FAST_THROT
                rud = 1500 + AUTO_SEEK_FAST_TURN
                # print(f"\n[AUTO] SEEK-FAST ({elapsed:.0f}s) → T:{thr} R:{rud}")
            else:
                thr = 1500 + AUTO_SEEK_SLOW_THROT
                rud = 1500 + AUTO_SEEK_SLOW_TURN
                # print(f"\n[AUTO] SEEK-SCAN ({elapsed:.0f}s) → T:{thr} R:{rud}")

            return thr, rud

        # Capture
        if area > AUTO_STOP_AREA:
            if self.state != "CAPTURE":
                self.state = "CAPTURE"
                self.pid.reset()
            thr = 1500 + AUTO_CAPTURE_SPEED
            rud = 1500
            # print(f"\n[AUTO] CAPTURE (area={int(area)}) → T:{thr} R:{rud}")
            return thr, rud

        # Compute pixel error
        frame_center_x = frame.shape[1] / 2
        ball_center_x = (ball[0] + ball[2]) / 2
        error_x = ball_center_x - frame_center_x

        # Align
        if abs(error_x) > AUTO_CENTER_TOL:
            if self.state != "ALIGN":
                self.state = "ALIGN"
            pid_output = self.pid.compute(error_x)
            turn = max(-AUTO_MAX_TURN, min(AUTO_MAX_TURN, pid_output))
            thr = 1500 + AUTO_ALIGN_FORWARD
            rud = int(1500 + turn)
            # print(f"\n[AUTO] ALIGN (err={error_x:.0f} pid={pid_output:.1f}) → T:{thr} R:{rud}")
            return thr, rud

        # Pursue
        if self.state != "PURSUE":
            self.state = "PURSUE"
            self.pid.reset()
        thr = 1500 + AUTO_FORWARD
        rud = 1500
        # print(f"\n[AUTO] PURSUE (err={error_x:.0f} area={int(area)}) → T:{thr} R:{rud}")
        return thr, rud


# =============================================================================
# HELPERS
# =============================================================================

def pulse_to_switch(pulse_us):
    """Convert a raw PPM pulse value into a switch position name."""
    if pulse_us < THRESH_LOW:
        return "UP"
    if pulse_us > THRESH_HIGH:
        return "DOWN"
    return "MID"


def build_serial_message(throttle, rudder):
    """Build the serial command string. Clamps values to 1000-2000."""
    t = max(1000, min(2000, int(throttle)))
    r = max(1000, min(2000, int(rudder)))
    return f"A:1500,E:1500,T:{t},R:{r}\n"


# =============================================================================
# MAIN LOOP
#
# This is the 20 Hz loop that ties everything together:
#   1. Read switch positions from PPM
#   2. Handle mode transitions (disarm / manual / auto)
#   3. Handle rake button presses
#   4. Compute motor command (from sticks OR from BallTracker)
#   5. Send command to Arduino over serial
# =============================================================================

def main():
    try:
        import gpiod
    except ImportError:
        sys.exit(1)

    ppm = PPMReader()

    arduino = None
    try:
        import serial as pyserial
        arduino = pyserial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=1)
        time.sleep(2)
    except Exception:
        pass

    tracker = BallTracker()
    tracker.preload_model()

    # Track previous switch states for edge detection
    prev_swa      = None
    prev_rake_btn = None
    prev_swb      = None

    try:
        while True:
            swa      = pulse_to_switch(ppm.get(CH_SWA))
            rake_btn = pulse_to_switch(ppm.get(CH_RAKE_BTN))
            swb      = pulse_to_switch(ppm.get(CH_SWB))

            # Check left trigger
            if swa != prev_swa:
                if prev_swa == "DOWN" and tracker.active:
                    tracker.deactivate()

                if swa == "DOWN":
                    tracker.activate()

                prev_swa = swa

            if tracker.active and tracker.is_timed_out():
                tracker.deactivate()
                swa = "UP"
                prev_swa = "UP"

            # Check rakes
            if rake_btn == "DOWN" and prev_rake_btn != "DOWN":
                if arduino:
                    arduino.write(b"RAKE\n")
            prev_rake_btn = rake_btn

            if swb == "DOWN" and prev_swb != "DOWN":
                if arduino:
                    arduino.write(b"SRAKE\n")
            prev_swb = swb

            # Sets based on left trigger
            if swa == "UP":
                msg = STOP_MSG

            elif swa == "MID":
                throttle = ppm.get(CH_THROTTLE)
                rudder   = ppm.get(CH_RUDDER)
                msg = build_serial_message(throttle, rudder)

            elif swa == "DOWN" and tracker.active:
                auto_thr, auto_rud = tracker.compute_command()
                msg = build_serial_message(auto_thr, auto_rud)

            else:
                msg = STOP_MSG

            if arduino:
                arduino.write(msg.encode())

            time.sleep(UPDATE_INTERVAL)

    except KeyboardInterrupt:
        pass

    finally:
        tracker.deactivate()
        if arduino:
            arduino.write(STOP_MSG.encode())
            time.sleep(0.1)
            arduino.close()
        ppm.close()


if __name__ == "__main__":
    main()
