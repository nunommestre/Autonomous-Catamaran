# The Goliath Grouper

Autonomous ball-collection catamaran built for a hackathon. Runs on a Raspberry Pi 5 with a camera and an Arduino motor controller. Operates in three modes (Disarmed, Manual, Auto), and uses YOLO + a PID controller to chase and capture floating sports balls.

![System Diagram](images/system_diagram.png)

## Highlights
- Manual and fully autonomous driving modes via RC transmitter
- YOLO model detects a "sports ball"; PID steers to center and pursue
- Simple serial protocol from Pi → Arduino (same format for manual/auto)
- Rake servos triggered from right switch/button for ball capture

## Hardware Overview
- Raspberry Pi 5 (PPM input via `gpiod`, camera via PiCamera2)
- Arduino (drives motors/servos; see `motors.ino`)
- RC TX/RX: T8S transmitter → R8EF receiver (PPM)
- Camera: Raspberry Pi Camera

Images for wiring up the circuit and design:

![CAD](images/cad.png)
![Electronics Connected](images/connected.png)
![Raspberry Pi](images/pi.png)
![Arduino](images/arduino.png)

## Controls And Channels
PPM channel map (0-indexed) as used by `main.py`:

- `0` Right stick L/R → unused
- `1` Right stick U/D → unused
- `2` Left stick U/D → THROTTLE (fwd=2000, back=1000)
- `3` Left stick L/R → RUDDER (left=1000, right=2000)
- `4` Right switch (SWB) → `SRAKE` slow rake (down=2000)
- `5` Right button → `RAKE` quick rake (pressed=2000)
- `6` Left switch (SWA) → DISARM/MANUAL/AUTO (up=1000, down=2000)
- `7` Spin dial (VRA) → unused

![Controller Layout](images/controls.png)

## Autonomous Mode
Pipeline, implemented in `main.py`:

1. YOLO detects objects in each camera frame; we keep the largest "sports ball"
2. Compute horizontal pixel error from frame center
3. PID controller converts error to a rudder offset
4. State machine drives behavior: `SEEK` → `ALIGN` → `PURSUE` → `CAPTURE`

![Software Flow](images/software_flow.png)

## Software Layout
- `main.py` — Raspberry Pi 5 controller: PPM reader, YOLO, PID, state machine, serial out
- `motors.ino` — Arduino code for motors/servos
- `rc-controller.service` — systemd unit for running on boot

### Serial Message Format
Pi sends the same format in all modes:

```
A:1500,E:1500,T:xxxx,R:xxxx\n
```

`RAKE` and `SRAKE` commands are also sent to trigger the capture rake.

The arduino looks for the \n (newline character) as the delimeter
## Setup (Raspberry Pi)
Create a virtual environment and install packages:

```
python -m venv rcenv --system-site-packages
source rcenv/bin/activate
pip install pyserial ultralytics gpiod --break-system-packages
```

Place the YOLO model named `yolo11n.pt` in the project root (or edit the path in `main.py`).

Run manually:

```
python3 main.py
```

## Run On Boot (systemd)
Example service file is provided in `rc-controller.service`. Adjust paths/usernames to match your Pi (defaults assume a user `grouper` and venv at `/home/grouper/rcenv`). Then:

```
sudo cp rc-controller.service /etc/systemd/system/rc-controller.service
sudo systemctl daemon-reload
sudo systemctl enable rc-controller
sudo systemctl start rc-controller
```
