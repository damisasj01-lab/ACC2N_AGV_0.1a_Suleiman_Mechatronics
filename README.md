# ACC2N_AGV_0.1a_Suleiman_Mechatronics

**Name:** Suleiman Jovani Damisa  |  **Department:** Mechatronics
**Task:** Motor control of the 6 hub motors with encoder feedback (PID), driven by the v and w command. Simulate straight driving and turning.

## What is in this repo
| Folder | Contents |
|---|---|
| `src/agv_motor_control.py` | Motor model, encoder, PID, skid-steer kinematics, yaw-rate loop (the design) |
| `src/run_all.py` | Runs the 7 simulation scenarios, writes `data/*.csv` and `data/summary.json` |
| `src/make_figures.py`, `src/make_video2.py` | Figures and the dashboard recording |
| `firmware/motor_control_esp32.ino` | Same algorithm as ESP32 firmware (reference, not run on hardware) |
| `figures/` | Design and simulation screenshots |
| `video/mechatronics_simulation.mp4` | Screen recording of the simulation |
| `data/` | Logged results (CSV) |
| `report/` | Report PDF |

**Video:** `video/mechatronics_simulation.mp4` (116 s, 0.75 MB, inside GitHub's 25 MB browser limit, so it can be played or downloaded straight from the repo)

## Design in one paragraph
Each of the 6 wheels has its own PID loop at 50 Hz that reads its encoder (4096 counts/rev) and sets PWM to a 24 V / 15 A H-bridge channel. The (v, w) command (20 Hz, v in -1.5..1.5 m/s, w in -1..1 rad/s) is converted to left and right wheel RPM (`vL = v - w*b/2`, `vR = v + w*b/2`, wheel radius 0.15 m, track 0.65 m). The three left wheels share one setpoint and the three right wheels share another. A slew limiter holds acceleration to 1 m/s². Feed-forward gives a fast response, conditional integration prevents windup, and an outer yaw-rate PI loop using the IMU gyro corrects skid-steer scrub so a 1.0 rad/s command really gives 1.0 rad/s.

**Motor model:** 24 V brushed DC model with the datasheet numbers (100 W, 6 N.m, 100 RPM), used as the brief allows for a brushless motor.

Repo: https://github.com/damisasj01-lab/ACC2N_AGV_0.1a_Suleiman_Mechatronics

## Results (all from `data/summary.json`)
| Test | Result |
|---|---|
| Straight 1.0 m/s | speed error < 0.001 %, heading drift 0.06 deg in 8 s, wheel spread < 1 RPM |
| Straight 1.5 m/s (max) | 1.500 m/s (95.5 RPM, inside the 100 RPM motor limit) |
| Pivot w = 1.0 rad/s | 1.006 rad/s achieved, 0.0009 m/s drift, wheels +/-27 RPM |
| Arc v = 1.0, w = 0.5 | left 49.9 RPM, right 77.4 RPM, v = 1.000 m/s |
| 15 deg slope + 20 kg | holds 1.0 m/s, 6.3 N.m per wheel (rating 6.0), 3 A per motor of 15 A |
| Open loop (no PID) | +5 % speed error, 4.8 deg heading drift in 8 s |
| Battery at 21 V | still 1.000 m/s (feed-forward scales with battery voltage) |

## Run it
```
pip install numpy matplotlib
python src/run_all.py
python src/make_figures.py
python src/make_video2.py   # optional: re-renders the recording
```

## Sources
Skid-steer kinematics and PID anti-windup are standard textbook methods (e.g. Siegwart, Nourbakhsh, Scaramuzza, *Introduction to Autonomous Mobile Robots*; Astrom and Murray, *Feedback Systems*). Datasheet values from ACC2N_AGV_0.1a brief. All code here is my own.
