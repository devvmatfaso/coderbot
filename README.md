# CoderBot – Real-Time Robot Control

A multithreaded C application for controlling a two-wheel robot on Raspberry Pi, combining feedback control, odometry and Linux real-time scheduling. 

Realized as final project of Embedded System course during the studies at Univesity of Milano-Bicocca.

## Key Features
- PID wheel-speed control and encoder-based odometry.
- Periodic control and odometry tasks using POSIX threads.
- EDF/CBS scheduling through Linux `SCHED_DEADLINE`
- Shared-state synchronization with priority-inheritance mutexes.

## Architecture
```
User input (Distance target) → Control task → Motors
                                      ↑          ↓
                             Encoder feedback ← Wheels
                                      ↓                
                              Odometry task
                                       
```

## Repository Structure
- src/: control, motor, odometry, task and application logic.
- include/: corresponding headers and shared definitions.
- docs/: experimental report and plots.
