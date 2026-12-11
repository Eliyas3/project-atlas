# PROJECT ATLAS — LEVEL 3: Integrated Robotic Welding System

## Task 1 — Documentation & Capability Discovery
- **FANUC R-30iB Plus Controller:**
  - Supports **EtherNet/IP Explicit/Implicit Messaging (CIP)** for reading/writing Position Registers (`PR[]`), Numeric Registers (`R[]`), and Digital/Group I/O (`DI/DO`, `GI/GO`), as well as **KAREL TCP/IP Socket Messaging** for streaming `MOVEJ`/`MOVEL` commands.
  - Retains its own internal safety/kinematic motion planner; external hosts command target poses/registers and monitor busy/in-position status.
- **Migatronic Sigma + Anybus EtherNet/IP Adapter:**
  - Exposes cyclic EtherNet/IP I/O assemblies: **Output Assembly** (weld start/stop, program/recipe ID, current, wire-feed speed, gas flow) and **Input Assembly** (arc-detect, actual current/voltage, error/fault codes).
- **PLC-Controlled Linear Track:**
  - Controlled via **Modbus TCP** (or EtherNet/IP) holding registers for target position (`mm`) and speed (`mm/s`), plus coils/inputs for move-start, in-position, and fault status.
- **Raspberry Pi Host:**
  - Runs the unified Python CLI (`candidate/level3_welding/cli.py`) over a 100/1000 Mbps Industrial Ethernet switch, coordinating sequential track positioning, robot motion, and welding.

## Task 2 — Electrical & Communication Architecture

```mermaid
flowchart LR
    RPi["Raspberry Pi (Unified CLI)"] <-->|"Industrial Ethernet Switch (TCP/IP)"| FANUC["FANUC R-30iB Plus (EtherNet/IP / KAREL)"]
    RPi <-->|"EtherNet/IP I/O"| Anybus["Migatronic Sigma + Anybus EIP"]
    RPi <-->|"Modbus TCP"| PLC["Track PLC (Motorized Linear Track)"]
    PLC -->|"24V DC Hardwired E-Stop & Interlock"| FANUC
    FANUC -->|"24V DC Arc-Enable / Safety"| Anybus
```

- **Electrical & Safety:** All controllers share a common 24V DC control supply and a **hardwired dual-channel E-Stop loop** (safety relay). Track-in-motion and Arc-active interlocks are enforced both in PLC/robot hardware I/O and in software.
- **Alternative Architecture:** Use the **Track PLC as the EtherNet/IP Scanner** (master) for both the FANUC robot and Migatronic welder, with the Raspberry Pi only sending high-level job triggers to the PLC.
  - *Trade-off:* Deterministic real-time PLC scan cycle, but less flexible for rapid CLI/Python recipe & path iteration compared to Raspberry Pi orchestration.

## Task 3 — Unified Control Abstraction & Pseudocode
- **Abstraction (`candidate/level3_welding/abstraction.py`):**
  - `RobotAdapter`: `initialize()`, `movej(joints_deg, speed_pct)`, `movel(pose_mm_deg, speed_mm_s)`, `get_status()`
  - `WelderAdapter`: `initialize()`, `configure_recipe(program_id, current_a, wire_feed_m_min, gas_l_min)`, `arc_on()`, `arc_off()`, `get_feedback()`
  - `TrackPLCAdapter`: `initialize()`, `move_track(position_mm, speed_mm_s)`, `get_position()`
- **Dual FANUC Adapters:** `FanucR30iBEIPAdapter` (EtherNet/IP CIP) and `FanucR30iBKarelAdapter` (KAREL TCP Socket) implement the exact same `RobotAdapter` interface, so the CLI runs identically with `--adapter eip` or `--adapter karel`.
- **Pseudocode (Complete Weld Cycle):**
  ```text
  initialize(track, robot, welder)
  track.move_track(1200.0 mm); verify(track.get_position() == 1200.0)
  robot.movej(approach_joints); robot.movel(seam_start_pose)
  welder.configure_recipe(prog=12, 185A, 7.5 m/min, 16 L/min)
  if welder.arc_on().ok:
      robot.movel(seam_end_pose, speed=12 mm/s)
      welder.arc_off()
  else:
      welder.arc_off(); abort_safely()
  robot.movel(retract_pose); robot.movej(home_joints)
  track.move_track(2400.0 mm)
  ```

## Task 5 — Engineering Conclusion
- **Documented vs. Simulated:** Manufacturer protocols (FANUC EtherNet/IP & KAREL, Migatronic Anybus EIP, PLC Modbus TCP) are modeled in `simulator.py` with deterministic state, safety interlocks (`INTERLOCK_TRACK_MOVING`, `INTERLOCK_ARC_ACTIVE`), and fault injection (`ARC_IGNITION_FAULT`).
- **Real Hardware Deployment Needs:** Physical EtherNet/IP scanner library (e.g., `pycomm3`), `pymodbus` for the PLC, real-time 24V DC safety relay wiring, and teach-pendant calibration of seam frames (`UFRAME`/`UTOOL`).
