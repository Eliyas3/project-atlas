# Level 3 — Integrated Robotic Welding System (Simple Guide)

![Level 3 Architecture](./architecture.jpg)

## CLI Commands (Run on Raspberry Pi)
- `python candidate/level3_welding/cli.py run-cycle --adapter eip` — Runs the full welding cycle using **EtherNet/IP CIP**.
- `python candidate/level3_welding/cli.py run-cycle --adapter karel` — Runs the exact same cycle using **KAREL TCP Socket**.
- `python candidate/level3_welding/cli.py fault-demo` — Simulates an `ARC_IGNITION_FAULT` and shows safe recovery.

## Working Commands & Functions (Simple Explanation)
1. **Track PLC (`TrackPLCAdapter` — Modbus TCP):**
   - `initialize()` — Connects to the PLC (`192.168.1.30:502`) and homes the track.
   - `move_track(position_mm, speed_mm_s)` — Moves the linear track to Station A (`1200 mm`) or Station B (`2400 mm`).
   - `get_position()` — Confirms the track arrived at the target position.
2. **FANUC Robot (`RobotAdapter` — EtherNet/IP or KAREL):**
   - `initialize()` — Connects to the R-30iB Plus controller and turns Servo ON.
   - `movej(joints_deg, speed_pct)` — Moves the arm in joint space to a safe approach/home pose.
   - `movel(pose_mm_deg, speed_mm_s)` — Moves the welding torch in a straight line along the seam.
   - `get_status()` — Reads current joint angles and TCP pose.
3. **Migatronic Welder (`WelderAdapter` — Anybus EtherNet/IP):**
   - `initialize()` — Maps the Anybus EtherNet/IP I/O assemblies (`192.168.1.20`).
   - `configure_recipe(program_id, current_a, wire_feed_m_min, gas_l_min)` — Sets weld current, wire feed, and shielding gas.
   - `arc_on()` / `arc_off()` — Ignites and extinguishes the welding arc.
   - `get_feedback()` — Reads `arc_active`, actual current (`A`), and voltage (`V`).
