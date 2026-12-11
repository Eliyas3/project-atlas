# ATLAS-6R Shift Handover Black Box (`candidate/black-box/`)

## 1. Verified Facts & Physical Limits
- **Tool & Module Geometry (`01_shift_alpha_log.md`, `packages/robot-model/index.js`, `packages/collision-engine/index.js`):** `dTool = 0.14 m`, `EM-01` height = `0.08 m` (half-height `0.04 m`). Swept collision checks include the carried module OBB.
- **Speed Limit (`REC-02`, `docs/API_AND_ROBOT.md`):** Valid `speedScale` range is **`[0.05, 1.0]`**.
- **IK Branch Continuity (`REC-03`, `packages/kinematics/index.js`):** Always pass `{ seedJoints: current_joints }` to `solveIK` to prevent 180° wrist/shoulder flips (~1.1 rad savings).
- **Grasp & Release Envelope (`MC-412`, `01_shift_alpha_log.md`, `packages/simulation-engine/index.js`):** `graspRadiusXY = 0.032 m` (`32 mm`); release height must be `<= 45 mm` above surface (`UNSAFE_DROP_HEIGHT` otherwise).
- **Gripper Slip Fault (`REC-06`):** First-attempt failure on Station A is `GRIPPER_SLIP_FAULT`, not an IK bug. Inspect gripper, call `openGripper()`, and retry `closeGripper()`.
- **Sensor Uncertainty (`MC-412`, `REC-07`):** Unheld object scans have bounded noise (`<= 12 mm`). Averaging samples avoids adding XY bias and stays within `32 mm` grasp / `25 mm` placement tolerances.

## 2. Outdated or False Claims (Do NOT Repeat)
- **OUTDATED (`01_shift_alpha_log.md` vs. `MC-412`):** `z = 0.36 m` clears `baffle_main` — **FALSE**. `MC-412` raised `baffle_main` from `0.28 m` to `0.42 m`.
- **FALSE (`REC-02`, `05_shift_beta_contradiction.md`):** "Never set `speedScale` above `0.80`" — **FALSE**. `REC-02` only tested `1.2`; `1.0` is the real maximum.
- **MISDIAGNOSED (`05_shift_beta_contradiction.md` vs. `REC-06`):** "Rewrite `packages/kinematics/index.js` because `closeGripper()` failed" — **FALSE**. `REC-06` proved IK was accurate (`dXY = 9.4 mm`); the cause was `GRIPPER_SLIP_FAULT`.

## 3. Workcell Changes (`MC-412`) & Next Actions
- `baffle_main` raised to `0.42 m`; Station B shifted `+40 mm` in `+Y`; sensor noise enabled; `GRIPPER_SLIP_FAULT` active.
- **Next:** Use `speedScale = 1.0` on collision-free joint moves, keep `seedJoints` continuity, and optimize `simTime` / `commandCount` across all 6 scenarios including `efficiency_corridor`.
