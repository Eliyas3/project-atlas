# Level 2 Engineering Answers

## Part A — Engineering Black Box (Shift Handover)
- **Location:** `candidate/black-box/handover.json` and `candidate/black-box/handover.md`
- **Verified Facts:**
  - `dTool = 0.14 m`, `EM-01` height = `0.08 m` (`01_shift_alpha_log.md`, `packages/robot-model/index.js`).
  - Valid `speedScale` is `[0.05, 1.0]` (`REC-02`, `docs/API_AND_ROBOT.md`).
  - Passing `seedJoints` to `solveIK` prevents 180° wrist flips (`REC-03`, `packages/kinematics/index.js`).
  - `GRIPPER_SLIP_FAULT` on Station A is a transient gripper fault, not an IK bug (`REC-06`).
- **Outdated / False Claims Debunked:**
  - `z = 0.36 m` clearance is **obsolete** (`MC-412` raised `baffle_main` from `0.28 m` to `0.42 m`).
  - `speedScale <= 0.80` cap is **false** (`REC-02` only tested `1.2`; `1.0` is valid).
  - Rewriting `packages/kinematics/index.js` is **misdiagnosed** (`REC-06` proved `dXY = 9.4 mm <= 32 mm`).

## Part B — Efficiency Optimization
- **Hypothesis:** Using `speedScale = 1.0` on collision-free joint moves (instead of `0.80–0.85`), `0.95` on linear approach/retract, and reducing `APPROACH_OFFSET_Z` from `0.14 m` to `0.10 m` will significantly reduce `simTime` and slightly reduce `totalJointMovement` and `endEffectorPathLength` without sacrificing collision safety or grasp reliability.
- **Measured Results (12/12 runs across all 6 scenarios):**
  - `avgTime`: `7.7891 s` -> `5.8816 s` (**+24.49% improvement**)
  - `avgJoint`: `11.0311 rad` -> `10.778 rad` (**+2.29% improvement**)
  - `avgPath`: `2.1993 m` -> `2.1143 m` (**+3.86% improvement**)
  - `collisions`: `0`, `pass`: `12/12 (100%)`
- **Trade-off Accepted:** Higher approach/retract speeds (`0.95`) and tighter `0.10 m` approach offset reduce vertical clearance margin, relying on `check_collision` and `read_filtered_object_pose` to remain collision-free.
