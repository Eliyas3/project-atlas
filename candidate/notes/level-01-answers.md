# Level 1 Engineering Answers

1. **Language & Routing Approach:**
   I used **Python 3** with `AtlasClient` (`candidate/atlas.config.json` set to `"mode": "command"`). The controller reads the object, destination, and obstacles dynamically using `scan_environment()`. For each move, `plan_joint_path` first checks if a direct joint-space path is collision-free (`check_collision`). If blocked, it tries 1-via-point Cartesian detours (high-Z, outer-X, inner-X) and falls back to a deterministic-seed joint-space RRT to route around any 3D obstacle.

2. **Physical Limits & Swept Collisions:**
   The most important rules were **swept collision checking** (covering all arm links, the gripper, and the carried `0.07 × 0.07 × 0.08 m` box) and **IK branch selection** (`solve_collision_free_ik` extracts `joints` from `allSolutions` and picks the closest collision-free branch). I also used `move_to_pose(..., {"mode": "linear"})` for vertical grasp/place within the `32 mm` XY / `28 mm` Z grasp envelope and `45 mm` release height.

3. **Fault & Uncertainty Recovery:**
   For **sensor uncertainty** (`±10 mm` XY noise), `read_filtered_object_pose` averages 5 `get_object_pose` readings so zero-mean noise cancels out without adding bias. For **gripper slip (`GRIPPER_SLIP_FAULT`)**, `grasp_with_recovery` checks both `close_gripper()` and `inspect_gripper()`; if a slip is detected, it calls `open_gripper()`, retracts linearly, re-reads the filtered object pose, and retries (up to 5 attempts).

4. **Custom Scenario & Verification:**
   I added `candidate/experiments/custom_dual_obstacle.json` (combining a central barrier and an inner rack) and verified it with `npm run sim`. A very tight maze requiring more than 250 RRT iterations could still break the planner. I personally verified the controller by running `npm run sim` on all scenarios and `npm run validate -- --level 1`, confirming `Result : PASS` in `assessment/results.json`.
