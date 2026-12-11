"""
PROJECT ATLAS — Level 1 Autonomous Mission Controller (Python)

Implements a fault-resilient ATLAS-6R pick-and-place controller with:
- Multi-sample sensor noise filtering
- Collision-free motion planning (direct, Cartesian via-points, and joint-space RRT)
- Linear approach/retract for precise grasping and placement
- Bounded gripper slip detection and recovery
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))

from atlas_client import AtlasClient  # noqa: E402

JOINT_LIMITS: List[Tuple[float, float]] = [
    (-2.967, 2.967),
    (-1.745, 2.094),
    (-2.269, 2.094),
    (-3.142, 3.142),
    (-2.094, 2.094),
    (-3.142, 3.142),
]

APPROACH_OFFSET_Z = 0.10
PLACE_CLEARANCE_Z = 0.005
MAX_GRASP_ATTEMPTS = 5
SENSOR_SAMPLES = 5


def _joint_dist(q1: List[float], q2: List[float]) -> float:
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(q1, q2)))


def _clamp_joints(q: List[float]) -> List[float]:
    return [max(lo, min(hi, val)) for val, (lo, hi) in zip(q, JOINT_LIMITS)]


def read_filtered_object_pose(
    client: AtlasClient, object_id: str, samples: int = SENSOR_SAMPLES
) -> Tuple[List[float], float]:
    """Average multiple sensor readings to mitigate bounded XY sensor noise."""
    positions: List[List[float]] = []
    yaws: List[float] = []
    for _ in range(samples):
        res = client.get_object_pose(object_id)
        if res.get("ok") and "data" in res:
            data = res["data"]
            pos = data.get("position")
            if isinstance(pos, list) and len(pos) == 3:
                positions.append(pos)
                yaws.append(float(data.get("yaw", 0.0)))
    if not positions:
        raise RuntimeError(f"Failed to read valid pose for object {object_id}")

    n = len(positions)
    avg_pos = [
        sum(p[0] for p in positions) / n,
        sum(p[1] for p in positions) / n,
        sum(p[2] for p in positions) / n,
    ]
    avg_yaw = sum(yaws) / n
    return avg_pos, avg_yaw


def solve_collision_free_ik(
    client: AtlasClient,
    position: List[float],
    yaw: float,
    seed_joints: List[float],
) -> Optional[List[float]]:
    """Solve IK and return the closest collision-free joint branch."""
    res = client.solve_ik(
        {"position": position, "yaw": yaw}, {"seedJoints": seed_joints}
    )
    if not res.get("ok"):
        return None
    data = res["data"]
    candidates: List[List[float]] = []
    if isinstance(data.get("allSolutions"), list) and data["allSolutions"]:
        for sol in data["allSolutions"]:
            if isinstance(sol, dict) and isinstance(sol.get("joints"), list):
                candidates.append(sol["joints"])
            elif isinstance(sol, list):
                candidates.append(sol)
    elif isinstance(data.get("joints"), list):
        candidates.append(data["joints"])

    for q in candidates:
        chk = client.check_collision(q)
        if chk.get("ok") and not chk["data"].get("colliding", True):
            return q
    return None


def is_segment_free(
    client: AtlasClient, q_from: List[float], q_to: List[float]
) -> bool:
    """Check whether a joint-space segment is collision-free."""
    chk = client.check_collision({"fromJoints": q_from, "toJoints": q_to})
    return bool(chk.get("ok") and not chk["data"].get("colliding", True))


def plan_joint_path(
    client: AtlasClient,
    q_start: List[float],
    q_goal: List[float],
    start_pos: List[float],
    goal_pos: List[float],
    yaw: float,
) -> List[List[float]]:
    """
    Plan a collision-free joint-space path from q_start to q_goal.
    Tries:
      1. Direct segment
      2. 1-via-point Cartesian detours (high-Z, outer-X, inner-X)
      3. Seeded joint-space RRT
    """
    if is_segment_free(client, q_start, q_goal):
        return [q_goal]

    mid_x = 0.5 * (start_pos[0] + goal_pos[0])
    mid_y = 0.5 * (start_pos[1] + goal_pos[1])
    via_positions = [
        [mid_x, mid_y, 0.65],
        [mid_x, mid_y, 0.78],
        [mid_x, mid_y, 0.52],
        [0.58, mid_y, 0.45],
        [0.64, mid_y, 0.55],
        [0.58, mid_y, 0.65],
        [0.28, mid_y, 0.48],
        [0.34, mid_y, 0.62],
        [start_pos[0], start_pos[1], 0.62],
        [goal_pos[0], goal_pos[1], 0.45],
        [goal_pos[0], goal_pos[1], 0.58],
    ]

    for vp in via_positions:
        for seed in (q_start, q_goal):
            q_via = solve_collision_free_ik(client, vp, yaw, seed)
            if q_via is None:
                continue
            if is_segment_free(client, q_start, q_via) and is_segment_free(
                client, q_via, q_goal
            ):
                return [q_via, q_goal]

    # Fallback: deterministic-seed joint-space RRT
    rng = random.Random(42)
    nodes: List[List[float]] = [q_start]
    parents: List[int] = [-1]
    step_size = 0.45

    for _ in range(250):
        if rng.random() < 0.25:
            q_rand = q_goal
        else:
            q_rand = [rng.uniform(lo, hi) for lo, hi in JOINT_LIMITS]

        nearest_idx = min(
            range(len(nodes)), key=lambda i: _joint_dist(nodes[i], q_rand)
        )
        q_near = nodes[nearest_idx]
        dist = _joint_dist(q_near, q_rand)
        if dist < 1e-6:
            continue

        scale = min(1.0, step_size / dist)
        q_new = _clamp_joints(
            [a + scale * (b - a) for a, b in zip(q_near, q_rand)]
        )

        if not is_segment_free(client, q_near, q_new):
            continue

        new_idx = len(nodes)
        nodes.append(q_new)
        parents.append(nearest_idx)

        if is_segment_free(client, q_new, q_goal):
            path: List[List[float]] = [q_goal]
            curr = new_idx
            while curr != 0:
                path.append(nodes[curr])
                curr = parents[curr]
            path.reverse()
            return path

    chk_direct = client.check_collision({"fromJoints": q_start, "toJoints": q_goal})
    print(f"[debug] q_start={q_start} q_goal={q_goal} direct={chk_direct}", flush=True)
    raise RuntimeError(f"Failed to find collision-free path to goal. direct={chk_direct}")


def move_along_path(
    client: AtlasClient, path: List[List[float]], speed_scale: float = 1.0
) -> None:
    """Execute a sequence of collision-free joint waypoints."""
    for q in path:
        res = client.move_joints(q, {"speedScale": speed_scale})
        if not res.get("ok"):
            raise RuntimeError(
                f"moveJoints failed: {res.get('code')} - {res.get('message')}"
            )


def move_linear_safe(
    client: AtlasClient,
    position: List[float],
    yaw: float,
    speed_scale: float = 0.95,
) -> None:
    """Move TCP linearly to target pose."""
    res = client.move_to_pose(
        {"position": position, "yaw": yaw},
        {"mode": "linear", "speedScale": speed_scale},
    )
    if not res.get("ok"):
        raise RuntimeError(
            f"moveToPose(linear) failed: {res.get('code')} - {res.get('message')}"
        )


def grasp_with_recovery(
    client: AtlasClient, obj_id: str, approach_z: float
) -> Tuple[List[float], float]:
    """
    Descend, grasp, and verify object pickup with bounded slip recovery.
    Returns the final (obj_pos, obj_yaw) used for the successful grasp.
    """
    for attempt in range(1, MAX_GRASP_ATTEMPTS + 1):
        obj_pos, obj_yaw = read_filtered_object_pose(client, obj_id)
        grasp_pos = [obj_pos[0], obj_pos[1], obj_pos[2]]
        move_linear_safe(client, grasp_pos, obj_yaw, speed_scale=0.95)

        close_res = client.close_gripper()
        grip = client.inspect_gripper().get("data", {})

        if close_res.get("ok") and grip.get("holdingObjectId") == obj_id:
            return obj_pos, obj_yaw

        print(
            f"[controller] Grasp attempt {attempt} failed "
            f"(code={close_res.get('code')}, holding={grip.get('holdingObjectId')}). Recovering..."
        )
        client.open_gripper()
        retract_pos = [obj_pos[0], obj_pos[1], obj_pos[2] + approach_z]
        move_linear_safe(client, retract_pos, obj_yaw, speed_scale=0.95)

    raise RuntimeError(f"Failed to grasp {obj_id} after {MAX_GRASP_ATTEMPTS} attempts")


def run_mission(client: AtlasClient) -> None:
    env = client.scan_environment()["data"]
    state = client.get_robot_state()["data"]
    current_joints: List[float] = state["joints"]
    current_pos: List[float] = state["endEffectorPose"]["position"]

    objects = env.get("objects", [])
    if not objects:
        raise RuntimeError("No objects found in environment")
    obj_id = objects[0]["id"]

    dest = env["destination"]
    dest_pos: List[float] = dest["position"]
    dest_yaw: float = float(dest.get("yaw", 0.0))

    # 1. Sense object and move to approach above it
    obj_pos, obj_yaw = read_filtered_object_pose(client, obj_id)
    pick_approach = [obj_pos[0], obj_pos[1], obj_pos[2] + APPROACH_OFFSET_Z]

    q_pick_approach = solve_collision_free_ik(
        client, pick_approach, obj_yaw, current_joints
    )
    if q_pick_approach is None:
        raise RuntimeError("Unreachable or colliding pick approach pose")

    path_to_pick = plan_joint_path(
        client, current_joints, q_pick_approach, current_pos, pick_approach, obj_yaw
    )
    move_along_path(client, path_to_pick, speed_scale=1.0)

    # 2. Grasp with slip recovery and lift
    obj_pos, obj_yaw = grasp_with_recovery(client, obj_id, APPROACH_OFFSET_Z)
    lift_pos = [obj_pos[0], obj_pos[1], obj_pos[2] + APPROACH_OFFSET_Z]
    move_linear_safe(client, lift_pos, obj_yaw, speed_scale=0.95)

    # 3. Plan collision-free path to destination approach
    state = client.get_robot_state()["data"]
    current_joints = state["joints"]
    current_pos = state["endEffectorPose"]["position"]

    place_approach = [dest_pos[0], dest_pos[1], dest_pos[2] + APPROACH_OFFSET_Z]
    q_place_approach = solve_collision_free_ik(
        client, place_approach, dest_yaw, current_joints
    )
    if q_place_approach is None:
        raise RuntimeError("Unreachable or colliding place approach pose")

    path_to_place = plan_joint_path(
        client, current_joints, q_place_approach, current_pos, place_approach, dest_yaw
    )
    move_along_path(client, path_to_place, speed_scale=1.0)

    # 4. Place, release, and retract
    place_pos = [dest_pos[0], dest_pos[1], dest_pos[2] + PLACE_CLEARANCE_Z]
    move_linear_safe(client, place_pos, dest_yaw, speed_scale=0.95)

    open_res = client.open_gripper()
    if not open_res.get("ok"):
        raise RuntimeError(
            f"openGripper failed: {open_res.get('code')} - {open_res.get('message')}"
        )

    move_linear_safe(client, place_approach, dest_yaw, speed_scale=0.95)

    status = client.get_mission_status()["data"]
    print(
        f"[controller] Mission complete: success={status.get('success')} "
        f"reason={status.get('reason')}"
    )


if __name__ == "__main__":
    with AtlasClient() as atlas:
        run_mission(atlas)
