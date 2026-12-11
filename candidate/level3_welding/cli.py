"""
Raspberry Pi Unified CLI for Integrated Robotic Welding System (Level 3).

Usage:
  python candidate/level3_welding/cli.py run-cycle [--adapter eip|karel]
  python candidate/level3_welding/cli.py fault-demo [--adapter eip|karel]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from abstraction import RobotAdapter, TrackPLCAdapter, WelderAdapter  # noqa: E402
from simulator import (  # noqa: E402
    FanucR30iBEIPAdapter,
    FanucR30iBKarelAdapter,
    MigatronicAnybusAdapter,
    PlcTrackAdapter,
    WorkcellHardwareState,
)


def weld(
    robot: RobotAdapter,
    welder: WelderAdapter,
    seam_end_pose: list[float],
    speed_mm_s: float = 12.0,
) -> bool:
    """Coordinate arc ignition, linear seam motion, feedback, and arc-off."""
    res_on = welder.arc_on()
    if not res_on.ok:
        print(f"  [FAULT] {res_on.code}: {res_on.message}")
        welder.arc_off()
        return False

    fb = welder.get_feedback()
    print(f"  [FEEDBACK] arc_active={fb.data['arc_active']} I={fb.data['current_a']}A V={fb.data['voltage_v']}V")

    res_move = robot.movel(seam_end_pose, speed_mm_s=speed_mm_s)
    if not res_move.ok:
        print(f"  [FAULT] {res_move.code}: {res_move.message}")
        welder.arc_off()
        return False

    res_off = welder.arc_off()
    fb_end = welder.get_feedback()
    print(f"  [COMPLETE] {res_off.message} | arc_active={fb_end.data['arc_active']}")
    return True


def run_welding_cycle(
    hw: WorkcellHardwareState,
    robot: RobotAdapter,
    welder: WelderAdapter,
    track: TrackPLCAdapter,
    inject_fault: bool = False,
) -> int:
    hw.inject_arc_fault = inject_fault

    print("\n=== 1. Initialize Devices ===")
    for dev in (track, robot, welder):
        r = dev.initialize()
        print(f"  [{r.device}] {r.message}")

    print("\n=== 2. Position Track at Station A (1200.0 mm) & Verify ===")
    r_trk = track.move_track(1200.0, speed_mm_s=250.0)
    print(f"  [{r_trk.device}] {r_trk.message}")
    pos = track.get_position().data["position_mm"]
    print(f"  [VERIFY] Track position = {pos:.1f} mm")

    print("\n=== 3. Approach Seam with Robot (movej -> movel) ===")
    print(f"  [ROBOT] {robot.movej([15.0, -25.0, 35.0, 0.0, -80.0, 0.0], speed_pct=60.0).message}")
    print(f"  [ROBOT] {robot.movel([720.0, -100.0, 220.0, 180.0, 0.0, 0.0], speed_mm_s=150.0).message}")

    print("\n=== 4. Configure Welding Recipe ===")
    r_rec = welder.configure_recipe(program_id=12, current_a=185.0, wire_feed_m_min=7.5, gas_l_min=16.0)
    print(f"  [{r_rec.device}] {r_rec.message}")

    print("\n=== 5. Execute Coordinated Linear Seam Weld ===")
    ok = weld(robot, welder, seam_end_pose=[720.0, 150.0, 220.0, 180.0, 0.0, 0.0], speed_mm_s=12.0)

    print("\n=== 6. Retract Arm & Move Track to Station B (2400.0 mm) ===")
    print(f"  [ROBOT] {robot.movel([720.0, 150.0, 380.0, 180.0, 0.0, 0.0], speed_mm_s=200.0).message}")
    print(f"  [ROBOT] {robot.movej([0.0, 0.0, 0.0, 0.0, -90.0, 0.0], speed_pct=70.0).message}")
    r_trk_b = track.move_track(2400.0, speed_mm_s=250.0)
    print(f"  [{r_trk_b.device}] {r_trk_b.message}")

    print("\n=== Command-to-Device-to-Feedback Trace ===")
    for entry in hw.trace_log:
        status = "OK" if entry["ok"] else f"ERR:{entry['code']}"
        print(f"  [{entry['device']}] {entry['op']} -> {entry['raw_cmd']} [{status}]")

    return 0 if ok else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="Level 3 Robotic Welding Workcell CLI")
    parser.add_argument("command", choices=["run-cycle", "fault-demo"], help="Operation to run")
    parser.add_argument("--adapter", choices=["eip", "karel"], default="eip", help="FANUC adapter")
    args = parser.parse_args()

    hw = WorkcellHardwareState()
    robot: RobotAdapter = (
        FanucR30iBEIPAdapter(hw) if args.adapter == "eip" else FanucR30iBKarelAdapter(hw)
    )
    welder = MigatronicAnybusAdapter(hw)
    track = PlcTrackAdapter(hw)

    return run_welding_cycle(hw, robot, welder, track, inject_fault=(args.command == "fault-demo"))


if __name__ == "__main__":
    raise SystemExit(main())
