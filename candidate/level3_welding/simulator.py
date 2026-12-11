"""
Simulated Hardware & Device Adapters for Level 3 Robotic Welding System.
Simulates:
1. FANUC R-30iB Plus (two interchangeable adapters: EtherNet/IP Explicit & KAREL Socket)
2. Migatronic Sigma + Anybus EtherNet/IP
3. PLC-controlled linear track
"""

from __future__ import annotations

import time
from typing import Any, Dict, List

from abstraction import CommandResult, RobotAdapter, TrackPLCAdapter, WelderAdapter


class WorkcellHardwareState:
    """Shared physical workcell state with safety interlocks."""

    def __init__(self) -> None:
        self.track_pos_mm: float = 0.0
        self.track_moving: bool = False
        self.robot_joints_deg: List[float] = [0.0, 0.0, 0.0, 0.0, -90.0, 0.0]
        self.robot_pose_mm_deg: List[float] = [600.0, 0.0, 500.0, 180.0, 0.0, 0.0]
        self.robot_moving: bool = False
        self.arc_active: bool = False
        self.recipe: Dict[str, Any] = {}
        self.inject_arc_fault: bool = False
        self.trace_log: List[Dict[str, Any]] = []

    def record(self, device: str, op: str, raw_cmd: str, result: CommandResult) -> None:
        self.trace_log.append(
            {
                "ts": round(time.time(), 3),
                "device": device,
                "op": op,
                "raw_cmd": raw_cmd,
                "ok": result.ok,
                "code": result.code,
                "msg": result.message,
            }
        )


class FanucR30iBEIPAdapter(RobotAdapter):
    """Adapter 1: FANUC R-30iB Plus via EtherNet/IP Explicit Messaging (CIP)."""

    def __init__(self, hw: WorkcellHardwareState) -> None:
        self.hw = hw
        self.initialized = False

    def initialize(self) -> CommandResult:
        self.initialized = True
        res = CommandResult(
            True,
            "FANUC_R30iB_EIP",
            "initialize",
            "OK",
            "R-30iB Plus EtherNet/IP CIP session established (Servo ON).",
            {"joints_deg": self.hw.robot_joints_deg},
        )
        self.hw.record("FANUC_EIP", "initialize", "CIP_OPEN(192.168.1.10:44818)", res)
        return res

    def movej(self, joints_deg: List[float], speed_pct: float = 50.0) -> CommandResult:
        if self.hw.track_moving:
            res = CommandResult(
                False,
                "FANUC_R30iB_EIP",
                "movej",
                "INTERLOCK_TRACK_MOVING",
                "Safety interlock: cannot move robot while PLC track is in motion.",
            )
            self.hw.record("FANUC_EIP", "movej", "INTERLOCK_BLOCK", res)
            return res
        self.hw.robot_joints_deg = list(joints_deg)
        res = CommandResult(
            True,
            "FANUC_R30iB_EIP",
            "movej",
            "OK",
            f"Joint move complete at {speed_pct:.1f}% speed.",
            {"joints_deg": self.hw.robot_joints_deg},
        )
        self.hw.record(
            "FANUC_EIP",
            "movej",
            f"CIP_WRITE_PR[1]={joints_deg}; J_MOVE({speed_pct}%)",
            res,
        )
        return res

    def movel(
        self, pose_mm_deg: List[float], speed_mm_s: float = 100.0
    ) -> CommandResult:
        if self.hw.track_moving:
            res = CommandResult(
                False,
                "FANUC_R30iB_EIP",
                "movel",
                "INTERLOCK_TRACK_MOVING",
                "Safety interlock: cannot move robot while PLC track is in motion.",
            )
            self.hw.record("FANUC_EIP", "movel", "INTERLOCK_BLOCK", res)
            return res
        self.hw.robot_pose_mm_deg = list(pose_mm_deg)
        res = CommandResult(
            True,
            "FANUC_R30iB_EIP",
            "movel",
            "OK",
            f"Linear move to {pose_mm_deg} at {speed_mm_s:.1f} mm/s.",
            {"pose_mm_deg": self.hw.robot_pose_mm_deg},
        )
        self.hw.record(
            "FANUC_EIP",
            "movel",
            f"CIP_WRITE_PR[2]={pose_mm_deg}; L_MOVE({speed_mm_s}mm/s)",
            res,
        )
        return res

    def get_status(self) -> CommandResult:
        return CommandResult(
            True,
            "FANUC_R30iB_EIP",
            "get_status",
            "OK",
            "Robot ready.",
            {
                "joints_deg": self.hw.robot_joints_deg,
                "pose_mm_deg": self.hw.robot_pose_mm_deg,
            },
        )


class FanucR30iBKarelAdapter(RobotAdapter):
    """Adapter 2: FANUC R-30iB Plus via KAREL TCP/IP Socket Messaging."""

    def __init__(self, hw: WorkcellHardwareState) -> None:
        self.hw = hw

    def initialize(self) -> CommandResult:
        res = CommandResult(
            True,
            "FANUC_R30iB_KAREL",
            "initialize",
            "OK",
            "KAREL TCP socket connected on port 59002.",
        )
        self.hw.record("FANUC_KAREL", "initialize", "TCP_CONNECT(192.168.1.10:59002)", res)
        return res

    def movej(self, joints_deg: List[float], speed_pct: float = 50.0) -> CommandResult:
        self.hw.robot_joints_deg = list(joints_deg)
        res = CommandResult(
            True,
            "FANUC_R30iB_KAREL",
            "movej",
            "OK",
            f"KAREL MOVEJ complete ({speed_pct:.1f}%).",
            {"joints_deg": self.hw.robot_joints_deg},
        )
        self.hw.record("FANUC_KAREL", "movej", f"SEND 'MOVEJ {joints_deg} {speed_pct}'", res)
        return res

    def movel(
        self, pose_mm_deg: List[float], speed_mm_s: float = 100.0
    ) -> CommandResult:
        self.hw.robot_pose_mm_deg = list(pose_mm_deg)
        res = CommandResult(
            True,
            "FANUC_R30iB_KAREL",
            "movel",
            "OK",
            f"KAREL MOVEL complete ({speed_mm_s:.1f} mm/s).",
            {"pose_mm_deg": self.hw.robot_pose_mm_deg},
        )
        self.hw.record(
            "FANUC_KAREL", "movel", f"SEND 'MOVEL {pose_mm_deg} {speed_mm_s}'", res
        )
        return res

    def get_status(self) -> CommandResult:
        return CommandResult(
            True,
            "FANUC_R30iB_KAREL",
            "get_status",
            "OK",
            "KAREL ready.",
            {"pose_mm_deg": self.hw.robot_pose_mm_deg},
        )


class MigatronicAnybusAdapter(WelderAdapter):
    """Migatronic Sigma welder controlled via Anybus EtherNet/IP Adapter."""

    def __init__(self, hw: WorkcellHardwareState) -> None:
        self.hw = hw

    def initialize(self) -> CommandResult:
        res = CommandResult(
            True,
            "MIGATRONIC_ANYBUS",
            "initialize",
            "OK",
            "Anybus EtherNet/IP I/O assembly mapped (192.168.1.20).",
        )
        self.hw.record("WELDER", "initialize", "EIP_IO_OPEN(192.168.1.20)", res)
        return res

    def configure_recipe(
        self, program_id: int, current_a: float, wire_feed_m_min: float, gas_l_min: float
    ) -> CommandResult:
        self.hw.recipe = {
            "program_id": program_id,
            "current_a": current_a,
            "wire_feed_m_min": wire_feed_m_min,
            "gas_l_min": gas_l_min,
        }
        res = CommandResult(
            True,
            "MIGATRONIC_ANYBUS",
            "configure_recipe",
            "OK",
            f"Recipe #{program_id} loaded ({current_a}A, {wire_feed_m_min} m/min).",
            self.hw.recipe,
        )
        self.hw.record(
            "WELDER",
            "configure_recipe",
            f"ANYBUS_OUT_ASM[0..3]=({program_id},{current_a},{wire_feed_m_min},{gas_l_min})",
            res,
        )
        return res

    def arc_on(self) -> CommandResult:
        if self.hw.inject_arc_fault:
            self.hw.arc_active = False
            res = CommandResult(
                False,
                "MIGATRONIC_ANYBUS",
                "arc_on",
                "ARC_IGNITION_FAULT",
                "No arc-detect feedback within 500 ms (simulated fault).",
            )
            self.hw.record("WELDER", "arc_on", "ANYBUS_OUT_BIT0=1 -> TIMEOUT", res)
            return res
        self.hw.arc_active = True
        res = CommandResult(
            True,
            "MIGATRONIC_ANYBUS",
            "arc_on",
            "OK",
            "Arc ignited; arc-detect=TRUE.",
            {"current_a": self.hw.recipe.get("current_a", 180.0), "voltage_v": 22.4},
        )
        self.hw.record("WELDER", "arc_on", "ANYBUS_OUT_BIT0=1 -> IN_BIT0(ARC_DETECT)=1", res)
        return res

    def arc_off(self) -> CommandResult:
        self.hw.arc_active = False
        res = CommandResult(
            True,
            "MIGATRONIC_ANYBUS",
            "arc_off",
            "OK",
            "Arc extinguished; post-flow complete.",
        )
        self.hw.record("WELDER", "arc_off", "ANYBUS_OUT_BIT0=0", res)
        return res

    def get_feedback(self) -> CommandResult:
        return CommandResult(
            True,
            "MIGATRONIC_ANYBUS",
            "get_feedback",
            "OK",
            "Welder feedback read.",
            {
                "arc_active": self.hw.arc_active,
                "current_a": self.hw.recipe.get("current_a", 0.0) if self.hw.arc_active else 0.0,
                "voltage_v": 22.4 if self.hw.arc_active else 0.0,
            },
        )


class PlcTrackAdapter(TrackPLCAdapter):
    """PLC-controlled motorized linear track via Modbus TCP."""

    def __init__(self, hw: WorkcellHardwareState) -> None:
        self.hw = hw

    def initialize(self) -> CommandResult:
        res = CommandResult(
            True,
            "PLC_TRACK",
            "initialize",
            "OK",
            "Track PLC Modbus TCP connected (192.168.1.30:502); homed at 0.0 mm.",
        )
        self.hw.record("PLC_TRACK", "initialize", "MODBUS_CONNECT(192.168.1.30:502)", res)
        return res

    def move_track(self, position_mm: float, speed_mm_s: float = 200.0) -> CommandResult:
        if self.hw.arc_active:
            res = CommandResult(
                False,
                "PLC_TRACK",
                "move_track",
                "INTERLOCK_ARC_ACTIVE",
                "Safety interlock: cannot move track while welding arc is active.",
            )
            self.hw.record("PLC_TRACK", "move_track", "INTERLOCK_BLOCK", res)
            return res
        self.hw.track_pos_mm = float(position_mm)
        res = CommandResult(
            True,
            "PLC_TRACK",
            "move_track",
            "OK",
            f"Track arrived at {position_mm:.1f} mm (in-position=TRUE).",
            {"position_mm": self.hw.track_pos_mm},
        )
        self.hw.record(
            "PLC_TRACK",
            "move_track",
            f"MB_WRITE_HR[100]={position_mm}; COIL[0]=1 -> IN_POS=1",
            res,
        )
        return res

    def get_position(self) -> CommandResult:
        return CommandResult(
            True,
            "PLC_TRACK",
            "get_position",
            "OK",
            "Track position read.",
            {"position_mm": self.hw.track_pos_mm},
        )
