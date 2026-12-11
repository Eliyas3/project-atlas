"""
Unified Control Abstraction for Integrated Robotic Welding System (Level 3).

Supports:
- Robot: FANUC R-30iB Plus (EtherNet/IP / KAREL-Socket adapters)
- Welder: Migatronic Sigma with Anybus EtherNet/IP adapter
- Track: PLC-controlled motorized linear track (Modbus TCP / EtherNet/IP)
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional


@dataclass
class CommandResult:
    ok: bool
    device: str
    operation: str
    code: str
    message: str
    data: Dict[str, Any] = field(default_factory=dict)


class RobotAdapter(ABC):
    """Common robot interface accommodating multiple FANUC control methods."""

    @abstractmethod
    def initialize(self) -> CommandResult:
        pass

    @abstractmethod
    def movej(self, joints_deg: List[float], speed_pct: float = 50.0) -> CommandResult:
        pass

    @abstractmethod
    def movel(
        self, pose_mm_deg: List[float], speed_mm_s: float = 100.0
    ) -> CommandResult:
        pass

    @abstractmethod
    def get_status(self) -> CommandResult:
        pass


class WelderAdapter(ABC):
    """Common welder interface for Migatronic Sigma via Anybus EtherNet/IP."""

    @abstractmethod
    def initialize(self) -> CommandResult:
        pass

    @abstractmethod
    def configure_recipe(
        self, program_id: int, current_a: float, wire_feed_m_min: float, gas_l_min: float
    ) -> CommandResult:
        pass

    @abstractmethod
    def arc_on(self) -> CommandResult:
        pass

    @abstractmethod
    def arc_off(self) -> CommandResult:
        pass

    @abstractmethod
    def get_feedback(self) -> CommandResult:
        pass


class TrackPLCAdapter(ABC):
    """Common PLC linear track interface."""

    @abstractmethod
    def initialize(self) -> CommandResult:
        pass

    @abstractmethod
    def move_track(self, position_mm: float, speed_mm_s: float = 200.0) -> CommandResult:
        pass

    @abstractmethod
    def get_position(self) -> CommandResult:
        pass
