"""Stopping-distance budget for the protective-field design.

    d_stop = v * t_react + v^2 / (2 a) + margin

t_react = sensor response + PLC cycles + brake actuator latency + brake
pressure build-up. The sensor response is the slower of the scanners and the
safety radars, because the far part of the front and rear fields is watched by
the radars only (kauha.safety.coverage). The radar value is a procurement
requirement until a device is chosen: backup radars on trucks lost 0.25-0.67 m
more range in a reversing test than their 0.5 s data-sheet response predicted
(Choe et al. 2014, ITcon 19:1-19), so the response must be measured on the
machine, and ``radar_speed_cap`` shows what a slower radar costs.

The protective field must be at least d_stop long at the
top speed of its speed band. The longest field is 4 m, measured from the
machine contour. That length, not the drivetrain, caps the autonomous speed,
and the cap falls further on a low-friction winter surface. Which sensors are
rated to watch a field that far from their mounting is checked separately in
kauha.safety.coverage.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class StopBudget:
    scanner_response_s: float = 0.10
    radar_response_s: float = 0.10        # requirement on the safety radar (not yet confirmed)
    plc_cycle_s: float = 0.025
    plc_cycles: int = 2
    actuator_latency_s: float = 0.12
    brake_buildup_s: float = 0.20
    decel_m_s2: float = 2.5
    margin_m: float = 0.5

    @property
    def reaction_s(self) -> float:
        return (max(self.scanner_response_s, self.radar_response_s) + self.plc_cycle_s * self.plc_cycles
                + self.actuator_latency_s + self.brake_buildup_s)

    def winter(self, decel_m_s2: float = 1.5) -> "StopBudget":
        return replace(self, decel_m_s2=decel_m_s2)


def stopping_distance(v: float, b: StopBudget) -> float:
    v = abs(v)
    return v * b.reaction_s + v * v / (2 * b.decel_m_s2) + b.margin_m


def max_speed_for_field(length_m: float, b: StopBudget) -> float:
    """Largest speed whose stopping distance fits in a field of given length."""
    room = length_m - b.margin_m
    if room <= 0:
        return 0.0
    a2 = 1.0 / (2 * b.decel_m_s2)
    t = b.reaction_s
    return (-t + math.sqrt(t * t + 4 * a2 * room)) / (2 * a2)


def radar_speed_cap(b: StopBudget, radar_response_s: float, field_length_m: float = 4.0,
                    extra_margin_m: float = 0.0, overspeed_tol: float = 0.2) -> float:
    """Autonomous speed limit the longest field allows when the radar responds in ``radar_response_s``
    (field length minus the PLC's overspeed tolerance, as the PLC limits are set). ``extra_margin_m``
    adds unexplained range loss measured in reversing tests."""
    bb = replace(b, radar_response_s=radar_response_s, margin_m=b.margin_m + extra_margin_m)
    return max(0.0, max_speed_for_field(field_length_m, bb) - overspeed_tol)
