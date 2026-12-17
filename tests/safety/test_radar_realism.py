"""Radar near field, low objects, lost frames and response time (kauha/safety/coverage.py,
kauha/sim/sensors.py, kauha/safety/stopping.py)."""
from __future__ import annotations

import math

import numpy as np
import pytest

import kauha.safety.coverage as cov
from kauha.safety.fields import build_field_sets
from kauha.safety.stopping import StopBudget, radar_speed_cap
from kauha.sim.sensors import Gnss, SafetyScanners

POSES = {"front": (0.0, 0.0, 0.0), "rear": (-3.2, 0.0, math.pi)}


def _layout(min_range: float) -> tuple:
    return tuple(type(s)(**{**s.__dict__, "min_range": min_range}) if s.kind == "radar" else s
                 for s in cov.LAYOUT)


def _fast_forward(sets):
    return sets[max(k for k, v in sets.items() if v.name.startswith("fwd") and v.name.endswith("_S"))]


@pytest.mark.req("SR-04")
def test_radar_is_not_credited_in_its_near_field():
    radar = next(s for s in cov.LAYOUT if s.name == "front_radar_centre")
    assert not radar.covers(radar.x + 0.3, 0.0)
    assert radar.covers(radar.x + 6.0, 0.0)


@pytest.mark.req("SR-04")
def test_scanners_cover_a_three_metre_radar_blind_band():
    """A haul-truck radar set to ignore its own tyres missed people within about 3 m (Ruff 2006)."""
    for b in (StopBudget(), StopBudget().winter()):
        assert cov.uncovered(build_field_sets(b), _layout(3.0)) == []


def test_low_rear_radars_see_a_lying_person_in_reversing_fields():
    sets = build_field_sets(StopBudget())
    low = cov.lying_person_coverage(sets)
    high = cov.lying_person_coverage(sets, heights={"front": 0.8, "rear": 0.8})
    assert min(v for k, v in low.items() if k.startswith("fwd_")) > 0.99
    assert min(v for k, v in low.items() if k.startswith("rev_")) > 0.5
    assert high["rev_0.5_S:rear"] == 0.0           # at 0.8 m the beam passes over a lying person
    assert cov.radar_lying_range(0.8) == pytest.approx(2.84, abs=0.01)


@pytest.mark.req("SR-04")
def test_low_object_only_the_radar_sees_stops_the_machine():
    """A rock or berm below the scan plane, 7 m ahead: outside the scanners' rated range and
    under their plane, inside the radars' beam. It is a false stop the twin must produce."""
    fs = _fast_forward(build_field_sets(StopBudget()))
    rock = np.array([[7.0, 0.0, 0.3]])

    def front_stop(clutter, p_miss=0.0, scans=2):
        sc = SafetyScanners(np.random.default_rng(0), radar_p_miss=p_miss)
        res = [sc.scan(POSES, fs, np.zeros((0, 4)), np.zeros((0, 3)), radar_clutter=clutter) for _ in range(scans)]
        return res[-1].front_prot, sc

    assert front_stop(rock)[0]
    assert not front_stop(np.zeros((0, 3)))[0]


@pytest.mark.req("SR-04")
def test_lost_radar_frames_hold_the_last_frame_and_fail_safe():
    """A lost frame must not read as "nothing there" (two-walker search, contacts at 6-10 % loss)."""
    fs = _fast_forward(build_field_sets(StopBudget()))
    rock = np.array([[7.0, 0.0, 0.3]])
    sc = SafetyScanners(np.random.default_rng(0))
    sc.scan(POSES, fs, np.zeros((0, 4)), np.zeros((0, 3)), radar_clutter=rock)
    sc.radar_p_miss = 1.0                                 # from now on every radar frame is lost
    held = sc.scan(POSES, fs, np.zeros((0, 4)), np.zeros((0, 3)), radar_clutter=rock)
    assert held.front_prot                                # the object stays seen through the lost frame
    empty = SafetyScanners(np.random.default_rng(0), radar_p_miss=1.0)
    res = [empty.scan(POSES, fs, np.zeros((0, 4)), np.zeros((0, 3))) for _ in range(4)]
    assert not res[1].front_prot and res[-1].front_prot   # three lost frames in a row: unit fault, stop
    assert empty.radar_faults > 0


def test_gnss_delay_returns_the_old_fix():
    g = Gnss(np.random.default_rng(0), sigma_rtk=0.0, delay_steps=2)
    reads = [g.read(float(x), 0.0, 0.0, False) for x in range(4)]
    assert reads[0] is None and reads[1] is None
    assert reads[2].x == pytest.approx(0.0) and reads[3].x == pytest.approx(1.0)


def test_a_slower_radar_lowers_the_speed_limit():
    b = StopBudget()
    assert b.reaction_s == pytest.approx(0.47)
    assert radar_speed_cap(b, 0.10) == pytest.approx(2.97, abs=0.01)
    assert radar_speed_cap(b, 0.5) < 2.4
    assert radar_speed_cap(b, 0.5, extra_margin_m=0.67) < radar_speed_cap(b, 0.5)
