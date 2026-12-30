# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
from types import SimpleNamespace

import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.engage_gas_onset import EngageGasOnset, A, J, T, REACCEL_MIN_V


def cs(v_kph, gas=False):
  return SimpleNamespace(vEgo=v_kph / 3.6, gasPressed=gas)


def engage(g, v_kph, request, n, gas_before=False):
  g.update(0.0, cs(v_kph, gas_before), True, False)               # long control off: not engaged yet
  return [g.update(request, cs(v_kph), False, True) for _ in range(n)]


def test_owner_curve_then_planner():
  out = engage(EngageGasOnset(), 63.0, 1.0, 80)
  at = lambda t: out[round(t / DT_CTRL)]
  assert at(0.0) == pytest.approx(0.0)
  assert at(0.1) == pytest.approx(0.05, abs=0.01) and at(0.2) == pytest.approx(0.2, abs=0.02) and at(0.3) == pytest.approx(0.4, abs=0.02)
  assert at(0.4) == pytest.approx(A[-1] + J * (0.4 - T[-1]), abs=0.03)   # then 2 m/s^3 ...
  assert out[-1] == 1.0                                                 # ... until the planner's request is reached
  assert all(b >= a for a, b in zip(out, out[1:], strict=False))


def test_never_more_than_the_planner_asks():
  out = engage(EngageGasOnset(), 63.0, 0.22, 60)   # dpcr route e4: +0.22 on the first engaged frame
  assert out[0] == pytest.approx(0.0) and max(out) == 0.22
  assert out[round(0.1 / DT_CTRL)] <= 0.06
  g = EngageGasOnset()
  engage(g, 63.0, 0.22, 60)
  assert g.update(1.5, cs(63.0), False, True) == 1.5   # done: a later request is not capped again


def test_not_below_30_or_after_gas_override_or_braking():
  assert engage(EngageGasOnset(), 25.0, 1.0, 5) == [1.0] * 5                    # below 30 km/h
  assert engage(EngageGasOnset(), 63.0, 1.0, 5, gas_before=True) == [1.0] * 5   # the release of a gas override
  g = EngageGasOnset()
  assert engage(g, 63.0, -0.8, 5) == [-0.8] * 5                                 # an engagement that starts with a brake
  assert g.update(1.0, cs(63.0), False, True) == pytest.approx(0.0)             # the acceleration after it starts on the curve (re-acceleration)
  g = EngageGasOnset()
  g.update(0.0, cs(63.0), True, False)
  assert g.update(1.0, cs(63.0), False, False) == 1.0                           # not in the pid state (stopping)


def running(g, v_kph, request, n, gas=False):
  return [g.update(request, cs(v_kph, gas), False, True) for _ in range(n)]


def test_reacceleration_while_moving_gets_the_same_curve():
  g = EngageGasOnset()
  engage(g, 50.0, -0.5, 20)                                   # engaged, braking behind a lead
  out = running(g, 45.0, 0.9, 80)                             # the lead pulls away: +0.9 asked at once
  at = lambda t: out[round(t / DT_CTRL)]
  assert at(0.0) == pytest.approx(0.0) and at(0.1) == pytest.approx(0.05, abs=0.01)
  assert at(0.2) == pytest.approx(0.2, abs=0.02) and at(0.3) == pytest.approx(0.4, abs=0.02)
  assert out[-1] == 0.9 and all(b >= a for a, b in zip(out, out[1:], strict=False))
  assert running(g, 45.0, 1.2, 3) == [1.2] * 3                # already accelerating: a larger request is not capped


def test_a_start_from_standstill_is_never_capped():
  for v in (0.0, 3.0, REACCEL_MIN_V - 0.5):
    g = EngageGasOnset()
    engage(g, v, -0.5, 20)
    assert running(g, v, 0.9, 5) == [0.9] * 5


def test_not_after_the_drivers_own_gas():
  g = EngageGasOnset()
  engage(g, 50.0, -0.2, 20)
  running(g, 50.0, 0.0, 30, gas=True)                         # the driver accelerates himself
  assert running(g, 52.0, 0.8, 5) == [0.8] * 5                # gas released: the system carries on, no dip


def test_a_raised_set_speed_while_holding_speed_starts_on_the_same_curve():
  # owner 2026-12-30, route 000000bc 20:52:39: 70 -> 75 at 63 km/h, the request went +0.02 -> +0.11 -> +0.20 in 0.2 s
  g = EngageGasOnset()
  engage(g, 63.0, 0.0, 5)
  for a in (0.02, -0.01, 0.02, 0.03, 0.02) * 20:                       # holding speed: the ripple passes (a zero crossing starts at 0 for one cycle, as before)
    assert min(a, 0.0) <= g.update(a, cs(63.0), False, True) <= max(a, 0.0)
  for _ in range(30):                                                  # settled a little above zero
    g.update(0.02, cs(63.0), False, True)
  out = [g.update(0.30, cs(63.0), False, True) for _ in range(60)]     # the set speed is raised
  at = lambda t: out[round(t / DT_CTRL)]
  assert at(0.0) == pytest.approx(0.02) and at(0.1) == pytest.approx(0.07, abs=0.01) and at(0.2) == pytest.approx(0.22, abs=0.02)   # the curve on top of what was asked
  assert out[-1] == 0.30 and all(b >= a for a, b in zip(out, out[1:], strict=False))
  assert g.update(0.8, cs(63.0), False, True) == 0.8                   # already accelerating: not capped again
