# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import numpy as np
import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.accel_profile import ECO, NORMAL, SPORT
from openpilot.sunnypilot.selfdrive.controls.lib.cruise_decel import CruiseDecel, coast_accel

KPH = 1 / 3.6
A_MIN = -0.5                          # the planner's A_CRUISE_MIN on this branch
J_BP, J_V = [0., 10.0, 25., 40.], [1.6, 1.2, 0.8, 0.6]


def cruise_accel(v_cruise, v, a_prev, dt, a_min):  # the planner's get_cruise_accel
  j = np.interp(v, J_BP, J_V)
  return float(np.clip(np.clip(v_cruise - v, a_min, 2.0), a_prev - j * dt, a_prev + j * dt))


def drive(profile, v0, v_set, pitch=0.0, valid=True, t_max=120.0, dt=0.05):
  """closed loop on an ideal car; returns (time to within 0.5 km/h, firmest decel, lowest speed, accel list)"""
  cd, v, a, t_done, acc = CruiseDecel(), v0, 0.0, None, []
  for i in range(int(t_max / dt)):
    vc, a_min = cd.update(valid, profile, v, v_set, A_MIN, A_MIN, pitch)
    a = cruise_accel(vc, v, a, dt, a_min)
    v += a * dt
    acc.append(a)
    if t_done is None and v - v_set < 0.5 * KPH:
      t_done = i * dt
  return t_done, min(acc), v, acc


def test_nothing_without_a_drive_mode_or_when_not_slowing_or_forced():
  cd = CruiseDecel()
  assert cd.update(False, NORMAL, 20., 15., A_MIN, A_MIN, 0.0) == (15., A_MIN)       # no drive-mode reading
  assert cd.update(True, NORMAL, 20., 20., A_MIN, A_MIN, 0.0) == (20., A_MIN)        # holding
  assert cd.update(True, ECO, 20., 25., A_MIN, A_MIN, 0.0) == (25., A_MIN)           # accelerating
  assert cd.update(True, SPORT, 20., 0., -3.5, A_MIN, 0.0) == (0., -3.5)             # forced deceleration: untouched


def test_normal_and_sport_latch_one_constant_decel_by_the_gap():
  cd = CruiseDecel()
  v = 80 * KPH
  assert cd.decel(NORMAL, v, v - 5 * KPH, 0.0) == pytest.approx(-0.50)               # never gentler than -0.50
  assert CruiseDecel().decel(NORMAL, v, v - 10 * KPH, 0.0) == pytest.approx(-0.794, abs=1e-3)
  assert CruiseDecel().decel(NORMAL, v, v - 15 * KPH, 0.0) == pytest.approx(-1.19, abs=1e-2)
  assert CruiseDecel().decel(NORMAL, v, v - 40 * KPH, 0.0) == -1.2                   # tncr1's cruise minimum
  assert CruiseDecel().decel(SPORT, v, v - 5 * KPH, 0.0) == pytest.approx(-0.65)
  assert CruiseDecel().decel(SPORT, v, v - 10 * KPH, 0.0) == pytest.approx(-0.926, abs=1e-3)
  cd = CruiseDecel()                                                                # held while the gap closes ...
  d0 = cd.decel(NORMAL, v, v - 10 * KPH, 0.0)
  assert cd.decel(NORMAL, v - 4 * KPH, v - 10 * KPH, 0.0) == d0
  assert cd.decel(NORMAL, v - 4 * KPH, v - 15 * KPH, 0.0) == pytest.approx(-11 * KPH / 3.5)  # ... another press: relatched


def test_eco_is_by_speed_only_a_different_rate_at_each_speed():
  cd = CruiseDecel()
  for gap in (5, 20, 50):                                                           # however many presses
    assert cd.decel(ECO, 80 * KPH, (80 - gap) * KPH, 0.0) == pytest.approx(-0.30, abs=2e-3)
  for pitch in (0.03, -0.04, None):                                                 # below 95 km/h the slope does not matter (dpcr 2026-11-05)
    assert cd.decel(ECO, 90 * KPH, 60 * KPH, pitch) == pytest.approx(-0.30, abs=2e-3)
    assert cd.decel(ECO, 70 * KPH, 50 * KPH, pitch) == pytest.approx(-0.35, abs=2e-3)
  assert cd.decel(ECO, 60 * KPH, 40 * KPH, 0.0) == pytest.approx(-0.40, abs=2e-3)
  # from 40 km/h down exactly what it was (owner 2026-12-30: "do not touch the present stops below 40")
  assert cd.decel(ECO, 45 * KPH, 20 * KPH, 0.0) == pytest.approx(-0.45, abs=5e-3)
  assert cd.decel(ECO, 40 * KPH, 0.0, 0.0) == pytest.approx(-0.467, abs=2e-3)
  assert cd.decel(ECO, 30 * KPH, 10 * KPH, 0.0) == pytest.approx(-0.50, abs=2e-3)
  assert cd.decel(ECO, 15 * KPH, 0.0, 0.0) == pytest.approx(-0.42, abs=5e-3)                     # eases towards a stop


def test_fast_the_throttle_is_eased_not_lifted_in_every_mode():
  for profile in (ECO, NORMAL, SPORT):
    cd = CruiseDecel()
    assert cd.decel(profile, 110 * KPH, 105 * KPH, 0.0) == pytest.approx(0.5 * coast_accel(0.0))   # -0.15 on the flat
    assert cd.decel(profile, 110 * KPH, 105 * KPH, 0.03) == pytest.approx(0.5 * coast_accel(0.03))  # pitch-aware
    assert cd.decel(profile, 110 * KPH, 105 * KPH, None) == pytest.approx(-0.15)                   # no pitch: the table
  cd = CruiseDecel()
  assert cd.decel(NORMAL, 94 * KPH, 89 * KPH, 0.0) == pytest.approx(-0.50)                         # below 95 km/h as before
  assert -0.50 < CruiseDecel().decel(NORMAL, 97.5 * KPH, 92 * KPH, 0.0) < -0.15                    # blended in between


def test_closed_loop_lands_on_the_set_speed_without_overshoot():
  for profile, v0, vs in ((NORMAL, 80, 75), (NORMAL, 80, 65), (SPORT, 80, 75), (ECO, 80, 75), (ECO, 80, 30), (ECO, 50, 45)):
    t, a_low, v_end, acc = drive(profile, v0 * KPH, vs * KPH)
    assert t is not None and v_end >= vs * KPH - 0.02 and abs(v_end - vs * KPH) < 0.1, (profile, v0, vs)
    assert max(abs(b - a) for a, b in zip(acc, acc[1:], strict=False)) <= 1.2 * 0.05 + 1e-9    # the planner's jerk limit
  assert drive(NORMAL, 80 * KPH, 65 * KPH)[1] == pytest.approx(-1.19, abs=1e-2)
  assert drive(NORMAL, 80 * KPH, 75 * KPH)[1] == pytest.approx(-0.50, abs=1e-2)
  assert drive(ECO, 80 * KPH, 75 * KPH)[1] == pytest.approx(-0.31, abs=2e-2)   # -0.30 at 80 km/h, -0.325 at 75


def test_without_a_drive_mode_the_closed_loop_is_the_stock_one():
  stock = drive(NORMAL, 80 * KPH, 65 * KPH, valid=False)
  assert stock[1] == pytest.approx(-0.5)
