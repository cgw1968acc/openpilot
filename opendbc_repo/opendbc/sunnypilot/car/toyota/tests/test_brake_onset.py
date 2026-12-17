# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
from types import SimpleNamespace

import pytest

from opendbc.sunnypilot.car.toyota.brake_onset import BrakeOnsetShaper

DT = 0.03
STOCK = 4.0
KPH = 1 / 3.6


def brake(v_kph, request, t, lead=None, fcw=False, start=0.0):
  """the command after t seconds of a step request, through the shaper"""
  s, cmd, out = BrakeOnsetShaper(DT, STOCK), start, []
  for _ in range(round(t / DT)):
    step = s.winddown_sp(request, cmd, True, fcw, v_kph * KPH, lead)
    cmd = max(request, cmd + step)
    out.append(cmd)
  return out


def test_every_speed_up_to_60_starts_at_0_3_and_builds_to_2_0():
  for v in (5, 20, 40, 60):
    o = brake(v, -2.0, 1.5)
    assert o[round(0.3 / DT) - 1] == pytest.approx(-0.09, abs=0.01)      # 0.3 m/s^3 for the first 0.3 s
    assert o[round(0.9 / DT) - 1] == pytest.approx(-0.78, abs=0.06)      # jerk opened to 2.0 by 0.9 s
    assert min(b - a for a, b in zip(o, o[1:], strict=False)) >= -2.0 * DT - 1e-9   # never faster than 2.0 below 60


def test_highway_onset_from_80():
  o = brake(80, -2.0, 1.0)
  assert o[round(0.1 / DT) - 1] == pytest.approx(-0.09, abs=0.035)       # 1.0 m/s^3 for 0.1 s
  assert o[round(0.4 / DT) - 1] < -0.6                                   # stock 4.0 by 0.4 s
  o70 = brake(70, -2.0, 1.0)
  assert brake(60, -2.0, 1.0)[-1] > o70[-1] > o[-1]                      # 60 .. 80 fades between the two


def test_emergency_and_fcw_are_not_held_back():
  assert brake(40, -3.5, 0.5)[-1] < -1.2                                 # beyond -3.0: 1.0 for 0.1 s, then stock
  assert brake(40, -2.0, 0.3, fcw=True)[-1] == pytest.approx(-4.0 * 0.3, abs=0.13)
  assert brake(40, -2.0, 0.5)[-1] > -0.3                                 # an ordinary request stays soft


def test_lead_braking_hard_uses_the_manual_template():
  lead = SimpleNamespace(status=True, aLeadK=-1.5)
  o = brake(40, -2.0, 0.7, lead=lead)
  assert o[round(0.1 / DT) - 1] == pytest.approx(-0.09, abs=0.035)       # light first touch
  assert o[-1] == pytest.approx(-1.9, abs=0.25)                          # about -2.2 at 0.7 s in the template
  assert brake(40, -2.0, 0.7, lead=SimpleNamespace(status=True, aLeadK=-0.5))[-1] > -0.6


def test_taking_away_gas_is_not_a_brake_onset():
  o = brake(40, -1.0, 0.6, start=0.8)
  assert o[round(0.4 / DT)] <= 0.0 + 1e-9                                # +0.8 gone at 2.0 m/s^3
  low = brake(5, -1.0, 0.25, start=0.8)
  assert low[round(0.2 / DT)] <= 0.0 + 1e-9                              # below 8 km/h at the stock 4.0


def test_long_off_gives_the_stock_limit_and_resets():
  s = BrakeOnsetShaper(DT, STOCK)
  for _ in range(20):
    s.winddown_sp(-2.0, -0.5, True, False, 10., None)
  assert s.winddown_sp(-2.0, 0.0, False, False, 10., None) == pytest.approx(-STOCK * DT) and s.t_onset == 0.0
