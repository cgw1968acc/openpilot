# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib import stop_line as sl

DT = 0.05
KPH = 1 / 3.6


FRAME = iter(range(1, 1 << 30))


def model(stop_x=None, end=None):
  """a model frame that plans to stop stop_x ahead (None: no stop planned, the plan ends `end` ahead)"""
  if stop_x is None:
    px, vx = [0.0, end / 2, end], [5.0, 5.0, 5.0]
  else:
    px, vx = [0.0, stop_x / 2, stop_x, stop_x if end is None else end], [5.0, 2.0, 0.0, 0.0]
  return SimpleNamespace(frameId=next(FRAME), position=SimpleNamespace(x=px), velocity=SimpleNamespace(x=vx))


def approach(s, v, d, a_model, n=40, gap=None, gas=False):
  """the car at speed v with the model's stop point d ahead, held there for n cycles (the car does not move)"""
  out = None
  for _ in range(n):
    s.odo -= v * DT
    out = s.update(a_model, False, v, model(d), gas, gap)
  return out


def test_nothing_without_a_planned_stop_on_the_gas_or_with_a_lead():
  s = sl.StopLine(DT)
  for _ in range(100):
    assert s.update(-0.4, False, 8.0, model(None, end=60.0), False, None) == (-0.4, False)   # the model drives on
  assert approach(s, 20 * KPH, 15.0, -1.0, gas=True) == (-1.0, False)
  assert approach(sl.StopLine(DT), 20 * KPH, 15.0, -1.0, gap=12.0) == (-1.0, False)          # stopping behind a lead
  assert approach(sl.StopLine(DT), 20 * KPH, 15.0, -1.0, gap=15.0 + sl.LEAD_FAR - 0.5) == (-1.0, False)
  assert approach(sl.StopLine(DT), 20 * KPH, 15.0, -1.0, gap=15.0 + sl.LEAD_FAR + 5.0)[0] < -1.0   # a lead far beyond
  assert s.update(-1.0, False, 8.0, None, False, None) == (-1.0, False)


def test_the_stop_is_aimed_two_metres_before_the_models_point():
  v, d = 20 * KPH, 15.0
  a_model = -v ** 2 / (2 * d)                                 # the model's own constant deceleration to its point
  a, ss = approach(sl.StopLine(DT), v, d, a_model, n=100)
  need = -v ** 2 / (2 * (d - sl.LINE_MARGIN))
  assert a == pytest.approx(need) and a < a_model and ss is False
  a, _ = approach(sl.StopLine(DT), 45 * KPH, 60.0, -1.3, n=100)   # above 40 kph the model's point is not trusted yet
  assert a == -1.3
  half, _ = approach(sl.StopLine(DT), 35 * KPH, 40.0, -1.2, n=100)
  v = 35 * KPH
  assert half == pytest.approx(min(-1.2, -v ** 2 / (2 * (40.0 - sl.LINE_MARGIN / 2))))


def test_it_moves_at_its_rate_is_bounded_and_never_raises_the_models_request():
  s = sl.StopLine(DT)
  prev = -0.5
  for _ in range(60):
    s.odo -= 20 * KPH * DT
    a, _ = s.update(-0.5, False, 20 * KPH, model(3.0), False, None)   # far too close for the margin
    assert 0.0 <= prev - a <= sl.RATE * DT + 1e-9
    prev = a
  assert a == pytest.approx(-0.5 - sl.EXTRA_MAX)                      # bounded
  hard, _ = approach(sl.StopLine(DT), 20 * KPH, 15.0, -3.0, n=100)    # the model already brakes harder
  assert hard == -3.0
  for _ in range(100):                                                # the stop is no longer planned: eased back
    b, _ = s.update(-0.5, False, 20 * KPH, model(None, end=50.0), False, None)
    assert 0.0 <= b - a <= sl.RATE * DT + 1e-9 or b == -0.5
    a = b
  assert a == -0.5


def test_the_stop_point_is_a_median_and_frozen_close_in():
  s = sl.StopLine(DT)
  for x in (30.0, 30.2, 29.8, 45.0, 30.1, 30.0, 29.9, 30.0, 30.1, 30.0):   # one wild frame
    s.update(-1.0, False, 0.0, model(x), False, None)
  assert s.stop_pos == pytest.approx(30.0, abs=0.11)
  s = sl.StopLine(DT)
  approach(s, 10 * KPH, 6.0, -0.5, n=20)
  frozen = s.stop_pos
  for _ in range(40):                                                 # close in the model re-plans towards the car
    s.update(-0.5, False, 10 * KPH, model(2.0), False, None)
  assert s.stop_pos == frozen
  for _ in range(sl.LOST_N):
    s.update(-0.5, False, 10 * KPH, model(None, end=40.0), False, None)
  assert s.stop_pos is None                                           # dropped after a second without a planned stop


def test_standing_at_the_aim_it_does_not_roll_on_and_leaves_at_once_when_the_model_goes():
  s = sl.StopLine(DT)
  approach(s, 10 * KPH, 6.0, -0.8, n=20)
  s.odo = s.stop_pos - 2.0                                            # standing 2 m before the model's point
  for _ in range(100):                                                # the model would roll on to its point
    assert s.update(0.3, False, 0.0, model(2.0, end=2.0), False, None) == (sl.HOLD_A, True)
  assert s.update(-0.6, True, 0.0, model(2.0, end=2.0), False, None) == (-0.6, True)
  assert s.update(0.3, False, 0.0, model(2.0, end=2.0), False, 4.0) == (0.3, False)   # a lead in front: its logic
  assert s.update(0.8, False, 0.0, model(None, end=40.0), False, None) == (0.8, False)  # green: gone in the same cycle
  assert s.stop_pos is None
  assert s.update(0.8, False, 1.0, model(None, end=40.0), False, None) == (0.8, False)


def test_close_to_the_stop_the_request_is_not_lowered_any_further():
  s = sl.StopLine(DT)
  for _ in range(round(0.4 / DT)):                                     # 0.4 s at 20 kph: some of it is on
    s.odo -= 20 * KPH * DT
    s.update(-0.5, False, 20 * KPH, model(3.0), False, None)
  on = s.extra
  assert -0.45 < on < -0.35
  for _ in range(round(2.0 / DT)):                                     # below 12 kph and still too close: it stays
    s.odo -= 10 * KPH * DT
    a, _ = s.update(-0.5, False, 10 * KPH, model(3.0), False, None)
  assert s.extra == on and a == pytest.approx(-0.5 + on)
  s.odo -= 13.5 * KPH * DT                                             # 12 - 15 kph: at half the rate
  s.update(-0.5, False, 13.5 * KPH, model(3.0), False, None)
  assert on - s.extra == pytest.approx(0.5 * sl.RATE * DT)
  s2 = sl.StopLine(DT)
  for _ in range(100):                                                 # never on above 15 kph: nothing is added at 10
    s2.odo -= 10 * KPH * DT
    a, _ = s2.update(-0.5, False, 10 * KPH, model(3.0), False, None)
  assert a == -0.5
  s.odo = s.stop_pos - 30.0                                            # room again: it still eases at the full rate
  b, _ = s.update(-0.5, False, 10 * KPH, model(30.0), False, None)
  assert b - (-0.5 + s.extra) == 0 and s.extra > on



def test_arriving_at_the_aim_still_rolling_it_stops_there():
  # owner 2026-12-30 20:59: down to 1.1 kph at the aim, then let go and rolled on at 2 kph for two seconds
  s = sl.StopLine(DT)
  approach(s, 10 * KPH, 9.0, -0.6, n=20)                       # the point is learned from farther out
  v = 2.0 * KPH
  s.odo = s.stop_pos - sl.LINE_MARGIN - 0.3                    # 0.3 m before the aim, still rolling
  a, ss = s.update(-0.05, False, v, model(2.3), False, None)
  assert ss is True and a <= sl.HOLD_A
  s.odo = s.stop_pos - sl.LINE_MARGIN - 1.5                    # still 1.5 m to go: not yet
  assert s.update(-0.05, False, v, model(3.5), False, None)[1] is False
  s.odo = s.stop_pos - sl.LINE_MARGIN - 0.3
  assert s.update(-0.05, False, 5.0 * KPH, model(2.3), False, None)[1] is False     # too fast to be arriving
  assert s.update(0.3, False, v, model(None, end=40.0), False, None)[1] is False    # the model drives on (green)


def test_a_firm_model_brake_gets_little_added():
  # owner 2026-12-30 bookmark 20:59:27 (rlog): 19.5 kph, the model's point 9.6 m ahead, the model asking -1.6
  v, d = 19.5 * KPH, 9.6
  a, _ = approach(sl.StopLine(DT), v, d, -1.6, n=100)
  assert a == pytest.approx(-1.6 - sl.EXTRA_MAX * sl.FIRM_SHARE)          # -1.76, was -1.93
  a, _ = approach(sl.StopLine(DT), v, d, -1.0, n=100)                     # a gentle brake: as before
  assert a == pytest.approx(max(-v ** 2 / (2 * (d - sl.LINE_MARGIN)), -1.0 - sl.EXTRA_MAX))
