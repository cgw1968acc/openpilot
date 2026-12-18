# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib import stop_end
from openpilot.sunnypilot.selfdrive.controls.lib.stop_end import StopEndHold, A_MIN, V_START, HOLD_AFTER_STANDSTILL, HOLD_RATE, \
  A_END, REL_LEAD_T, REL_T, EASE_FRAC, EASE_RATE

KPH = 1 / 3.6


@pytest.fixture(autouse=True)
def no_ease(monkeypatch, request):
  """the hold / release tests below state exact held values: the small ease has its own test"""
  if not request.node.name.startswith("test_held_command_is_eased"):
    monkeypatch.setattr(stop_end, "EASE_FRAC", 0.0)


def run(h, accel, v, standstill=False, gas=False, active=True, gap=None, a_ego=0.0):
  return h.update(accel, v, standstill, gas, active, gap, a_ego)


def test_nothing_changes_at_or_above_5_kph():
  h = StopEndHold()
  for v in (V_START, 5.1 * KPH, 8 * KPH, 30.):
    for a in (-3.0, -1.2, -0.4, -0.1, 0.0, 1.5):
      assert run(h, a, v) == a


def test_the_force_at_5_kph_is_held_whatever_the_system_asks_until_the_last_moments():
  h = StopEndHold()
  # route 0000004c first stop: -1.22 when the car comes below 5 kph; the planner's taper and the stopping ramp after it
  seq = [(4.9, -1.22), (4.2, -1.1), (3.8, -1.03), (2.4, -0.9)]   # at -1.22 m/s^2 the car is REL_LEAD_T from standing at 2.2 kph
  assert [run(h, a, v * KPH, a_ego=-1.22) for v, a in seq] == [-1.22] * len(seq)   # nothing added, nothing taken away


def test_released_once_in_the_last_moments_and_flat_through_the_stop():
  h = StopEndHold()
  v, out = 4.9 * KPH, []
  while v > 0.:
    out.append((v, run(h, -2.0 if v < 1.0 * KPH else -1.17, v, a_ego=-1.17)))   # the stock stopping ramp asks for more at the end
    v -= 1.17 * DT_CTRL
  first = next(i for i, (_, c) in enumerate(out) if c > -1.17)
  assert out[first][0] == pytest.approx(REL_LEAD_T * 1.17, abs=0.02)
  cmds = [c for _, c in out]
  assert all(b >= a for a, b in zip(cmds, cmds[1:]))                             # only ever released
  assert max(b - a for a, b in zip(cmds, cmds[1:])) <= (1.17 + A_END) / REL_T * DT_CTRL + 1e-9
  assert cmds[first + int(REL_T / DT_CTRL) + 1] == A_END and cmds[-1] == A_END   # there after REL_T, flat to the stop
  assert run(h, -2.0, 0.0, standstill=True) == A_END                             # the stop instant = the moment before


def test_the_release_follows_the_decel_the_car_has():
  for a_ego, v_rel in ((-0.6, 0.6 * REL_LEAD_T), (-1.2, 1.2 * REL_LEAD_T), (-3.0, 1.39)):   # a very hard stop releases from 5 kph
    h = StopEndHold()
    v, got = 4.99 * KPH, None
    while v > 0. and got is None:
      if run(h, -1.2, v, a_ego=a_ego) > -1.2:
        got = v
      v -= 0.002
    assert got == pytest.approx(min(v_rel, 4.99 * KPH), abs=0.01)


def test_holding_force_is_built_slowly_after_one_second_standing():
  h = StopEndHold()
  run(h, -1.2, 4.9 * KPH)
  n = round(HOLD_AFTER_STANDSTILL / DT_CTRL)
  o = [run(h, -2.0, 0.0, standstill=True) for _ in range(n + 300)]
  assert o[:n - 1] == [-1.2] * (n - 1)
  steps = [a - b for a, b in zip(o[n:], o[n + 1:], strict=False)]
  assert max(steps) <= HOLD_RATE * DT_CTRL + 1e-9                 # no step: 1 m/s^3
  assert o[-1] == -2.0                                            # and it ends on the stock holding force
  assert run(h, -2.0, 0.3 * KPH) == -2.0                          # a small re-roll keeps it
  assert run(h, 0.3, 0.0, standstill=True) == 0.3 and not h.holding   # the lead moved off


def test_a_firmer_stop_than_the_stock_hold_is_not_released_to_it():
  h = StopEndHold()
  run(h, -2.6, 4.9 * KPH)
  o = [run(h, -2.0, 0.0, standstill=True) for _ in range(300)]
  assert min(o) == -2.6 and o[0] == -2.6            # held; the stock value is lighter, nothing changes while standing


def test_a_lighter_brake_is_left_alone_then_held():
  h = StopEndHold()
  assert run(h, -0.20, 3 * KPH) == -0.20 and run(h, -0.05, 2 * KPH) == -0.05  # creeping
  outs = [run(h, a, 2.5 * KPH, a_ego=-0.4) for a in (-0.25, -0.33, -0.45, -0.65, -1.5)]   # the stopping ramp
  assert outs == [-0.25, -0.33, -0.45, -0.45, -0.45]   # joined the ramp at -0.45 (first value past A_MIN): held there
  outs = [run(h, -1.5, 0.5 * KPH, a_ego=-0.4) for _ in range(40)]             # the last moments: released, never firmer
  assert outs[-1] == A_END and all(b >= a for a, b in zip(outs, outs[1:])) and outs[0] >= -0.45
  assert A_MIN == -0.34


def test_released_for_acceleration_gas_and_long_off():
  h = StopEndHold()
  assert run(h, -1.2, 4.9 * KPH) == -1.2 and h.holding
  assert run(h, 0.3, 3 * KPH) == 0.3 and not h.holding       # the lead moved off
  run(h, -1.2, 4.9 * KPH)
  assert run(h, -1.5, 3 * KPH, gas=True) == -1.5 and not h.holding
  run(h, -1.2, 4.9 * KPH)
  assert run(h, -1.5, 3 * KPH, active=False) == -1.5 and not h.holding


def test_hysteresis_at_5_kph():
  h = StopEndHold()
  run(h, -1.2, 4.9 * KPH)
  assert run(h, -1.5, 5.2 * KPH) == -1.2                  # inside the 0.3 kph band: still held
  assert run(h, -1.5, 5.4 * KPH) == -1.5 and not h.holding
  assert run(h, -1.5, 5.1 * KPH) == -1.5                  # and not back in above 5


def test_too_close_fallback_is_the_only_way_the_force_rises():
  h = StopEndHold()
  assert run(h, -1.2, 4.99 * KPH, gap=5.4) == -1.2
  assert h.stop_distance(4.99 * KPH) == pytest.approx(0.80, abs=0.01)
  assert run(h, -1.8, 3 * KPH, gap=4.8) == -1.2               # room enough: held
  assert run(h, -1.8, 3 * KPH, gap=2.1) == -1.8               # under 2.0 m would be left -> stock, it brakes harder
  assert run(h, -0.3, 3 * KPH, gap=2.1) == -1.2               # and never lighter than the held force


def test_held_command_is_eased_a_little_below_5_kph_and_only_releases():
  h = StopEndHold()
  out = [run(h, -1.25, 4.9 * KPH, a_ego=-1.25)] + [run(h, -1.5, 4.5 * KPH, a_ego=-1.25) for _ in range(60)]
  assert out[0] == pytest.approx(-1.25 + EASE_RATE * DT_CTRL)
  assert out[-1] == pytest.approx(-1.25 * (1 - EASE_FRAC))            # -1.15
  d = [b - a for a, b in zip(out, out[1:])]
  assert min(d) >= 0.0 and max(d) <= EASE_RATE * DT_CTRL + 1e-9
  h = StopEndHold()
  out = [run(h, -0.36, 4.9 * KPH, a_ego=-0.36) for _ in range(60)]
  assert out[-1] == pytest.approx(A_END)                              # never past the end value
