# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.stop_end import StopEndHold, A_MIN, V_START, HOLD_AFTER_STANDSTILL, HOLD_RATE

KPH = 1 / 3.6


def run(h, accel, v, standstill=False, gas=False, active=True, gap=None):
  return h.update(accel, v, standstill, gas, active, gap)


def test_nothing_changes_at_or_above_5_kph():
  h = StopEndHold()
  for v in (V_START, 5.1 * KPH, 8 * KPH, 30.):
    for a in (-3.0, -1.2, -0.4, -0.1, 0.0, 1.5):
      assert run(h, a, v) == a


def test_the_force_at_5_kph_is_held_unchanged_to_the_stop_whatever_the_system_asks():
  h = StopEndHold()
  # route 0000004c first stop: -1.22 when the car comes below 5 kph; the planner's taper and the stopping ramp after it
  seq = [(4.9, -1.22), (3.8, -1.03), (2.8, -0.85), (1.6, -0.63), (0.96, -0.51), (0.6, -0.83), (0.2, -1.5), (0.05, -2.0)]
  out = [run(h, a, v * KPH) for v, a in seq]
  assert out == [-1.22] * len(seq)                    # nothing added, nothing taken away
  assert run(h, -2.0, 0.0, standstill=True) == -1.22  # the stop instant has the force of the moment before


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
  outs = [run(h, a, 0.8 * KPH) for a in (-0.25, -0.33, -0.45, -0.65, -1.5)]   # the stopping ramp
  assert outs == [-0.25, -0.33, -0.45, -0.45, -0.45]   # joined the ramp at -0.45 (first value past A_MIN): held there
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
