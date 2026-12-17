# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.stop_end import StopEndHold, A_END, V_START, HOLD_AFTER_STANDSTILL, HOLD_RATE

KPH = 1 / 3.6


def run(h, accel, v, standstill=False, gas=False, active=True, gap=None):
  return h.update(accel, v, standstill, gas, active, gap)


def test_nothing_changes_at_or_above_5_kph():
  h = StopEndHold()
  for v in (V_START, 5.1 * KPH, 8 * KPH, 30.):
    for a in (-3.0, -1.2, -0.4, -0.1, 0.0, 1.5):
      assert run(h, a, v) == a


def test_one_line_from_5_kph_to_the_end_value_whatever_the_system_asks():
  h = StopEndHold()
  # route 00000047 first stop: -1.17 when the car comes below 5 kph; later stock values (taper, the stopping ramp
  # back up) are ignored
  seq = [(4.85, -1.17), (4.0, -1.10), (3.0, -1.0), (2.0, -0.8), (1.0, -0.5), (0.6, -0.83), (0.2, -1.04)]
  out = [run(h, a, v * KPH) for v, a in seq]
  want = [A_END + (-1.17 - A_END) * v / 4.85 for v, _ in seq]
  assert out == pytest.approx(want, abs=1e-6)
  assert all(b > a for a, b in zip(out, out[1:], strict=False))   # only ever released, one slope all the way
  assert run(h, -1.5, 0.0, standstill=True) == pytest.approx(A_END)


def test_every_stop_ends_on_the_same_force():
  for a5 in (-0.5, -1.08, -1.19, -1.36, -2.0, -3.0):
    h = StopEndHold()
    run(h, a5, 5.0 * KPH - 1e-6)
    assert h.profile(0.0) == pytest.approx(A_END)
    assert h.profile(2.5 * KPH) == pytest.approx((a5 + A_END) / 2, abs=1e-3)


def test_holding_force_is_built_slowly_after_one_second_standing():
  h = StopEndHold()
  run(h, -1.2, 4.9 * KPH)
  n = round(HOLD_AFTER_STANDSTILL / DT_CTRL)
  o = [run(h, -2.0, 0.0, standstill=True) for _ in range(n + 400)]
  assert o[:n - 1] == pytest.approx([A_END] * (n - 1))
  steps = [a - b for a, b in zip(o[n:], o[n + 1:], strict=False)]
  assert max(steps) <= HOLD_RATE * DT_CTRL + 1e-9                 # no step: 1 m/s^3
  assert o[n + 100] == pytest.approx(A_END - HOLD_RATE * 1.0, abs=0.03)
  assert o[-1] == -2.0                                            # and it ends on the stock holding force
  assert run(h, -2.0, 0.3 * KPH) == -2.0                          # a small re-roll keeps it
  assert run(h, 0.3, 0.0, standstill=True) == 0.3 and not h.holding   # the lead moved off


def test_a_lighter_brake_is_left_alone_and_never_exceeds_the_end_value_before_the_stop():
  h = StopEndHold()
  assert run(h, -0.20, 3 * KPH) == -0.20 and run(h, -0.05, 2 * KPH) == -0.05  # creeping
  outs = [run(h, a, 0.8 * KPH) for a in (-0.25, -0.33, -0.45, -0.65, -1.5)]   # the stopping ramp
  assert outs[:2] == [-0.25, -0.33]
  assert outs[2] == pytest.approx(-0.45) and outs[3] == pytest.approx(-0.45) and outs[4] == pytest.approx(-0.45)
  # (it joined the ramp at -0.45 at 0.8 kph: that is where its line starts, and it only goes down from there)
  assert run(h, -1.5, 0.4 * KPH) == pytest.approx(A_END + (-0.45 - A_END) / 2)


def test_released_for_acceleration_gas_and_long_off():
  h = StopEndHold()
  assert run(h, -1.2, 4.9 * KPH) == pytest.approx(-1.2) and h.holding
  assert run(h, 0.3, 3 * KPH) == 0.3 and not h.holding       # the lead moved off
  run(h, -1.2, 4.9 * KPH)
  assert run(h, -1.5, 3 * KPH, gas=True) == -1.5 and not h.holding
  run(h, -1.2, 4.9 * KPH)
  assert run(h, -1.5, 3 * KPH, active=False) == -1.5 and not h.holding


def test_hysteresis_at_5_kph():
  h = StopEndHold()
  run(h, -1.2, 4.9 * KPH)
  assert run(h, -1.5, 5.2 * KPH) == pytest.approx(-1.2)   # inside the 0.3 kph band: the start of the line
  assert run(h, -1.5, 5.4 * KPH) == -1.5 and not h.holding
  assert run(h, -1.5, 5.1 * KPH) == -1.5                  # and not back in above 5


def test_stop_distance_and_too_close_fallback():
  h = StopEndHold()
  assert run(h, -1.19, 4.99 * KPH, gap=5.4) == pytest.approx(-1.19)
  assert 1.0 < h.stop_distance(4.99 * KPH) < 1.3
  line3 = A_END + (-1.19 - A_END) * 3 / 4.99
  assert run(h, -1.0, 3 * KPH, gap=4.8) == pytest.approx(line3)
  assert run(h, -1.8, 3 * KPH, gap=2.3) == -1.8               # under 2.0 m would be left -> stock, it brakes harder
  assert run(h, -0.3, 3 * KPH, gap=2.3) == pytest.approx(line3)   # and never lighter than the line
