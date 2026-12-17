# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.stop_end import StopEndHold, A_END, V_START, HOLD_AFTER_STANDSTILL

KPH = 1 / 3.6


def run(h, accel, v, standstill=False, gas=False, active=True, gap=None):
  return h.update(accel, v, standstill, gas, active, gap)


def test_nothing_changes_at_or_above_8_kph():
  h = StopEndHold()
  for v in (V_START, 8.1 * KPH, 12 * KPH, 30.):
    for a in (-3.0, -1.2, -0.4, -0.1, 0.0, 1.5):
      assert run(h, a, v) == a


def test_line_from_8_to_4_kph_then_flat_whatever_the_system_asks():
  h = StopEndHold()
  # comes below 8 kph asking -1.36: that is where the line starts; later stock values are ignored
  seq = [(7.99, -1.36), (7.0, -1.33), (6.0, -1.25), (5.0, -1.2), (4.0, -1.1), (3.0, -1.0), (1.2, -0.56), (0.6, -0.83)]
  out = [run(h, a, v * KPH) for v, a in seq]
  assert out[0] == pytest.approx(-1.36, abs=0.01)
  assert out[1] == pytest.approx(-0.40 - 0.96 * 3.0 / 3.99, abs=0.01)   # 7 kph: -1.12
  assert out[2] == pytest.approx(-0.40 - 0.96 * 2.0 / 3.99, abs=0.01)   # 6 kph: -0.88
  assert out[3] == pytest.approx(-0.40 - 0.96 * 1.0 / 3.99, abs=0.01)   # 5 kph: -0.64
  assert out[4:] == [A_END] * 4
  assert all(b >= a for a, b in zip(out, out[1:], strict=False))        # only ever released, never raised
  # standing: flat for the first second, then the stock hold force
  n = round(HOLD_AFTER_STANDSTILL / DT_CTRL)
  o = [run(h, -2.01, 0.0, standstill=True) for _ in range(n + 5)]
  assert o[:n - 1] == [A_END] * (n - 1) and o[-1] == -2.01


def test_starts_inside_the_band_from_that_speed_and_command():
  h = StopEndHold()
  assert run(h, -0.2, 7 * KPH) == -0.2             # lighter than -0.40: untouched
  assert run(h, -0.8, 6 * KPH) == pytest.approx(-0.8)   # reaches it at 6 kph: the line starts here
  assert run(h, -1.5, 5 * KPH) == pytest.approx(-0.6, abs=0.01)
  assert run(h, -1.5, 3.9 * KPH) == A_END


def test_a_lighter_brake_is_left_alone_and_never_exceeds_the_flat_value_before_the_stop():
  h = StopEndHold()
  assert run(h, -0.20, 3 * KPH) == -0.20 and run(h, -0.05, 2 * KPH) == -0.05  # creeping
  outs = [run(h, a, 0.8 * KPH) for a in (-0.25, -0.35, -0.45, -0.65, -1.5)]   # the stopping ramp
  assert outs == [-0.25, -0.35, A_END, A_END, A_END]


def test_released_for_acceleration_gas_and_long_off():
  h = StopEndHold()
  assert run(h, -1.0, 3 * KPH) == A_END
  assert run(h, 0.3, 3 * KPH) == 0.3 and not h.holding       # the lead moved off
  assert run(h, -1.0, 3 * KPH) == A_END
  assert run(h, -1.0, 3 * KPH, gas=True) == -1.0 and not h.holding
  assert run(h, -1.0, 3 * KPH) == A_END
  assert run(h, -1.0, 3 * KPH, active=False) == -1.0 and not h.holding


def test_hysteresis_at_8_kph():
  h = StopEndHold()
  run(h, -1.0, 7.9 * KPH)
  assert h.holding and run(h, -1.5, 8.2 * KPH) == pytest.approx(-1.0, abs=0.01)  # inside the 0.3 kph band: line start
  assert run(h, -1.5, 8.4 * KPH) == -1.5 and not h.holding                       # out: stock again
  assert run(h, -1.5, 8.1 * KPH) == -1.5                                         # and not back in above 8


def test_stop_distance_and_too_close_fallback():
  h = StopEndHold()
  assert run(h, -1.36, 7.99 * KPH, gap=6.8) == pytest.approx(-1.36, abs=0.01)
  d = h.stop_distance(7.99 * KPH)
  assert 3.3 < d < 3.9                      # line 8 -> 4 kph from -1.36, then 1.54 m flat
  assert h.stop_distance(4 * KPH) == pytest.approx(1.543, abs=0.01)
  # 6.8 m to the lead leaves about 3.2 m: the profile
  assert run(h, -1.3, 6 * KPH, gap=5.5) == pytest.approx(-0.88, abs=0.01)
  # only 3.0 m at 6 kph: under 2.0 m would be left -> stock, because it brakes harder
  assert run(h, -1.8, 6 * KPH, gap=3.0) == -1.8
  # and never lighter than the profile in that case
  assert run(h, -0.5, 6 * KPH, gap=3.0) == pytest.approx(-0.88, abs=0.01)
  # no lead (stop line, e2e stop): the profile
  assert run(h, -1.2, 3.0 * KPH, gap=None) == A_END
