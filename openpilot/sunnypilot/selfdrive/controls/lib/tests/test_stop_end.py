# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.stop_end import StopEndHold, A_END, V_END, HOLD_AFTER_STANDSTILL

KPH = 1 / 3.6


def run(h, accel, v, standstill=False, gas=False, active=True, gap=None):
  return h.update(accel, v, standstill, gas, active, gap)


def test_nothing_changes_at_or_above_5_kph():
  h = StopEndHold()
  for v in (V_END, 5.1 * KPH, 10 * KPH, 30.):
    for a in (-3.0, -1.2, -0.4, -0.1, 0.0, 1.5):
      assert run(h, a, v) == a


def test_flat_below_5_kph_through_the_taper_and_the_stopping_ramp():
  h = StopEndHold()
  # route 0000003c first stop: the command eases -1.13 .. -0.56, then the stopping ramp -0.63 .. -2.01
  seq = [(4.5, -1.13), (3.4, -1.03), (2.5, -0.91), (1.8, -0.74), (1.2, -0.56), (1.0, -0.30), (0.8, -0.63), (0.6, -0.83),
         (0.3, -1.04)]
  assert [run(h, a, v * KPH) for v, a in seq] == [A_END] * len(seq)
  # standing: still flat for the first second, then the stock hold force
  n = round(HOLD_AFTER_STANDSTILL / DT_CTRL)
  out = [run(h, -2.01, 0.0, standstill=True) for _ in range(n + 5)]
  assert out[:n - 1] == [A_END] * (n - 1) and out[-1] == -2.01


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


def test_hysteresis_at_5_kph():
  h = StopEndHold()
  assert run(h, -1.0, 4.9 * KPH) == A_END
  assert run(h, -1.0, 5.2 * KPH) == A_END    # still inside the 0.3 kph band
  assert run(h, -1.0, 5.4 * KPH) == -1.0     # out: stock again
  assert run(h, -1.0, 5.1 * KPH) == -1.0     # and not back in above 5


def test_too_close_to_the_lead_uses_the_stock_command():
  h = StopEndHold()
  # 5 kph needs 2.41 m at -0.40; with 5.3 m to the lead 2.9 m are left: flat
  assert run(h, -1.2, 4.9 * KPH, gap=5.3) == A_END
  # only 3.5 m: 1.2 m would be left -> stock
  assert run(h, -1.8, 4.9 * KPH, gap=3.5) == -1.8
  # the stock value is never lighter than the flat one in that case
  assert run(h, -0.2, 2 * KPH, gap=1.0) == A_END
  # no lead (stop line, e2e stop): flat
  assert run(h, -1.2, 4.0 * KPH, gap=None) == A_END
