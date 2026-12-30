# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
from itertools import pairwise

import numpy as np
import pytest

import openpilot.sunnypilot.selfdrive.controls.lib.stop_end as se

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib import stop_end
from openpilot.sunnypilot.selfdrive.controls.lib.stop_end import StopEndHold, V_START, HOLD_AFTER_STANDSTILL, HOLD_RATE, \
  A_END, REL_LEAD_T, REL_T, REL1_LEAD_T, REL1_FRAC, REL1_T, GlideIn, GLIDE_ARM_T, GLIDE_RATE_EASE, GLIDE_RATE_FIRM, \
  GLIDE_V_END, GLIDE_ROLL_A, GLIDE_END_T, GLIDE_END_RATE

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
  seq = [(4.9, -1.22), (4.2, -1.1), (3.8, -1.03), (3.1, -0.9)]   # at -1.22 m/s^2 the car is REL_LEAD_T (0.68 s) from standing at 3.0 kph; a hold this firm has no first part
  assert [run(h, a, v * KPH, a_ego=-1.22) for v, a in seq] == [-1.22] * len(seq)   # nothing added, nothing taken away


def test_a_light_hold_is_released_in_two_steps_and_flat_through_the_stop():
  h = StopEndHold()
  v, out = 4.9 * KPH, []
  while v > 0.:
    out.append((v, run(h, -2.0 if v < 1.0 * KPH else -0.9, v, a_ego=-0.9)))   # the stock stopping ramp asks for more at the end
    v -= 0.9 * DT_CTRL
  first = next(i for i, (_, c) in enumerate(out) if c > -0.9)
  lead = se.rel_lead_time(-0.9)   # a hold lighter than -1.0 is released a little earlier (2026-12-30)
  assert REL_LEAD_T < lead < se.REL_LEAD_T_LIGHT
  assert out[first][0] == pytest.approx((REL1_LEAD_T + lead - REL_LEAD_T) * 0.9, abs=0.02)   # "ease a little", as much ahead of the rest as before
  cmds = [c for _, c in out]
  assert all(b >= a for a, b in zip(cmds, cmds[1:]))                             # only ever released
  mid = -0.9 + REL1_FRAC * (A_END + 0.9)
  second = next(i for i, (v, _) in enumerate(out) if v <= lead * 0.9)   # then the rest
  n1 = int(REL1_T / DT_CTRL) + 1
  assert first + n1 < second                                                     # the first part is complete before it
  assert cmds[first + n1:second] == [pytest.approx(mid)] * (second - first - n1)
  assert max(b - a for a, b in zip(cmds, cmds[1:])) <= (0.9 + A_END) / REL_T * DT_CTRL + 1e-9
  assert cmds[second + int(REL_T / DT_CTRL) + 1] == A_END and cmds[-1] == A_END  # there after REL_T, flat to the stop
  assert run(h, -2.0, 0.0, standstill=True) == A_END                             # the stop instant = the moment before


def test_a_firm_hold_is_released_once_and_later_than_a_light_one():
  h = StopEndHold()
  v, out = 4.9 * KPH, []
  while v > 0.:
    out.append((v, run(h, -1.25, v, a_ego=-1.25)))
    v -= 1.25 * DT_CTRL
  first = next(i for i, (_, c) in enumerate(out) if c > -1.25)
  assert out[first][0] == pytest.approx(se.REL_LEAD_T_FIRM * 1.25, abs=0.02)   # 0.50 s, not 0.68: its brake lets go sooner
  cmds = [c for _, c in out]
  assert all(b >= a for a, b in zip(cmds, cmds[1:])) and cmds[first + int(REL_T / DT_CTRL) + 1] == A_END


def test_the_release_follows_the_decel_the_car_has():
  for held, a_ego, v_rel in ((-1.0, -0.6, 0.6 * REL_LEAD_T), (-1.0, -1.2, 1.2 * REL_LEAD_T), (-1.2, -1.2, 1.2 * se.REL_LEAD_T_FIRM),
                             (-1.1, -1.1, 1.1 * (REL_LEAD_T + se.REL_LEAD_T_FIRM) / 2), (-1.0, -5.0, 1.39)):   # only an emergency stop releases from 5 kph
    h = StopEndHold()
    v, got = 4.99 * KPH, None
    while v > 0. and got is None:
      run(h, held, v, a_ego=a_ego)
      if h.rel_rate > 0.:   # the release itself, not the first small part
        got = v
      v -= 0.002
    assert got == pytest.approx(min(v_rel, 4.99 * KPH), abs=0.01)


def test_a_light_hold_is_released_earlier_by_its_depth():
  # owner 2026-12-30 20:14: held -0.60, the release reached A_END 0.46 s before the car stood and it stood still braking firmly
  assert se.rel_lead_time(-1.0) == REL_LEAD_T and se.rel_lead_time(-1.2) == se.REL_LEAD_T_FIRM   # as before
  assert se.rel_lead_time(-0.9) == pytest.approx((REL_LEAD_T + se.REL_LEAD_T_LIGHT) / 2)
  for held in (-0.8, -0.6, -0.45):
    assert se.rel_lead_time(held) == se.REL_LEAD_T_LIGHT
    h = StopEndHold()
    v, got, cmds = 4.99 * KPH, None, []
    while v > 0.:
      cmds.append(run(h, held, v, a_ego=-0.75))
      if got is None and h.rel_rate > 0.:
        got = v
      v -= 0.75 * DT_CTRL
    assert got == pytest.approx(0.75 * se.REL_LEAD_T_LIGHT, abs=0.01)
    assert all(b >= a for a, b in zip(cmds, cmds[1:])) and cmds[-1] == A_END     # only ever released, A_END through the stop
    assert cmds[-int(0.6 / DT_CTRL)] == A_END                                    # and there 0.6 s before the car stands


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
  outs = [run(h, a, 2.5 * KPH, a_ego=-0.4) for a in (-0.25, -0.33, -0.38, -0.65, -1.5)]   # the stopping ramp
  assert outs == [-0.25, -0.33, -0.38, -0.38, -0.38]   # joined the ramp at -0.38 (first value past A_MIN): held there
  outs = [run(h, -1.5, 0.3 * KPH, a_ego=-0.4) for _ in range(40)]             # the last moments: already lighter than A_END, untouched
  assert outs == [-0.38] * 40 and A_END < -0.38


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


# ---- the stop after the driver's gas creep ----
from openpilot.sunnypilot.selfdrive.controls.lib.stop_end import CreepStop, CREEP_SOFT, CREEP_J, CREEP_GIVE_UP, CREEP_V_OFF  # noqa: E402


def creep_armed(v=5 * KPH):
  c = CreepStop()
  assert c.update(0.3, v, False, True, True, 12.0) is None   # on the gas: armed, nothing sent
  return c


def test_without_a_gas_creep_nothing_applies():
  c = CreepStop()
  for v in (0.5, 3., 8., 14., 30., 80.):
    for a in (-2.5, -1.2, -0.3, 0.0, 0.8):
      assert c.update(a * 1.0, v * KPH, False, False, True, 12.0) is None


def test_a_gas_press_at_speed_does_not_arm_it():
  c = CreepStop()
  assert c.update(0.5, 40 * KPH, False, True, True, 30.0) is None
  assert c.update(-1.0, 12 * KPH, False, False, True, 12.0) is None


def test_soft_stop_starts_from_zero_builds_slowly_and_stays_soft():
  c = creep_armed()
  out = [c.update(-1.3, 12 * KPH, False, False, True, 25.0) for _ in range(200)]
  assert out[0] == pytest.approx(-CREEP_J * DT_CTRL)                       # from 0, not from the system's -1.3
  assert max(a - b for a, b in zip(out, out[1:], strict=False)) <= CREEP_J * DT_CTRL + 1e-9   # built at CREEP_J
  assert min(out) == pytest.approx(-CREEP_SOFT)                            # never firmer than the soft decel
  assert c.update(-0.2, 12 * KPH, False, False, True, 25.0) > -CREEP_SOFT  # the system asks for less: follow it (eased)


def test_the_end_is_light():
  c = creep_armed()
  for _ in range(150):
    c.update(-1.2, 8 * KPH, False, False, True, 20.0)
  a = None
  for v in [x / 100 for x in range(500, 20, -1)]:                           # 5 kph down, 0.01 kph a cycle
    a = c.update(-1.2, v * KPH, False, False, True, 6.0)
    if v <= 3.0:
      assert a >= -0.37 - 1e-6
  assert a == pytest.approx(-0.34, abs=0.02)                               # just before standing
  assert c.update(-1.2, 0.0, True, False, True, 6.0) is None               # standing: handed over


def test_short_room_takes_the_decel_that_stops_and_gives_up_above_the_limit():
  c = creep_armed()
  # 8 kph 8.5 m behind the lead: the soft decel would end closer than the usual gap -> a little firmer, to keep it
  a = [c.update(-2.0, 8 * KPH, False, False, True, 8.5) for _ in range(300)][-1]
  assert -stop_end.CREEP_FIRM <= a < -CREEP_SOFT
  # 8 kph 7.2 m: the usual gap would need more than CREEP_FIRM -> distance is given away, the decel that ends 1.8 m back
  c = creep_armed()
  a = [c.update(-2.0, 8 * KPH, False, False, True, 7.2) for _ in range(300)][-1]
  assert -CREEP_GIVE_UP <= a <= -stop_end.CREEP_FIRM
  c = creep_armed()
  assert c.update(-2.0, 12 * KPH, False, False, True, 4.0) is None         # needs more than CREEP_GIVE_UP: ordinary stop
  assert c.update(-2.0, 11 * KPH, False, False, True, 9.0) is None         # and it stays given up


def test_ends_when_the_car_is_fast_again_stands_or_has_no_lead():
  c = creep_armed()
  assert c.update(-0.5, CREEP_V_OFF + 0.1, False, False, True, 30.0) is None
  assert c.update(-0.5, 8 * KPH, False, False, True, 20.0) is None         # disarmed by the speed
  c = creep_armed()
  assert c.update(-0.5, 8 * KPH, False, False, True, None) is None         # no lead: the ordinary stop
  assert c.update(-0.5, 8 * KPH, False, False, False, 20.0) is None        # not engaged
  assert c.update(0.2, 8 * KPH, False, False, True, 20.0) is None          # the system accelerates


def test_standing_after_a_soft_stop_keeps_its_value_then_builds_the_hold():
  h = StopEndHold()
  h.take_over(-0.34)
  out = [h.update(-2.0, 0.0, True, False, True, 3.4, 0.0) for _ in range(int(HOLD_AFTER_STANDSTILL / DT_CTRL) - 1)]
  assert set(out) == {-0.34}
  nxt = [h.update(-2.0, 0.0, True, False, True, 3.4, 0.0) for _ in range(50)]
  assert nxt[0] < -0.34 and nxt[0] - nxt[1] == pytest.approx(HOLD_RATE * DT_CTRL)


def test_a_lead_dropped_for_a_moment_does_not_interrupt_the_soft_stop():
  c = creep_armed()
  a = [c.update(-1.2, 12 * KPH, False, False, True, 25.0) for _ in range(100)][-1]
  lost = [c.update(-1.2, 12 * KPH, False, False, True, None) for _ in range(30)]          # 0.3 s without a lead
  assert None not in lost and max(abs(x - y) for x, y in zip([a] + lost, lost, strict=False)) <= CREEP_J * DT_CTRL + 1e-9
  assert c.update(-1.2, 12 * KPH, False, False, True, 23.5) is not None                   # the lead is back: it goes on
  gone = [c.update(-1.2, 12 * KPH, False, False, True, None) for _ in range(130)]         # 1.3 s: given up ...
  assert gone[-1] is None
  assert c.update(-1.2, 12 * KPH, False, False, True, 20.0) is None                       # ... for good


def test_a_car_that_does_not_slow_gets_a_little_more_brake_which_goes_again():
  c = creep_armed()
  base = [c.update(-1.2, 4 * KPH, False, False, True, 6.0, a_ego=-0.5) for _ in range(150)][-1]   # slowing: nothing added
  assert base == pytest.approx(float(stop_end.np.interp(4 * KPH, stop_end.CREEP_SOFT_V, stop_end.CREEP_SOFT_A)), abs=1e-6)
  out = [c.update(-1.2, 4 * KPH, False, False, True, 6.0, a_ego=0.1) for _ in range(80)]          # rolling on for 0.8 s
  assert out[int(stop_end.STALL_T / DT_CTRL) - 2] == pytest.approx(base)                          # not before STALL_T
  assert out[-1] == pytest.approx(base - stop_end.STALL_MAX)                                      # at most STALL_MAX more
  assert max(a - b for a, b in zip(out, out[1:], strict=False)) <= stop_end.STALL_RATE * DT_CTRL + 1e-9
  back = [c.update(-1.2, 4 * KPH, False, False, True, 6.0, a_ego=-0.5) for _ in range(60)]
  assert back[-1] == pytest.approx(base)                                                          # slowing again: it fades


def test_a_soft_stop_that_does_not_stop_the_car_is_given_up():
  c = creep_armed()
  out = [c.update(-1.2, 1.2 * KPH, False, False, True, 4.0, a_ego=0.2) for _ in range(120)]       # creeping on at 1 kph
  assert out[int(stop_end.STALL_GIVE_UP_T / DT_CTRL) - 3] is not None and out[-1] is None         # 1 s: the ordinary stop
  assert c.update(-1.2, 1.2 * KPH, False, False, True, 3.8, a_ego=0.2) is None
  c = creep_armed()
  [c.update(-1.2, 2 * KPH, False, False, True, 3.0, a_ego=-0.4) for _ in range(50)]
  assert c.update(-1.2, 2 * KPH, False, False, True, stop_end.CREEP_HARD_GAP, a_ego=-0.4) is None  # the lead is too close


def test_a_little_more_brake_at_medium_speed_and_0_05_more_again_from_20_kph_down():
  m = stop_end.mid_brake_add
  for v in (24.0, 25.0, 30.0, 40.0):
    assert m(-1.2, v * KPH) == pytest.approx(-1.28) and m(-0.4, v * KPH) == pytest.approx(-0.48)
  assert m(-1.2, 45.0 * KPH) == pytest.approx(-1.24)              # fading in from 50 kph
  assert m(-1.2, 20.0 * KPH) == pytest.approx(-1.33)              # owner 2026-12-29: 0.05 more from 20 kph down
  assert m(-1.2, 22.0 * KPH) == pytest.approx(-1.305)             # ... reached over 24 -> 20 kph
  for v in (0.0, 0.5, 3.0, 4.9, 5.0):
    assert m(-1.2, v * KPH) == pytest.approx(-1.22)               # +0.02 from 5 kph down, kept to the stop
    assert m(-0.25, v * KPH) == pytest.approx(-0.26)              # a light brake: half of it
  for v in (50.0, 80.0):
    assert m(-1.2, v * KPH) == -1.2                               # nothing fast
  for a in (0.5, 0.0, -0.05, -0.10):
    for v in (3.0, 10.0, 30.0):
      assert m(a, v * KPH) == a                                   # coasting / accelerating: untouched
  assert m(-0.25, 30 * KPH) == pytest.approx(-0.29)               # a light brake gets half


def test_where_the_cross_gives_least_of_the_brake_the_command_is_15_percent_firmer():
  m = stop_end.mid_brake_add    # owner 2026-12-29: "the middle at most 20 - 30 % more, so the end needs no firm press"
  for v in (9.0, 10.0, 12.0, 13.0):
    assert m(-1.0, v * KPH) == pytest.approx(-1.0 * 1.15 - np.interp(v, [12.0, 20.0], [0.02, 0.13]))
  assert m(-1.2, 12.0 * KPH) == pytest.approx(-1.40)
  assert m(-1.2, 16.0 * KPH) == pytest.approx(-1.38075)           # fading in from 20 kph
  assert m(-1.2, 7.0 * KPH) == pytest.approx(-1.2 * 1.075 - 0.02)  # and out again towards 5 kph
  assert m(-0.25, 10.0 * KPH) == pytest.approx(-0.25 * 1.075 - 0.01)   # a light brake: half of both
  for a in (-0.2, -0.6, -1.2, -2.5):
    for v in range(0, 130):
      assert a * 1.15 - 0.13 - 1e-9 <= m(a, v * KPH) <= a + 1e-9  # never lighter than asked, never more than this firmer
      assert m(a, v * KPH) < -0.10                                # and a brake stays a brake
    for v in (0.0, 2.0, 5.0, 20.0, 30.0):
      assert m(a, v * KPH) == pytest.approx(a - np.interp(v, [12.0, 20.0, 24.0], [0.02, 0.13, 0.08]) * min(1.0, (-0.10 - a) / 0.30))  # none of it there
  xs = [m(-1.0, v * KPH) for v in [x / 10 for x in range(600, -1, -1)]]
  assert max(abs(a - b) for a, b in zip(xs, xs[1:], strict=False)) < 0.005   # no step on the way down
  low = [m(-1.0, v * KPH) for v in [x / 10 for x in range(90, -1, -1)]]
  assert all(b >= a - 1e-12 for a, b in zip(low, low[1:], strict=False))     # from 9 kph down it only ever eases: nothing comes back


def test_held_command_is_eased_by_a_tenth_below_5_kph():
  assert stop_end.EASE_FRAC == pytest.approx(0.10)                # owner 2026-12-29: "eased by the smallest amount"
  h = StopEndHold()
  o = [run(h, -0.8, 4.9 * KPH, a_ego=-0.1) for _ in range(100)]   # far from standing: no release yet
  assert o[0] == pytest.approx(-0.8 + stop_end.EASE_RATE * DT_CTRL)
  assert all(0.0 <= b - a <= stop_end.EASE_RATE * DT_CTRL + 1e-9 for a, b in zip(o, o[1:], strict=False))   # only ever lighter
  assert o[-1] == pytest.approx(-0.72)
  h = StopEndHold()
  assert [run(h, -0.42, 4.9 * KPH, a_ego=-0.1) for _ in range(100)][-1] == pytest.approx(A_END)   # never past the end value


def test_a_stop_already_inside_the_last_moments_goes_straight_to_the_end_value():
  h = StopEndHold()   # comes below 5 kph so hard that it stands within REL_LEAD_T: no first step, one release
  o = [run(h, -3.0, 4.9 * KPH, a_ego=-3.0) for _ in range(int(REL_T / DT_CTRL) + 2)]
  assert h.rel1 is None and o[-1] == A_END and all(b >= a for a, b in zip(o, o[1:]))


def test_the_first_part_never_goes_past_the_end_value_and_is_reset_with_the_hold():
  h = StopEndHold()
  o = [run(h, -0.45, 1.0 * KPH, a_ego=-0.3) for _ in range(60)]   # 0.93 s from standing: the first part only
  assert -0.45 < o[0] < -0.449 and o[-1] == pytest.approx(-0.45 + REL1_FRAC * (A_END + 0.45)) and o[-1] < A_END
  assert run(h, 0.3, 1.0 * KPH) == 0.3 and h.rel1 is None        # the lead moved off


# ---- the 15-5 kph force trimmed to the stop distance ----
def trim_run(t, accel, v_kph, gap, v_lead=0.0, n=1):
  out = None
  for _ in range(n):
    out = t.update(accel, v_kph * KPH, gap, v_lead)
  return out


def test_trim_does_nothing_above_15_kph_without_a_lead_or_on_a_light_command():
  t = stop_end.EndGapTrim()
  for v in (15.0, 20.0, 40.0, 100.0):
    assert trim_run(t, -1.0, v, 30.0, n=50) == -1.0             # far too much room, but not below 15 kph
  assert trim_run(t, -1.0, 10.0, None, n=50) == -1.0            # no lead
  for a in (0.4, 0.0, -0.05, -0.10):
    assert trim_run(t, a, 10.0, 30.0, n=50) == a                # coasting / accelerating


def test_trim_eases_a_stop_that_would_end_far_slowly_and_within_its_limit():
  t = stop_end.EndGapTrim()
  o = [trim_run(t, -1.0, 10.0, 12.0) for _ in range(200)]        # -1.0 from 10 kph needs 4.3 m; 8.3 m of room
  assert o[0] == pytest.approx(-1.0 + stop_end.TRIM_RATE * DT_CTRL)
  assert max(b - a for a, b in zip(o, o[1:])) <= stop_end.TRIM_RATE * DT_CTRL + 1e-9
  assert o[-1] == pytest.approx(-1.0 + stop_end.TRIM_EASE)       # all of it at 10 kph, no more
  t = stop_end.EndGapTrim()
  assert trim_run(t, -1.0, 13.0, 30.0, n=300) == pytest.approx(-1.0 + 0.5 * stop_end.TRIM_EASE)   # half at 13 kph
  t = stop_end.EndGapTrim()
  assert trim_run(t, -0.65, 10.0, 30.0, n=300) == pytest.approx(stop_end.TRIM_FLOOR)   # never lighter than the floor
  t = stop_end.EndGapTrim()
  assert trim_run(t, -0.5, 10.0, 30.0, n=300) == -0.5            # a command already lighter than the floor: not eased


def test_trim_adds_a_little_when_the_stop_would_end_close_and_never_more():
  t = stop_end.EndGapTrim()
  o = [trim_run(t, -0.8, 10.0, 6.5) for _ in range(200)]         # needs 5.4 m at 0.9 x -0.8, has 2.8 m of room
  assert min(a - b for a, b in zip(o, o[1:])) >= -1e-9 and max(a - b for a, b in zip(o, o[1:])) <= stop_end.TRIM_RATE * DT_CTRL + 1e-9
  assert o[-1] == pytest.approx(-0.8 - stop_end.TRIM_ADD)


def test_trim_leaves_a_stop_that_already_ends_at_the_aim_alone():
  t = stop_end.EndGapTrim()
  v, a = 10.0 * KPH, -1.0
  gap = stop_end.TRIM_GAP + v * v / (2 * stop_end.trim_plant_ahead(v))   # exactly at the aim
  assert trim_run(t, a, 10.0, gap, n=100) == a
  assert trim_run(t, a, 10.0, gap + 0.2, n=100) == a and trim_run(t, a, 10.0, gap - 0.2, n=100) == a   # inside the dead band


def test_trim_counts_what_a_moving_lead_still_travels():
  t = stop_end.EndGapTrim()
  v = 10.0 * KPH
  gap = stop_end.TRIM_GAP + v * v / (2 * 0.9) - 1.0              # 1 m short behind a standing lead: add
  assert trim_run(t, -1.0, 10.0, gap, 0.0, n=100) < -1.0
  t = stop_end.EndGapTrim()
  assert trim_run(t, -1.0, 10.0, gap, 1.75, n=100) == -1.0       # the lead still rolls 1.0 m: the aim is met


def test_trim_is_frozen_below_5_kph_and_reset_when_the_stop_is_over():
  t = stop_end.EndGapTrim()
  eased = trim_run(t, -1.0, 8.0, 12.0, n=300)
  assert eased > -1.0
  assert trim_run(t, -1.0, 4.0, 3.0, n=100) == eased             # below 5 kph nothing changes any more, whatever the gap
  assert trim_run(t, -0.8, 4.0, 3.0) == pytest.approx(-0.8 + (eased + 1.0))
  assert trim_run(t, 0.3, 4.0, 3.0) == 0.3 and t.e == 0.0        # the lead moved off
  assert trim_run(t, -1.0, 4.0, 12.0, n=50) == -1.0              # a new stop below 5 kph starts untrimmed


# ---- GlideIn: a stop that would end far back rolls on to the stop position ----
def glide_arm(g, accel=-1.1, v=6.7 * KPH, gap=9.9):
  out = None
  for _ in range(int(GLIDE_ARM_T / DT_CTRL) + 2):
    out = g.update(accel, v, gap, 0.0)
  return out


def test_glide_does_not_apply_to_a_stop_that_ends_near_the_position():
  g = GlideIn()
  for _ in range(200):
    assert g.update(-0.9, 10 * KPH, 8.0, 0.0) is None      # v^2/2/0.81 = 4.8 m -> ends at 3.2 m
    assert g.update(-1.1, 6.7 * KPH, None, 0.0) is None    # no lead
    assert g.update(-1.1, 14 * KPH, 30.0, 0.0) is None     # above 12 kph
    assert g.update(-1.1, 4.5 * KPH, 9.9, 0.0) is None     # already below 5 kph: the hold has it
    assert g.update(-0.05, 6.7 * KPH, 9.9, 0.0) is None    # not braking
  assert not g.armed


def test_glide_takes_a_far_stop_after_a_moment_and_eases_at_its_rate():
  g = GlideIn()
  assert g.update(-1.1, 6.7 * KPH, 9.9, 0.0) is None       # not on the first cycle
  out = glide_arm(g)
  assert g.armed and out is not None and -1.1 <= out < -1.0
  prev = out
  for _ in range(100):
    out = g.update(-1.1, 6.7 * KPH, 9.9, 0.0)
    assert 0.0 <= out - prev <= GLIDE_RATE_EASE * DT_CTRL + 1e-9
    prev = out
  assert out == pytest.approx(-1.1 + 1.0 * GLIDE_RATE_EASE, abs=0.03)
  for _ in range(300):
    out = g.update(-1.1, 6.7 * KPH, 9.9, 0.0)
  v = 6.7 * KPH
  assert -v ** 2 / (2 * (9.9 - 3.5 - 0.3 * v)) / 0.9 == pytest.approx(-0.33, abs=0.01)   # what stands the car at 3.5 m ...
  assert out == pytest.approx(stop_end.GLIDE_FLOOR)                                      # ... is lighter than the floor
  g = GlideIn()
  glide_arm(g)
  for _ in range(400):
    out = g.update(-1.1, 6.7 * KPH, 8.0, 0.0)
  assert out == pytest.approx(-v ** 2 / (2 * (8.0 - 3.5 - 0.3 * v)) / 0.9, abs=0.01) and out < stop_end.GLIDE_FLOOR


def test_glide_never_eases_the_approach_past_its_floor_and_never_firms_a_lighter_command():
  g = GlideIn()   # owner 2026-12-29 21:52: the glide held -0.19 from 2 kph, the car dragged on and was caught
  glide_arm(g)
  out = None
  for v_kph, gap in ((6.0, 9.0), (5.0, 8.0), (4.0, 6.3), (3.4, 5.4), (2.8, 5.2), (2.3, 4.8), (1.7, 4.4), (1.0, 4.2)):
    for _ in range(40):
      out = g.update(-0.5, v_kph * KPH, gap, 0.0)
      assert -0.5 - 1e-9 <= out <= stop_end.GLIDE_FLOOR + 1e-9
  assert out == pytest.approx(stop_end.GLIDE_FLOOR)       # kept to the stop
  g = GlideIn()
  g.armed, g.out = True, -0.30
  assert g.update(-0.30, 4.0 * KPH, 6.3, 0.0) == pytest.approx(-0.30)   # a given command lighter than the floor stays


def test_trim_knows_that_the_cross_gives_least_of_the_brake_at_9_to_13_kph():
  assert stop_end.trim_plant(10.0 * KPH) == pytest.approx(0.7475) and stop_end.trim_plant(4.0 * KPH) == pytest.approx(1.05)
  assert stop_end.trim_plant(20.0 * KPH) == pytest.approx(0.83) and stop_end.trim_plant_ahead(13.0 * KPH) == pytest.approx(0.81)
  t = stop_end.EndGapTrim()   # 13:50:33 on 2026-12-29: 9.9 kph, 8.2 m behind a standing lead, -1.03 asked, the car gave -0.73
  v = 9.9 * KPH
  need = -v * v / (2 * (8.2 - stop_end.TRIM_GAP)) / stop_end.trim_plant(v)
  assert need == pytest.approx(-1.05, abs=0.01)   # a little firmer than asked; one share of 0.90 said -0.87 and eased
  assert trim_run(t, -1.03, 9.9, 8.2, n=300) == pytest.approx(need, abs=0.01)


def test_glide_is_never_firmer_than_the_given_command_and_goes_back_when_more_is_needed():
  g = GlideIn()
  glide_arm(g)
  for _ in range(200):
    g.update(-1.1, 6.7 * KPH, 9.9, 0.0)
  light = g.update(-1.1, 6.7 * KPH, 9.9, 0.0)
  assert g.update(-0.15, 6.7 * KPH, 9.9, 0.0) == pytest.approx(-0.15)     # the planner eases further: followed at once
  g.out = light
  # the gap closes: the given command is needed again -> back to it at the firm rate, then out of the way
  outs = [g.update(-1.1, 6.7 * KPH, 4.6, 0.0) for _ in range(200)]
  assert not g.armed
  vals = [o for o in outs if o is not None]
  assert all(0.0 < a - b <= GLIDE_RATE_FIRM * DT_CTRL + 1e-9 for a, b in pairwise(vals))
  assert min(vals) > -1.1 and outs[-1] is None


def test_glide_keeps_rolling_when_far_and_adds_nothing_in_the_last_moment():
  g = GlideIn()
  glide_arm(g, accel=-0.6, v=5.5 * KPH, gap=9.0)
  for _ in range(400):
    out = g.update(-0.6, 3.0 * KPH, 7.0, 0.0)              # walking pace, 3.5 m to go
  assert 0.0 < out <= GLIDE_ROLL_A
  for _ in range(300):
    out = g.update(-0.6, 3.0 * KPH, 4.5, 0.0)              # near now: braking again
  assert out < -0.05
  g.out = light = -0.20                                    # route 95, 15:08: eased to -0.20 when 2 kph is reached
  for _ in range(int(GLIDE_END_T / DT_CTRL)):
    assert g.update(-0.6, GLIDE_V_END - 0.05, 3.9, 0.0) == light      # kept: no rise before the car stands
  prev = light
  for _ in range(200):                                     # still rolling after all that time: slowly on to A_END
    out = g.update(-0.6, GLIDE_V_END - 0.05, 3.9, 0.0)
    assert 0.0 <= prev - out <= GLIDE_END_RATE * DT_CTRL + 1e-9
    prev = out
  assert out == pytest.approx(A_END)
  g.out = -0.55                                            # a firmer value is kept as well
  g.end_t = 0.0
  assert g.update(-0.6, GLIDE_V_END - 0.05, 3.9, 0.0) == -0.55


def test_glide_ends_when_the_lead_is_gone_or_the_planner_drives_on():
  g = GlideIn()
  glide_arm(g)
  for _ in range(200):
    g.update(-1.1, 6.7 * KPH, 9.9, 0.0)
  assert g.update(0.3, 6.7 * KPH, 9.9, 0.0) is None        # the planner accelerates: its command, at once
  g.reset()
  glide_arm(g)
  for _ in range(200):
    g.update(-1.1, 6.7 * KPH, 9.9, 0.0)
  out = g.update(-1.1, 6.7 * KPH, None, 0.0)               # lead dropped: back to the given command at the firm rate
  assert out is not None and not g.armed
  nxt = g.update(-1.1, 6.7 * KPH, None, 0.0)
  assert 0.0 < out - nxt <= GLIDE_RATE_FIRM * DT_CTRL + 1e-9


def test_glide_counts_what_a_rolling_lead_still_travels():
  g = GlideIn()
  for _ in range(100):
    assert g.update(-0.9, 10 * KPH, 8.0, 0.0) is None
  out = None
  for _ in range(100):
    out = g.update(-0.9, 10 * KPH, 8.0, 2.0)               # the lead rolls on 1.33 m: the stop would end 4.5 m back
  assert out is not None and g.armed



def test_the_low_speed_share_fades_for_a_firm_request():
  m = stop_end.mid_brake_add    # owner 2026-12-30 20:59: -2.05 asked at 14 - 7 kph became -2.37
  v = 11.0 * KPH
  base = lambda a: a - (stop_end.LOW_MORE - stop_end.LOW_EASE)
  assert m(-1.0, v) == pytest.approx(base(-1.0 * (1 + stop_end.LOW_GIVE)))      # an ordinary stop: as before
  assert m(-1.5, v) == pytest.approx(base(-1.5 * (1 + stop_end.LOW_GIVE)))
  assert m(-2.05, v) == pytest.approx(base(-2.05))                                # firm: the request itself
  assert m(-1.75, v) == pytest.approx(base(-1.75 * (1 + stop_end.LOW_GIVE / 2)))
  prev = 0.0
  for i in range(10, 300):                                                        # firmer in never gives lighter out
    out = m(-i * 0.01, v)
    assert out <= prev + 1e-9
    prev = out
