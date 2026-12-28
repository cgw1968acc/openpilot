# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import numpy as np
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.tncr1_long.end_force_limit import EndForceLimit, HOLD_RATE, POST_T, \
  SETTLE_MIN, SETTLE_MAX, V_LINE, CEIL_BP, \
  END_FIRM_RATE, END_GAP_MIN

import pytest

END_ACCEL = -0.34   # dpcr's end value: the dpcr tests below run on it (fixture); dppb's own -0.32 has its test at the end
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.tncr1_long import end_force_limit as _efl


@pytest.fixture(autouse=True)
def _dpcr_ceiling(monkeypatch, request):
  # the tests below are dpcr's: the ceiling cuts at once. dppb's Altis release rate has its own test at the end
  if 'altis' not in request.node.name:
    monkeypatch.setattr(_efl, 'END_RELEASE_RATE', 2.0)
    monkeypatch.setattr(_efl, 'END_RELEASE_TO_STOP', True)
    monkeypatch.setattr(_efl, 'CEIL_A', [-0.34, -0.36, -0.37, -0.37, -2.0])   # dpcr's line (dppb: -0.42 / -0.44 / -0.44)
    monkeypatch.setattr(_efl, 'END_ACCEL', -0.34)                             # dpcr's end (dppb: -0.32 from 1 km/h)



def ceil(kph):
  return float(np.interp(kph / 3.6, CEIL_BP, _efl.CEIL_A))


def test_line_from_2kph_to_minus_030():
  e = EndForceLimit()
  assert e.update(-0.92, 2.8 / 3.6, False, True) == ceil(2.8)    # above the 2 km/h line: the ceiling (-0.37, owner 10-22)
  assert e.update(-0.80, 2.0 / 3.6, False, True) == ceil(2.0)    # tncr: the ceiling (-0.60) caps it; a_line = -0.60
  out = e.update(-0.70, 1.0 / 3.6, False, True)                  # 18:51: -0.70 at 1.4 km/h asked -> ceiling -0.38
  assert abs(out - max(ceil(1.0), END_ACCEL + (ceil(2.0) - END_ACCEL) * 0.5)) < 1e-9
  assert e.update(-0.46, 0.01, False, True) >= END_ACCEL - 0.01 * 0.5 / V_LINE - 1e-9  # at the stop: ~-0.34
  assert e.update(-0.46, 0.0, False, True) == END_ACCEL


def test_lighter_passes_and_never_firmer_than_030_at_zero():
  e = EndForceLimit()
  e.update(-0.25, 2.5 / 3.6, False, True)
  assert e.update(-0.25, 1.0 / 3.6, False, True) == -0.25
  assert e.update(-2.5, 0.0, False, True) == END_ACCEL            # no exceptions


def test_standstill_continues_into_the_hold_without_a_step():
  e = EndForceLimit()
  e.update(-0.6, 2.0 / 3.6, False, True)
  assert EndForceLimit().update(-0.6, 0.0, False, True) == END_ACCEL
  assert e.update(-0.6, 0.0, False, True, -0.5) == END_ACCEL      # at the stop the line is back on END_ACCEL
  # owner 2026-11-09: the instant of the stop and the body's settle stay on END_ACCEL (the hold asks -1.2 at once)
  for _ in range(int(SETTLE_MIN / DT_CTRL) - 1):
    assert e.update(-1.2, 0.0, True, True, -0.5) == END_ACCEL      # still settling (body moving)
  out = e.update(-1.2, 0.0, True, True, 0.0)                      # settled after SETTLE_MIN: firms up at HOLD_RATE
  assert abs(out - (END_ACCEL - HOLD_RATE * DT_CTRL)) < 1e-9
  for _ in range(300):
    out = e.update(-1.2, 0.0, True, True)
  assert out == -1.2 and e.out is None
  assert e.update(0.5, 0.0, True, True) == 0.5                    # launch passes


def test_settle_ends_at_settle_max_even_if_the_body_still_moves():
  e = EndForceLimit()
  e.update(-0.6, 2.0 / 3.6, False, True)
  e.update(-0.6, 0.0, False, True, -0.5)
  outs = [e.update(-1.2, 0.0, True, True, -0.5) for _ in range(int(SETTLE_MAX / DT_CTRL) + 20)]
  n = int(SETTLE_MAX / DT_CTRL)
  assert all(o == END_ACCEL for o in outs[:n - 1])
  assert outs[-1] < END_ACCEL and abs((outs[-2] - outs[-1]) - HOLD_RATE * DT_CTRL) < 1e-9


def test_engaged_below_the_line():
  e = EndForceLimit()
  ceil15 = ceil(1.5)                                                      # tncr: the fixed ceiling caps -0.9 at 1.5 km/h
  assert abs(e.update(-0.9, 1.5 / 3.6, False, True) - ceil15) < 1e-9     # and the line is anchored there
  out = e.update(-0.9, 0.75 / 3.6, False, True)
  assert abs(out - max(ceil(0.75), END_ACCEL + (ceil15 - END_ACCEL) * 0.5)) < 1e-9
  assert e.update(-0.9, 0.0, False, True) == END_ACCEL


def test_stall_lets_the_line_go_and_reanchors():
  e = EndForceLimit()
  e.update(-0.6, 2.0 / 3.6, False, True, -0.5)
  assert e.update(-0.8, 1.5 / 3.6, False, True, -0.5) > -0.8      # on the line
  for _ in range(30):                                              # rolling at 1.5 km/h without slowing for 0.3 s
    out = e.update(-0.8, 1.5 / 3.6, False, True, 0.0)
  assert out == ceil(1.5)                                          # a stall is not the stop: the request passes - up to the
  e.update(-0.8, 1.4 / 3.6, False, True, -0.4)                     # ceiling (tncr: -0.49 at 1.5 km/h); then re-anchored there
  out = e.update(-0.8, 0.7 / 3.6, False, True, -0.4)
  assert abs(out - max(ceil(0.7), END_ACCEL + (ceil(1.5) - END_ACCEL) * 0.7 / 1.5)) < 1e-6
  assert e.update(-0.8, 0.0, False, True, -0.4) == END_ACCEL


def test_fixed_ceiling_from_5kph_caps_everything():  # tncr 2026-10-15 evening: -2.0 @5 -> -0.34 @0, no exceptions
  e = EndForceLimit()
  assert e.update(-2.7, 6.0 / 3.6, False, True) == -2.7                       # above 5 km/h: untouched
  # owner: 5 km/h may still need a firm brake; the last 1-0 km/h must be below -0.6, best -0.34
  # 2026-10-22 owner: 3 -0.37, 2 -0.37, 1 -0.36, 0 -0.34 (below 2 km/h the line from the 2 km/h anchor: 1 km/h -0.355)
  # the table itself (each point on its own: from one frame to the next the cut now comes off as a ramp, see below)
  for kph, want in ((5.0, -2.0), (4.0, -1.185), (3.0, -0.37), (2.0, -0.37), (1.0, -0.36), (0.0, END_ACCEL)):
    out = EndForceLimit().update(-2.7, kph / 3.6, False, True)
    assert abs(out - want) < 0.005, (kph, out)
  e2 = EndForceLimit()
  assert e2.update(-0.65, 5.0 / 3.6, False, True) == -0.65                    # an ordinary end (END curve) never touches it
  assert e2.update(-0.60, 3.5 / 3.6, False, True) == -0.60                    # -0.78 ceiling at 3.5 km/h
  assert EndForceLimit().update(-0.60, 3.0 / 3.6, False, True) == -0.37      # owner line from 3 km/h
  assert -0.60 < e2.update(-0.60, 3.0 / 3.6, False, True) < -0.37             # reached from 3.5 km/h: as a ramp
  e3 = EndForceLimit()                                                        # into the standstill hold without a step
  e3.update(-2.7, 1.0 / 3.6, False, True)
  assert e3.update(-2.7, 0.0, False, True, -0.5) == END_ACCEL
  assert e3.update(-1.2, 0.0, True, True) == END_ACCEL           # the stop itself: END_ACCEL (settle, owner 11-09)


def _arrive(e, a0, v0, decel, lead_d=None, lead_v=None, req=None):
  """a stop at a steady decel from v0 with a firm request; returns the outputs while moving"""
  v, d, outs, req = v0, lead_d, [], a0 if req is None else req
  e.update(a0, v0, False, True, -decel, lead_d=d, lead_v=lead_v)
  outs.append(e.sent)
  while v > 0.0:
    v = max(v - decel * DT_CTRL, 0.0)
    if d is not None:
      d -= v * DT_CTRL
    outs.append(e.update(req, v, False, True, -decel, lead_d=d, lead_v=lead_v))
  return outs


def test_hot_arrival_is_released_as_a_ramp_back_onto_the_end_value():
  # tncr 2026-10-28, route bb 09:17:46: arriving at 5.4 km/h with -2.26 the table cut it to -0.38 in 0.4 s, the brake let
  # go and the creep rolled the car toward the lead. Now the cut comes off as a ramp, just fast enough to be on
  # END_ACCEL as the wheels stop (no step, no jolt at the stop).
  outs = _arrive(EndForceLimit(), -2.26, 6.0 / 3.6, 2.0)
  steps = np.diff(outs)
  assert np.all(steps >= -1e-9)                                     # only ever lighter on the way in
  assert max(steps) < 0.1                                           # no step (the table alone dropped 1.6 in a frame)
  assert abs(outs[-1] - END_ACCEL) < 0.02                           # on the end value at the stop
  assert outs[1] < -2.0                                             # still firm right after crossing 5 km/h


def test_ordinary_stop_is_unchanged():
  # an ordinary end arrives at ~-0.6..-0.7 and is taken to -0.37 by the table slower than _efl.END_RELEASE_RATE anyway
  a, b = EndForceLimit(), EndForceLimit()
  v = 5.0 / 3.6
  for i in range(200):
    req = -0.7 + 0.33 * min(i / 50.0, 1.0)
    old = float(np.interp(v, CEIL_BP, _efl.CEIL_A))
    out = b.update(req, v, False, True, -0.6, lead_d=6.0, lead_v=0.0)
    if v >= V_LINE:
      assert abs(out - max(req, old)) < 1e-9
    v = max(v - 0.6 * DT_CTRL, 0.0)
    if v == 0.0:
      break
  assert _efl.END_RELEASE_RATE >= 0.74                                   # route bb 09:21:53: the table's own release, 0.74 m/s^3


def test_creep_toward_a_stopped_lead_is_held_gradually():
  # rolling at 2 km/h, not slowing, 2.6 m behind a stopped lead, the plan asking -0.8: the table would cut it to -0.37;
  # the need to stop END_GAP_MIN short keeps (and gradually builds) what the state needs instead
  e = EndForceLimit()
  v, d = 2.0 / 3.6, 2.6
  e.update(-0.37, v, False, True, 0.1, lead_d=d, lead_v=0.0)
  outs = []
  for _ in range(100):
    d -= v * DT_CTRL
    outs.append(e.update(-0.8, v, False, True, 0.1, lead_d=d, lead_v=0.0))
  assert min(outs) < -0.45                                          # firmer than the table's -0.37
  assert min(outs) >= -0.8                                          # never firmer than the plan
  assert np.all(np.diff(outs) >= -END_FIRM_RATE * DT_CTRL - 1e-9)   # built gradually
  assert d > END_GAP_MIN - 0.5


def test_rebound_right_after_the_stop_keeps_the_hold():
  # dpcr 2026-11-08, route f3 23:58:49.6: stopped on -0.35, the rebound + creep rolled the car at 0.45-1.2 km/h and the
  # end ceiling put the request back to -0.35 -> 0.7 m creep. Now the hold keeps firming through it
  e = EndForceLimit()
  e.update(-0.6, 2.0 / 3.6, False, True)
  e.update(-0.6, 0.0, False, True, -0.5)
  for _ in range(30):                                   # 0.3 s standing: settling on END_ACCEL (owner 11-09)
    out = e.update(-1.2, 0.0, True, True)
    assert out == END_ACCEL
  held = out
  for _ in range(30):                                   # rolls again at 1 km/h, standstill flag off: firms at once
    out2 = e.update(-1.2, 1.0 / 3.6, False, True, 0.9)
    assert out2 <= held + 1e-9                          # never back toward the end ceiling
    held = out2
  assert abs(out2 - (END_ACCEL - 30 * HOLD_RATE * DT_CTRL)) < 1e-6
  # a real launch (request >= 0) ends it at once
  assert e.update(0.4, 1.0 / 3.6, False, True) == 0.4
  # after POST_T a roll is a roll again (the ceiling applies)
  e = EndForceLimit()
  e.update(-0.6, 0.0, True, True)
  for _ in range(int(POST_T / DT_CTRL) + 5):
    e.update(-1.2, 0.0, True, True)
  assert e.update(-1.2, 1.0 / 3.6, False, True, 0.2) >= -0.37


def test_altis_cut_request_comes_off_slowly_and_is_not_hurried_to_the_stop(monkeypatch):
  # dppb 2026-11-20: the optional slow release for the Altis (off by default): a request the ceiling cuts comes off at
  # 0.5 m/s^3 and is not hurried to be on the end value by the stop
  from openpilot.common.realtime import DT_CTRL
  monkeypatch.setattr(_efl, 'END_RELEASE_RATE', 0.5)
  monkeypatch.setattr(_efl, 'END_RELEASE_TO_STOP', False)
  efl = _efl.EndForceLimit()
  out = efl.update(-1.2, 6.0 / 3.6, False, True, -1.2)
  assert out == -1.2                                   # above the ceiling's speed: as asked
  prev = out
  for _ in range(40):                                  # 0.4 s at 2.9 km/h, slowing 1 m/s^2: the line is about -0.37
    out = efl.update(-1.2, 2.9 / 3.6, False, True, -1.0)
    assert prev - 1e-9 <= out <= prev + 0.5 * DT_CTRL + 1e-9
    prev = out
  assert -1.2 < out < -0.95                            # 0.2 firmer-to-lighter in 0.4 s: no cut to -0.37
  light = _efl.EndForceLimit()
  assert light.update(-0.2, 2.9 / 3.6, False, True, -0.2) == -0.2


def test_altis_low_speed_line_is_firm_enough_to_hold_the_car():
  # dppb 2026-11-20 (routes 000001da/db): -0.36 / -0.37 at 1-3 km/h let the Altis speed up again after the release
  # (19:25:50: rolled 3.77 -> 1.92 m), so 2-3 km/h stays -0.44. Owner 11-20: the very end is held at -0.32 and only
  # releases - from 1 km/h down the ceiling is -0.32 flat
  assert _efl.CEIL_A == [-0.32, -0.40, -0.52, -0.65, -2.0] and _efl.CEIL_A[0] == _efl.END_ACCEL
  for kph, want in ((3.0, -0.65), (2.0, -0.52), (1.0, -0.40), (0.0, -0.32)):
    out = _efl.EndForceLimit().update(-2.0, kph / 3.6, False, True)
    assert abs(out - want) < 0.011, (kph, out)
  assert _efl.EndForceLimit().update(-0.30, 2.0 / 3.6, False, True) == -0.30   # a ceiling only: lighter stays lighter


# --- the release at the very end (REL_*, owner 2026-12-16) ---
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.tncr1_long import end_force_limit as _EFL


@pytest.fixture(autouse=True)
def _release_only_in_its_own_tests(request, monkeypatch):
  """the tests above are about the ceiling / line / settle / hold and call update() without the car's real decel
  (a_ego defaults to -1.0, i.e. 'stops within 0.6 s' at 2 km/h): the release at the very end is tested below"""
  if not request.node.name.startswith(('test_release', 'test_no_release')):
    monkeypatch.setattr(_EFL, 'REL_ENABLED', False)
  else:
    monkeypatch.setattr(_EFL, 'REL_ENABLED', True)   # shipped OFF since the first road drive; the mechanism is still tested


def _stop_run(decel=0.5, v0=6.0 / 3.6, lead_d=4.0, still_after=3.0, plan=None, stall_at=None):
  """a car slowing at `decel` from v0 on the request plan(v); returns [(t_to_wheel_stop, v, request_in, out)]"""
  e = _EFL.EndForceLimit(); dt = _EFL.DT_CTRL; v = v0; rows = []; t = 0.0; t_stop = None
  plan = plan or (lambda v: float(np.interp(v, _EFL.CEIL_BP, _EFL.CEIL_A)))
  while t_stop is None or t - t_stop < still_after:
    a = -decel if v > 0 else 0.0
    if stall_at is not None and v <= stall_at:
      a = 0.0   # the car does not slow any more
    still = v <= 0.0
    out = e.update(plan(v), v, still, True, a, lead_d=lead_d, lead_v=0.0)
    rows.append((t, v, plan(v), out, still))
    v = max(v + a * dt, 0.0); t += dt
    if still and t_stop is None:
      t_stop = t
    if stall_at is not None and t > 6.0:
      break
  return rows, t_stop


def test_release_opens_at_the_lead_time_before_the_wheel_stop_and_not_before():
  rows, t_stop = _stop_run(decel=0.5)
  first = next(t for t, v, a, o, s in rows if o > a + 0.02)
  assert abs((t_stop - first) - _EFL.REL_LEAD_T) < 0.03                 # 0.7 s before the wheels stop
  before = [(a, o) for t, v, a, o, s in rows if t < first - 1e-9]
  assert all(abs(o - a) < 0.02 for a, o in before)                      # the force is held as asked until then
  at_stop = [o for t, v, a, o, s in rows if abs(t - t_stop) < 0.006][0]
  assert abs(at_stop - _EFL.REL_A) < 1e-6                               # released when the wheels stop
  # a lighter stop releases at a lower speed (same time before the stop)
  rows2, t2 = _stop_run(decel=0.3)
  first2 = next(t for t, v, a, o, s in rows2 if o > a + 0.02)
  assert abs((t2 - first2) - _EFL.REL_LEAD_T) < 0.03


def test_release_only_eases_then_the_end_value_returns_after_the_wheels_stand():
  rows, t_stop = _stop_run(decel=0.5)
  moving = [o for t, v, a, o, s in rows if not s]
  i0 = next(i for i, (t, v, a, o, s) in enumerate(rows) if o > a + 0.02)
  rel = [o for t, v, a, o, s in rows[i0:] if not s]
  assert all(b >= a_ - 1e-9 for a_, b in zip(rel, rel[1:]))             # while the wheels turn: never firmer again
  assert max(moving) <= _EFL.REL_A + 1e-9
  kept = [o for t, v, a, o, s in rows if s and t - t_stop < _EFL.REL_AFTER_T - 0.06]
  assert all(abs(o - _EFL.REL_A) < 1e-6 for o in kept)                  # kept REL_AFTER_T after the wheel stop
  later = [o for t, v, a, o, s in rows if t - t_stop > _EFL.REL_AFTER_T + 0.3]
  assert later and all(o <= _EFL.END_ACCEL + 1e-6 for o in later)      # then the end value / the hold as before
  back = [o for t, v, a, o, s in rows if s]
  assert all(b_ - a_ <= 1e-9 for a_, b_ in zip(back[int(_EFL.REL_AFTER_T / _EFL.DT_CTRL) + 2:], back[int(_EFL.REL_AFTER_T / _EFL.DT_CTRL) + 3:]))


def test_no_release_when_short_behind_the_lead_or_switched_off(monkeypatch):
  rows, _ = _stop_run(decel=0.5, lead_d=2.4)
  assert all(o <= a + 0.02 for t, v, a, o, s in rows if not s)
  monkeypatch.setattr(_EFL, 'REL_ENABLED', False)
  rows, _ = _stop_run(decel=0.5)
  assert all(o <= max(a, _EFL.END_ACCEL) + 0.02 for t, v, a, o, s in rows)


def test_release_is_given_up_when_the_car_does_not_stop():
  rows, _ = _stop_run(decel=0.5, stall_at=0.6 / 3.6)                    # keeps rolling at 0.6 km/h
  i0 = next(i for i, (t, v, a, o, s) in enumerate(rows) if o > a + 0.02)
  t0 = rows[i0][0]
  late = [(a, o) for t, v, a, o, s in rows if t - t0 > _EFL.REL_MAX_T + 0.3]
  assert late and all(o <= a + 0.02 for a, o in late)                   # back on the request within REL_MAX_T + a moment


def test_release_is_shipped_switched_off():
  import importlib
  assert importlib.reload(_EFL).REL_ENABLED is False
