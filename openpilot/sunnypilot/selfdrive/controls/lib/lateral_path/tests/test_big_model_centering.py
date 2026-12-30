from types import SimpleNamespace as N

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.big_model_centering import InsidePullOut, tightness_bias, \
  CAP, CAP_FRAC, DEADBAND, GAIN, HOLD_T, TAU

DT = 0.01
KPH = 1 / 3.6


def mv(d_left, d_right, p_left=0.95, p_right=0.95):
  line = lambda y: N(y=[y])
  return N(laneLines=[line(-5.), line(-d_left), line(d_right), line(5.)], laneLineProbs=[0.5, p_left, p_right, 0.5])


def settle(p, k, v, model, allowed=True, t=5.0):
  out = k
  for _ in range(int(t / DT)):
    out = p.update(k, v, model, allowed)
  return out


def test_tightness_bias_schedule():
  v = 45 * KPH
  assert tightness_bias(0.7 / v ** 2, v) == 0.0                       # gentle: nothing
  assert tightness_bias(-1.15 / v ** 2, v) == pytest.approx(0.03)     # half way, either direction
  assert tightness_bias(2.4 / v ** 2, v) == pytest.approx(0.06)       # tight: the full 6 %
  assert tightness_bias(2.4 / (70 * KPH) ** 2, 70 * KPH) == pytest.approx(0.03)
  assert tightness_bias(2.4 / (85 * KPH) ** 2, 85 * KPH) == 0.0       # fast: nothing


def test_pull_out_takes_lateral_accel_off_in_proportion():
  v = 45 * KPH
  k = -2.2 / v ** 2                                                    # left curve
  p = InsidePullOut(DT)
  out = settle(p, k, v, mv(1.2, 2.2))                                  # 0.5 m left of centre = inside
  assert out * v ** 2 == pytest.approx(-2.2 + GAIN * (0.5 - DEADBAND), abs=0.01)
  out = settle(InsidePullOut(DT), k, v, mv(0.3, 3.2))                  # 1.45 m inside: the cap
  assert out * v ** 2 == pytest.approx(-2.2 + CAP, abs=0.01)
  k = 1.0 / v ** 2                                                     # right curve, 1 m inside (to the right)
  out = settle(InsidePullOut(DT), k, v, mv(2.7, 0.7))
  assert out * v ** 2 == pytest.approx(1.0 - CAP_FRAC * 1.0, abs=0.01)  # share-of-the-request cap, and still a right turn


def test_never_turns_in_more():
  v = 45 * KPH
  for k in (-2.2 / v ** 2, 2.2 / v ** 2):
    for model in (mv(1.7, 1.7), mv(2.6, 0.8), mv(0.8, 2.6)):           # centred, right of centre, left of centre
      out = settle(InsidePullOut(DT), k, v, model)
      assert abs(out) <= abs(k) + 1e-12 and out * k > 0
  out = settle(InsidePullOut(DT), -2.2 / v ** 2, v, mv(2.6, 0.8))      # on the OUTSIDE of a left curve: untouched
  assert out == pytest.approx(-2.2 / v ** 2)


@pytest.mark.parametrize("model", [mv(0.3, 3.2, p_left=0.5), mv(0.3, 3.2, p_right=0.1), mv(0.3, 2.2), mv(0.3, 4.5), None])
def test_does_nothing_on_lines_it_cannot_trust(model):
  v = 45 * KPH
  k = -2.2 / v ** 2
  assert settle(InsidePullOut(DT), k, v, model) == k


def test_does_nothing_when_not_allowed_on_straights_or_fast():
  v = 45 * KPH
  assert settle(InsidePullOut(DT), -2.2 / v ** 2, v, mv(0.3, 3.2), allowed=False) == -2.2 / v ** 2
  assert settle(InsidePullOut(DT), -0.3 / v ** 2, v, mv(0.3, 3.2)) == -0.3 / v ** 2
  v = 90 * KPH
  assert settle(InsidePullOut(DT), -2.2 / v ** 2, v, mv(0.3, 3.2)) == -2.2 / v ** 2


def test_comes_in_and_goes_out_without_a_step():
  v = 45 * KPH
  k = -2.2 / v ** 2
  p = InsidePullOut(DT)
  a = [p.update(k, v, mv(0.3, 3.2), True) * v ** 2 for _ in range(int((HOLD_T + 3 * TAU) / DT))]
  assert a[int(HOLD_T / DT) - 2] == pytest.approx(-2.2)                 # nothing before the lines have held
  b = [p.update(k, v, mv(0.3, 3.2, p_left=0.2), True) * v ** 2 for _ in range(int(4 * TAU / DT))]  # a line is lost
  steps = [abs(y - x) for x, y in zip(a + b, (a + b)[1:])]
  assert max(steps) <= CAP * DT / TAU + 1e-9
  assert b[-1] == pytest.approx(-2.2, abs=0.01)


def test_inside_line_alone_with_the_remembered_lane_width():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.big_model_centering import WIDTH_KEEP_T
  v = 40 * KPH
  k = -1.6 / v ** 2                                                    # left curve
  p = InsidePullOut(DT)
  settle(p, 0.0, v, mv(1.55, 1.55), t=3.0)                             # straight, both lines: 3.1 m lane remembered
  out = settle(p, k, v, mv(0.75, 2.4, p_right=0.4), t=4.0)             # outside line lost, 0.8 m inside by the left line
  assert out * v ** 2 == pytest.approx(-1.6 + min(GAIN * (0.8 - DEADBAND), 0.25 * 1.6), abs=0.01)   # at the 25 % cap
  out = settle(p, k, v, mv(0.75, 2.4, p_right=0.4), t=WIDTH_KEEP_T)    # the width is too old by now: fades out
  assert out == pytest.approx(k, rel=1e-3)
  # the same in a right curve with the right line; the OUTSIDE line alone is never used
  p = InsidePullOut(DT)
  settle(p, 0.0, v, mv(1.55, 1.55), t=3.0)
  out = settle(p, -k, v, mv(2.4, 0.75, p_left=0.4), t=4.0)
  assert out * v ** 2 == pytest.approx(1.6 - min(GAIN * (0.8 - DEADBAND), 0.25 * 1.6), abs=0.01)
  p = InsidePullOut(DT)
  settle(p, 0.0, v, mv(1.55, 1.55), t=3.0)
  assert settle(p, k, v, mv(0.75, 2.4, p_left=0.4), t=4.0) == k        # left curve, only the right line seen
  assert settle(p, k, v, mv(1.5, 2.4, p_right=0.4), t=4.0) == k        # inside line alone, car centred: untouched


def test_a_gentle_fast_bend_is_covered_too():
  # owner 2026-12-30, bookmark 22:38:58: 77 km/h, a left bend asking 0.6 m/s^2, the camera 0.16 m inside for 10 s
  v = 77 * KPH
  k = -0.6 / v ** 2
  out = settle(InsidePullOut(DT), k, v, mv(1.40, 1.72))
  assert out * v ** 2 == pytest.approx(-0.6 + GAIN * (0.16 - DEADBAND), abs=0.005)
  assert settle(InsidePullOut(DT), k, v, mv(1.47, 1.65)) == pytest.approx(k)                 # 0.09 m: inside the dead band
  assert settle(InsidePullOut(DT), -0.2 / v ** 2, v, mv(1.40, 1.72)) == pytest.approx(-0.2 / v ** 2)   # a straight: not its part
  assert settle(InsidePullOut(DT), -0.6 / (95 * KPH) ** 2, 95 * KPH, mv(1.40, 1.72)) == pytest.approx(-0.6 / (95 * KPH) ** 2)  # fast: none


def test_straight_centre_pulls_towards_the_lane_centre_in_proportion():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path import big_model_centering as b
  v = 45 * KPH
  right = settle(b.StraightCentre(DT), 0.0, v, mv(1.85, 1.45))                # 0.20 m right of the centre
  assert right * v ** 2 == pytest.approx(-b.STRAIGHT_GAIN * (0.20 - b.STRAIGHT_DEADBAND))   # negative = to the left
  left = settle(b.StraightCentre(DT), 0.0, v, mv(1.45, 1.85))
  assert left == pytest.approx(-right)
  assert settle(b.StraightCentre(DT), 0.0, v, mv(1.69, 1.61)) == 0.0          # inside the deadband
  far = settle(b.StraightCentre(DT), 0.0, v, mv(2.3, 1.2))
  assert far * v ** 2 == pytest.approx(-b.STRAIGHT_CAP)                       # capped


def test_straight_centre_only_on_slow_straights_with_trusted_lines():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path import big_model_centering as b
  m = mv(1.85, 1.45)
  for v in (20 * KPH, 85 * KPH, 110 * KPH):
    assert settle(b.StraightCentre(DT), 0.0, v, m) == 0.0
  v = 45 * KPH
  k = 0.7 / v ** 2                                                            # in a curve: the pull-out's business
  assert settle(b.StraightCentre(DT), k, v, m) == k
  assert settle(b.StraightCentre(DT), 0.0, v, m, allowed=False) == 0.0
  assert settle(b.StraightCentre(DT), 0.0, v, mv(1.85, 1.45, p_right=0.5)) == 0.0
  assert settle(b.StraightCentre(DT), 0.0, v, mv(2.6, 2.2)) == 0.0            # not a lane
  assert settle(b.StraightCentre(DT), 0.0, v, None) == 0.0
  half = settle(b.StraightCentre(DT), 0.0, 75 * KPH, m)                       # fading out towards 80 km/h
  assert half * (75 * KPH) ** 2 == pytest.approx(-0.5 * b.STRAIGHT_GAIN * 0.15)


def test_straight_centre_moves_without_a_step():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path import big_model_centering as b
  p, v, m = b.StraightCentre(DT), 45 * KPH, mv(2.3, 1.2)
  prev, seen = 0.0, []
  for i in range(int(6 / DT)):
    out = p.update(0.0, v, m if i < 300 else None, i < 300) * v ** 2          # the lines are lost after 3 s
    assert abs(out - prev) <= b.STRAIGHT_JERK * DT + 1e-9
    prev = out
    seen.append(out)
  assert seen[int(b.HOLD_T / DT) - 2] == 0.0 and min(seen) == pytest.approx(-b.STRAIGHT_CAP) and seen[-1] == 0.0


def test_outside_relief_gives_the_bias_back_in_proportion():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.big_model_centering import OutsideRelief
  v = 46 * KPH
  k = -2.3 / v ** 2                                                    # left curve: right = outside
  biased = k * 0.89

  def run(model, allowed=True, kk=k, bb=biased):
    r, out = OutsideRelief(DT), bb
    for _ in range(int(5.0 / DT)):
      out = r.update(bb, kk, v, model, allowed)
    return out

  assert run(mv(1.7, 1.7)) == biased                                   # centred: nothing
  assert run(mv(1.2, 2.2)) == biased                                   # inside: nothing
  assert run(mv(1.78, 1.62)) == biased                                 # 0.08 m outside: within the deadband
  assert run(mv(1.9, 1.5)) == pytest.approx(biased + 0.5 * (k - biased), rel=1e-3)   # 0.20 m outside: half (0.10-0.30 since 2026-12-30)
  assert run(mv(2.0, 1.4)) == pytest.approx(k, rel=1e-3)               # 0.30 m outside: all of it
  assert run(mv(2.2, 1.2)) == pytest.approx(k, rel=1e-3)               # 0.50 m outside: never past the model
  assert run(mv(2.6, 0.8)) == pytest.approx(k, rel=1e-3)
  assert run(mv(2.2, 1.2), allowed=False) == biased                    # driver steering / blinker
  assert run(mv(2.2, 1.2, p_right=0.4)) == biased                      # outside line not trusted, no width remembered
  assert run(mv(1.2, 2.2), kk=-k, bb=-biased) == pytest.approx(-k, rel=1e-3)         # right curve: left = outside
  ks = -0.3 / v ** 2
  assert run(mv(2.2, 1.2), kk=ks, bb=ks * 0.9) == ks * 0.9             # straight / gentle bend: nothing


def test_outside_relief_uses_the_outside_line_with_a_remembered_width():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.big_model_centering import OutsideRelief
  v = 46 * KPH
  k = -2.3 / v ** 2
  biased = k * 0.89
  r = OutsideRelief(DT)
  for _ in range(200):
    r.update(biased, k, v, mv(1.7, 1.7), True)                         # both lines: width 3.4 remembered
  out = biased
  for _ in range(500):
    out = r.update(biased, k, v, mv(2.4, 1.2, p_left=0.35), True)      # inside line lost, outside line 1.2 m: 0.5 m out
  assert out == pytest.approx(k, rel=1e-3)
  for _ in range(int(12.0 / DT)):
    out = r.update(biased, k, v, mv(2.4, 1.2, p_left=0.35), True)      # the remembered width expires
  assert out == pytest.approx(biased, rel=1e-3)


def test_outward_keep_takes_the_bias_back_as_the_model_asks_more():
  # owner 2026-12-30 20:19: 91 km/h, the model asked 1.6 m/s^2, 85 % was sent and the car sat 0.12-0.19 m outside
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.big_model_centering import outward_keep
  for kph in (40., 60., 79., 91., 110.):
    v = kph * KPH
    for a in (0.0, 0.3, 0.8):
      assert outward_keep(a / v ** 2, v) == 1.0                          # straights and gentle curves: as before, any speed
    assert outward_keep(2.4 / v ** 2, v) == 0.0 and outward_keep(-3.1 / v ** 2, v) == 0.0   # a firm request: the model's own
  v = 91 * KPH
  assert outward_keep(1.6 / v ** 2, v) == pytest.approx(0.70)             # 15.5 % -> 10.9 %
  assert outward_keep(-1.2 / v ** 2, v) == pytest.approx(0.85)            # either direction
  v = 85 * KPH
  assert outward_keep(1.6 / v ** 2, v) == pytest.approx(0.85)             # fading in from 80 km/h
  v = 60 * KPH
  assert outward_keep(1.6 / v ** 2, v) == 1.0 and outward_keep(1.8 / v ** 2, v) == 1.0   # below 80 km/h unchanged up to 1.8
  assert outward_keep(2.1 / v ** 2, v) == pytest.approx(0.5)
  prev = 1.0
  for i in range(0, 320):                                                # no step anywhere
    k = outward_keep(i * 0.01 / v ** 2, v)
    assert prev - 0.02 <= k <= prev
    prev = k


def test_inside_lean_only_around_55_on_the_dash_and_only_in_curves():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.big_model_centering import inside_lean, LEAN_FRAC
  true = lambda dial: (dial - 2.23) / 1.0677 * KPH
  k = lambda a, v: a / v ** 2
  assert inside_lean(k(1.5, true(55)), true(55)) == pytest.approx(LEAN_FRAC, abs=1e-3) == pytest.approx(0.01, abs=1e-3)
  assert inside_lean(k(-2.6, true(55)), true(55)) == pytest.approx(LEAN_FRAC, abs=1e-3)      # either direction, firm too
  for dial in (30, 40, 50, 60, 70, 90, 110):                                               # every other speed: none
    assert inside_lean(k(1.5, true(dial)), true(dial)) == pytest.approx(0.0, abs=2.5e-3)
  assert 0.0 < inside_lean(k(1.5, true(52.5)), true(52.5)) < LEAN_FRAC
  assert inside_lean(k(0.2, true(55)), true(55)) == 0.0                                    # a straight


def fork_model(path40=0.0, lead_y=0.0, lead_x=40.0, lead_prob=0.99, p=0.95, bend40=0.0, frame=[0]):
  """a straight 3.3 m lane (+ y right); the path leans path40 at 40 m, the lead sits lead_y off the centre"""
  from types import SimpleNamespace as NS
  frame[0] += 1
  xs = [0., 20., 40., 60., 80.]
  bend = [bend40 * (x / 40.) ** 2 for x in xs]
  line = lambda y0: NS(x=xs, y=[y0 + b for b in bend])
  return NS(frameId=frame[0], laneLines=[line(-4.9), line(-1.65), line(1.65), line(4.9)], laneLineProbs=[0.5, p, p, 0.5],
            position=NS(x=xs, y=[path40 * (x / 40.) ** 2 + b for x, b in zip(xs, bend, strict=True)]),
            leadsV3=[NS(prob=lead_prob, x=[lead_x], y=[lead_y])])


def test_lead_follow_guard_takes_the_lean_after_a_leaving_lead_off():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.big_model_centering import LeadFollowGuard, GUARD_DB, GUARD_L
  v = 68 * KPH
  g = LeadFollowGuard(DT)
  k = 0.2 / v ** 2                                                       # the model turns right after the lead
  out = g.update(k, k, v, fork_model(path40=0.63, lead_y=0.7), True)     # 22:17:16.4 of route bf
  assert out == pytest.approx(k - 2 * (0.63 - GUARD_DB) / GUARD_L ** 2)
  assert (k - out) * v ** 2 == pytest.approx(0.147, abs=0.01)
  # nothing: the lead in the middle, the lead on the other side, a small lean, no lead, lines not trusted, slow, a bend
  for m in (fork_model(0.63, 0.1), fork_model(0.63, -0.7), fork_model(0.25, 0.7), fork_model(0.63, 0.7, lead_prob=0.2),
            fork_model(0.63, 0.7, p=0.5), fork_model(0.63, 0.7, bend40=1.2)):
    assert LeadFollowGuard(DT).update(k, k, v, m, True) == k
  assert LeadFollowGuard(DT).update(k, k, 45 * KPH, fork_model(0.63, 0.7), True) == k
  assert LeadFollowGuard(DT).update(k, k, v, fork_model(0.63, 0.7), False) == k        # blinker / hand / lane change
  assert LeadFollowGuard(DT).update(-k, -k, v, fork_model(-0.63, -0.7), True) == pytest.approx(-out)   # to the left alike


def test_lead_follow_guard_holds_through_lost_lines_and_lets_go_without_a_step():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.big_model_centering import LeadFollowGuard, GUARD_HOLD_A, \
    GUARD_HOLD_T, GUARD_RELEASE
  v = 68 * KPH
  g = LeadFollowGuard(DT)
  k0 = 0.0
  ref = g.update(k0, k0, v, fork_model(0.63, 0.7), True)                 # acted once on trusted lines
  k = 0.35 / v ** 2                                                      # then the lines go and the model turns right
  outs = [g.update(k, k, v, fork_model(0.63, 0.7, p=0.1), True) for _ in range(int((GUARD_HOLD_T + 3.0) / DT))]
  hold = outs[:int(GUARD_HOLD_T / DT) - 1]
  assert max(hold) * v ** 2 == pytest.approx(ref * v ** 2 + GUARD_HOLD_A, abs=1e-3)   # held within the band
  assert max(abs(b - a) for a, b in zip(outs, outs[1:], strict=False)) * v ** 2 <= GUARD_RELEASE * DT + 1e-6   # no step
  assert outs[-1] == k                                                   # and the model's own request again
  # lines back and trusted with nothing to take off: over at once
  g = LeadFollowGuard(DT)
  g.update(k0, k0, v, fork_model(0.63, 0.7), True)
  g.update(k, k, v, fork_model(0.63, 0.7, p=0.1), True)
  assert g.update(k, k, v, fork_model(0.0, 0.0), True) == k
