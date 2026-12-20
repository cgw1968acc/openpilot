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
  assert out * v ** 2 == pytest.approx(-1.6 + GAIN * (0.8 - DEADBAND), abs=0.01)
  out = settle(p, k, v, mv(0.75, 2.4, p_right=0.4), t=WIDTH_KEEP_T)    # the width is too old by now: fades out
  assert out == pytest.approx(k, rel=1e-3)
  # the same in a right curve with the right line; the OUTSIDE line alone is never used
  p = InsidePullOut(DT)
  settle(p, 0.0, v, mv(1.55, 1.55), t=3.0)
  out = settle(p, -k, v, mv(2.4, 0.75, p_left=0.4), t=4.0)
  assert out * v ** 2 == pytest.approx(1.6 - GAIN * (0.8 - DEADBAND), abs=0.01)
  p = InsidePullOut(DT)
  settle(p, 0.0, v, mv(1.55, 1.55), t=3.0)
  assert settle(p, k, v, mv(0.75, 2.4, p_left=0.4), t=4.0) == k        # left curve, only the right line seen
  assert settle(p, k, v, mv(1.5, 2.4, p_right=0.4), t=4.0) == k        # inside line alone, car centred: untouched
