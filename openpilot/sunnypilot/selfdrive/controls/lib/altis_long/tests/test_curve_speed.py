from types import SimpleNamespace as N

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.altis_long import curve_speed as CS

T = np.array([0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0])


def model(v, k_at=None, k=0.0):
  """constant speed v; curvature k from time k_at on (None: straight)"""
  yaw = np.array([v * k if (k_at is not None and t >= k_at) else 0.0 for t in T])
  return N(orientationRate=N(z=list(yaw)), velocity=N(x=[v] * len(T)), position=N(x=list(v * T), t=list(T)))


def test_straight_is_untouched():
  c = CS.CurveSpeed(0.05)
  for _ in range(100):
    assert c.update(model(20.0), 20.0, 22.0) == 22.0


def test_sharp_curve_ahead_lowers_the_target_gently_and_rises_back():
  c = CS.CurveSpeed(0.05)
  v = 59 / 3.6
  out = c.update(model(v, 4.0, 1 / 65), v, 70 / 3.6)          # R 65 m 4 s ahead (route 1a7 21:45)
  v_req = np.sqrt(CS.LAT_MAX * 65)
  assert v_req < out < v                                       # lower, but the gentle carry-back leaves it above v_req
  low = out
  for _ in range(20):
    out = c.update(model(v), v, 70 / 3.6)                      # curve passed
  assert out > low and out <= low + CS.RISE * 20 * 0.05 + 1e-9  # rises at RISE
  for _ in range(400):
    out = c.update(model(v), v, 70 / 3.6)
  assert out == 70 / 3.6 and c.v_target is None


def test_floor_and_low_speed():
  c = CS.CurveSpeed(0.05)
  assert c.update(model(15.0, 0.0, 1 / 20), 15.0, 20.0) == CS.V_FLOOR   # never below the floor
  c = CS.CurveSpeed(0.05)
  assert c.update(model(10.0, 0.0, 1 / 20), 10.0, 20.0) == 20.0        # below V_ACTIVE: off


# --- the lane lines' curvature next to the path's (2026-12-16) ---
LX = np.array([192.0 * (i / 32.0) ** 2 for i in range(33)])


def with_lines(m, k_left, k_right, x0=30.0, probs=(0.9, 0.9)):
  """lane lines that are straight to x0 and bend with curvature k_left / k_right from there (+ = one way for both)"""
  def line(y0, k):
    return N(x=list(LX), y=list(y0 + 0.5 * k * np.maximum(LX - x0, 0.0) ** 2))
  m.laneLines = [line(-5.4, k_left), line(-1.8, k_left), line(1.8, k_right), line(5.4, k_right)]
  m.laneLineProbs = [0.5, probs[0], probs[1], 0.5]
  return m


def test_lane_lines_show_the_curve_the_path_does_not_see_yet():
  v = 58 / 3.6
  c = CS.CurveSpeed(0.05)
  assert c.update(model(v), v, 60 / 3.6) == 60 / 3.6                               # straight path, no lines: untouched
  out = CS.CurveSpeed(0.05).update(with_lines(model(v), -1 / 80, -1 / 80), v, 60 / 3.6)
  assert np.sqrt(CS.LAT_MAX * 80) < out < v                                        # R 80 m from 30 m ahead: slows now
  # the flatter of the two lines counts
  both = CS.lane_curvature(with_lines(model(v), -1 / 80, -1 / 160), 100.0)
  assert both and 1 / 200 < max(k for _, k in both) < 1 / 120


def test_lane_lines_that_do_not_agree_or_are_not_sure_count_for_nothing():
  v = 58 / 3.6
  for m in (with_lines(model(v), -1 / 80, 1 / 80),                                # a split: one line bends away
            with_lines(model(v), -1 / 80, 0.0),                                    # only one line bends
            with_lines(model(v), -1 / 80, -1 / 80, probs=(0.9, 0.5)),              # one line not sure
            with_lines(model(v), -1 / 80, -1 / 80, probs=(0.5, 0.9))):
    assert CS.CurveSpeed(0.05).update(m, v, 60 / 3.6) == 60 / 3.6
  m = with_lines(model(v), -1 / 80, -1 / 80)
  m.laneLines = m.laneLines[:2]                                                    # a model without four lines
  assert CS.CurveSpeed(0.05).update(m, v, 60 / 3.6) == 60 / 3.6


def test_straight_lane_lines_leave_the_target_alone():
  v = 100 / 3.6
  c = CS.CurveSpeed(0.05)
  for _ in range(50):
    assert c.update(with_lines(model(v), 0.0, 0.0), v, 110 / 3.6) == 110 / 3.6
  assert c.update(with_lines(model(v), -1 / 3000, -1 / 3000), v, 110 / 3.6) == 110 / 3.6   # a highway bend
