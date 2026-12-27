import json

import numpy as np
import pytest

import openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.altis.curve_bias_learn as CL
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.altis import lane_centering as LC

DT = 0.01


RIGHT, LEFT = 0.002, -0.002   # 1/m (R 500 m); positive = right


def curve(lr, v_kph, inside, t=5.0, k=RIGHT, pressed=0.0, blinker=False, lane_changing=False, lines=True, active=True):
  """one curve at v_kph taken `inside` metres toward the inside (offset: + = car left of the lane centre), then a straight"""
  side = 1.0 if k > 0 else -1.0
  n = int(t / DT)
  for i in range(n):
    lr.update(v_kph / 3.6, k, (-side * inside, 0.0) if lines else None, active, i < pressed * n, blinker, lane_changing)
  for _ in range(200):
    lr.update(v_kph / 3.6, 0.0, (0.0, 0.0), active, False, False, False)


def test_a_curve_taken_inside_moves_that_side_outward_at_the_speed_points_around_it():
  lr = CL.CurveBiasLearner(DT, None)
  curve(lr, 65.0, 0.08)
  step = CL.LEARN_GAIN * (0.08 - CL.LEARN_DB)                         # metres toward the outside
  assert lr.delta['right'][1] == pytest.approx(0.5 * step, rel=0.05) and lr.delta['right'][2] == pytest.approx(0.5 * step, rel=0.05)   # 60 and 70 km/h
  assert np.count_nonzero(lr.delta['right']) == 2 and not lr.delta['left'].any()
  assert lr.outward(65.0 / 3.6, RIGHT) == pytest.approx(0.5 * step, rel=0.05)
  assert lr.outward(65.0 / 3.6, LEFT) == 0.0                          # the other side


def test_outside_moves_it_inward_and_left_curves_are_their_own():
  lr = CL.CurveBiasLearner(DT, None)
  curve(lr, 90.0, -0.08, k=LEFT)
  assert lr.delta['left'][3] == pytest.approx(CL.LEARN_GAIN * -(0.08 - CL.LEARN_DB), rel=0.05) and not lr.delta['right'].any()


def test_centred_within_the_dead_band_learns_nothing_and_one_curve_cannot_claim_much():
  lr = CL.CurveBiasLearner(DT, None)
  curve(lr, 70.0, 0.015)
  assert not lr.delta['right'].any() and lr.last[3] == 0.0
  curve(lr, 70.0, 1.5)                                   # a merge / a worn line
  assert lr.delta['right'].max() == pytest.approx(CL.LEARN_STEP_MAX)


@pytest.mark.parametrize("kw", [dict(t=2.5), dict(pressed=0.2), dict(blinker=True), dict(lane_changing=True),
                                dict(lines=False), dict(active=False), dict(k=0.0004)])
def test_what_is_not_learned_from(kw):
  # too short, the driver steering, a blinker, a lane change / lane choice, lines not trusted, lateral off, a straight
  lr = CL.CurveBiasLearner(DT, None)
  curve(lr, 70.0, 0.15, **kw)
  assert not lr.delta['right'].any() and not lr.delta['left'].any()


def test_slow_curves_are_not_learned_from():
  lr = CL.CurveBiasLearner(DT, None)
  curve(lr, 45.0, 0.15)                                  # the owner's aim starts at 50 km/h
  assert not lr.delta['right'].any()


def test_the_turn_in_is_left_out():
  lr = CL.CurveBiasLearner(DT, None)
  n = int(5.0 / DT)
  for i in range(n):   # 0.5 m inside during the first 0.9 s only, centred after
    lr.update(70.0 / 3.6, RIGHT, (-0.5 if i * DT < 0.9 else 0.0, 0.0), True, False, False, False)
  lr.update(70.0 / 3.6, 0.0, (0.0, 0.0), True, False, False, False)
  for _ in range(200):
    lr.update(70.0 / 3.6, 0.0, (0.0, 0.0), True, False, False, False)
  assert not lr.delta['right'].any()


@pytest.mark.parametrize("s", [0.5, 1.0, 1.5])
def test_closed_loop_it_settles_without_oscillating(s):
  # the car sits 0.15 m inside with the table alone; the learned offset moves it out by s metres per metre (sim: 0.8-1.0)
  lr = CL.CurveBiasLearner(DT, None); hist = []
  for _ in range(250):
    inside = 0.15 - s * lr.outward(70.0 / 3.6, RIGHT)
    hist.append(inside)
    curve(lr, 70.0, inside, t=4.0)
  hist = np.array(hist)
  assert (np.diff(hist) <= 1e-9).all()                    # monotonic: never past the centre and back
  assert hist.min() >= CL.LEARN_DB - 1e-6
  reach = 0.15 - s * CL.LEARN_RANGE[1]                    # what the allowed range can reach
  assert hist[-1] <= max(CL.LEARN_DB, reach) + 0.01


def test_the_learned_part_stays_in_its_range():
  lr = CL.CurveBiasLearner(DT, None)
  for _ in range(60):
    curve(lr, 70.0, 0.3, t=3.5)
  assert lr.delta['right'].max() == pytest.approx(CL.LEARN_RANGE[1])
  for _ in range(120):
    curve(lr, 70.0, -0.3, t=3.5)
  assert lr.delta['right'].min() == pytest.approx(CL.LEARN_RANGE[0])


def test_kept_across_drives(tmp_path):
  p = str(tmp_path / "learn.json")
  lr = CL.CurveBiasLearner(DT, None)
  curve(lr, 65.0, 0.10)
  CL._write(p, json.dumps({'v_bp': [float(x) for x in CL.LEARN_V_BP],
                           'delta': {s: [float(x) for x in lr.delta[s]] for s in ('left', 'right')},
                           'count': {s: [float(x) for x in lr.count[s]] for s in ('left', 'right')}}))
  lr2 = CL.CurveBiasLearner(DT, p)
  assert np.allclose(lr2.delta['right'], lr.delta['right']) and np.allclose(lr2.count['right'], lr.count['right'])
  with open(p, "w") as f:
    f.write("{broken")
  assert not CL.CurveBiasLearner(DT, p).delta['right'].any()        # a damaged file: from zero, no crash
  with open(p, "w") as f:
    json.dump({'v_bp': [1.0, 2.0], 'delta': {'left': [9, 9], 'right': [9, 9]}}, f)
  assert not CL.CurveBiasLearner(DT, p).delta['right'].any()        # another table: from zero


def test_the_file_is_written_between_curves_not_in_one(tmp_path, monkeypatch):
  wrote = []
  monkeypatch.setattr(CL, '_write', lambda path, data: wrote.append(json.loads(data)))
  monkeypatch.setattr(CL.threading, 'Thread', lambda target, args, daemon: type('T', (), {'start': lambda self: target(*args)})())
  lr = CL.CurveBiasLearner(DT, str(tmp_path / "learn.json"))
  curve(lr, 65.0, 0.10)
  assert len(wrote) == 1 and wrote[0]['delta']['right'][2] > 0.0 and not lr.dirty


def test_learning_is_shipped_switched_on_and_only_controlsd_keeps_a_file():
  assert CL.LEARN_ON is True
  assert LC.LaneCentering(DT).curve_learn.path is None
  assert LC.LaneCentering(DT, learn=True).curve_learn.path == CL.LEARN_FILE


def _lines(k_lane, x_max=150.0):
  from types import SimpleNamespace as N
  x = np.arange(0.0, x_max, 3.0)
  c = k_lane * x ** 2 / 2.0
  _lines.n = getattr(_lines, 'n', 100) + 1   # its own frameId: the fit is cached per (object, frameId), a freed object's address is reused
  return N(laneLines=[N(x=list(x), y=list(c - 5.25)), N(x=list(x), y=list(c - 1.75)), N(x=list(x), y=list(c + 1.75)), N(x=list(x), y=list(c + 5.25))],
           laneLineProbs=[0.0, 0.9, 0.9, 0.0], frameId=_lines.n, meta=N(laneChangeState=0))


def _settled(lc, md, v, n=400):
  for _ in range(n):
    lc.update(md, v, True, False, 0.0, 0.002, False)
  return lc


@pytest.mark.parametrize("out", [0.10, -0.10])
def test_the_learned_offset_shifts_the_target_to_that_side_of_its_own_curves_only(out):
  v = 80.0 / 3.6
  for k, side in ((0.002, 'right'), (-0.002, 'left')):
    lc = LC.LaneCentering(DT)
    lc.curve_learn.delta[side][:] = out
    _settled(lc, _lines(k), v)
    assert lc.learn_shift == pytest.approx(-np.sign(k) * out, abs=1e-3)   # outside of a right curve is to the left
    other = LC.LaneCentering(DT)
    other.curve_learn.delta['left' if side == 'right' else 'right'][:] = out
    assert _settled(other, _lines(k), v).learn_shift == 0.0               # the other side's value stays out of it


def test_on_a_straight_below_50_kph_and_without_lines_nothing_is_shifted_and_it_comes_in_smoothly():
  def lc_with(out=0.2):
    lc = LC.LaneCentering(DT)
    lc.curve_learn.delta['left'][:] = lc.curve_learn.delta['right'][:] = out
    return lc
  assert _settled(lc_with(), _lines(2e-4), 100.0 / 3.6).learn_shift == 0.0     # R 5000 m: a straight
  assert _settled(lc_with(), _lines(0.004), 44.0 / 3.6).learn_shift == 0.0     # below the learner's speeds
  lc = _settled(lc_with(), _lines(0.002), 80.0 / 3.6)
  assert lc.learn_shift == pytest.approx(-0.2, abs=2e-3)
  md = _lines(0.002); md.laneLineProbs = [0.0, 0.1, 0.1, 0.0]; md.frameId = 2  # the lines go (a new model frame)
  prev = lc.learn_shift; steps = []
  for _ in range(400):
    lc.update(md, 80.0 / 3.6, True, False, 0.0, 0.002, False)
    steps.append(abs(lc.learn_shift - prev)); prev = lc.learn_shift
  assert abs(lc.learn_shift) < 1e-3 and max(steps) <= 0.2 * DT / LC.LEARN_SHIFT_TAU + 1e-9   # eased out, no step


def test_the_learner_is_given_the_offset_to_the_unshifted_target():
  from types import SimpleNamespace as N
  v = 80.0 / 3.6
  lc = LC.LaneCentering(DT)
  lc.curve_learn.delta['right'][:] = 0.10
  seen = []
  lc.curve_learn.update = lambda v_, k, meas, *a: seen.append(meas)
  CS = N(vEgo=v, steeringPressed=False, leftBlinker=False, rightBlinker=False)
  for _ in range(400):
    LC.apply_lane_centering(lc, 0.002, _lines(0.002), CS, True, 0.002)
  assert lc.learn_shift == pytest.approx(-0.10, abs=1e-3)
  assert seen[-1][0] == pytest.approx(LC.LINE_CENTRE_SHIFT, abs=5e-3)     # on the lane centre: only the Altis's own 5 cm, not 15


def test_a_curve_at_the_steering_limit_is_not_learned_from():
  """2026-12-16 (route 0000020c 15:56:18): R 77 m at 57 km/h, 3.2 m/s^2 - where the car sits there is not the target's doing"""
  import openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.altis.curve_bias_learn as L
  ln = L.CurveBiasLearner(0.01, path=None)
  v = 57 / 3.6
  for _ in range(800):                       # 8 s of a curve at 3.2 m/s^2, the car 0.2 m to the inside
    ln.update(v, 3.2 / v ** 2, (-0.2, 0.0), True, False, False, False)
  for _ in range(200):
    ln.update(v, 0.0, (0.0, 0.0), True, False, False, False)
  assert not np.any(ln.delta['right']) and not np.any(ln.delta['left'])
  ln = L.CurveBiasLearner(0.01, path=None)
  for _ in range(800):                       # the same offset in a curve at 1.2 m/s^2 is learned from
    ln.update(v, 1.2 / v ** 2, (-0.2, 0.0), True, False, False, False)
  for _ in range(200):
    ln.update(v, 0.0, (0.0, 0.0), True, False, False, False)
  assert np.any(ln.delta['right'] > 0.0)
