import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.model_accel import model_accel_candidate, MODEL_BP

V = 50 / 3.6


def test_model_that_only_declines_to_speed_up_does_not_hold_back():
  assert model_accel_candidate(0.2, 0.65, 0.0, False, V) == pytest.approx(0.65)
  assert model_accel_candidate(0.5, 0.65, 0.0, False, V) == pytest.approx(0.65)
  assert 0.4 < model_accel_candidate(0.0, 0.65, 0.0, False, V) < 0.65        # route median at 50 kph: model about 0


def test_model_that_slows_is_unchanged():
  for a in (-0.5, -0.8, -2.0, -3.5):
    assert model_accel_candidate(a, 0.65, 0.0, False, V) == a
  assert model_accel_candidate(0.1, 0.65, 0.0, True, V) == 0.1               # shouldStop
  assert model_accel_candidate(0.1, 0.65, -0.25, False, V) == 0.1            # slowing for a curve
  assert model_accel_candidate(0.1, 0.65, -0.5, False, V) == 0.1


def test_never_below_the_model_never_above_the_others_and_continuous():
  prev = None
  for i in range(-100, 61):
    a = i / 100.
    for others in (-1.0, 0.0, 0.41, 0.65, 2.0):
      c = model_accel_candidate(a, others, 0.0, False, V)
      assert min(a, others) - 1e-9 <= c <= max(a, others) + 1e-9
      assert c >= a - 1e-9
    c = model_accel_candidate(a, 0.65, 0.0, False, V)
    if prev is not None:
      assert 0.0 <= c - prev <= 0.01 * (0.65 - MODEL_BP[0]) / (MODEL_BP[1] - MODEL_BP[0]) + 0.011   # monotonic, bounded slope
    prev = c


def test_lead_or_cruise_lower_than_the_model_wins_as_before():
  assert model_accel_candidate(0.1, -0.8, 0.0, False, V) == 0.1   # the planner's min() then takes -0.8


def test_unchanged_below_20_kph_and_fading_in_to_35():
  for v in (0.0, 1.0, 19.9 / 3.6):
    assert model_accel_candidate(0.2, 1.8, 0.0, False, v) == 0.2
  assert 0.2 < model_accel_candidate(0.2, 1.8, 0.0, False, 27.5 / 3.6) < 1.8
  assert model_accel_candidate(0.2, 1.8, 0.0, False, 35 / 3.6) == pytest.approx(1.8)
