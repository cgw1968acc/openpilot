import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.follow_gap import follow_t, STOP_DISTANCE, V_LO, V_HI

P = log.LongitudinalPersonality


def true_v(dash_kph):
  return (dash_kph - 2.53) / 1.0677 * CV.KPH_TO_MS   # the Cross's dash speed -> true


def gap(dash_kph, personality):
  v = true_v(dash_kph)
  return follow_t(1.45, personality, v) * v + STOP_DISTANCE


def test_the_gaps_the_owner_named():
  for p, at40, at110 in ((P.relaxed, 25., 70.), (P.standard, 21., 55.), (P.aggressive, 18., 40.)):
    assert gap(40., p) == pytest.approx(at40, abs=0.3)
    assert gap(110., p) == pytest.approx(at110, abs=0.3)
    assert gap(75., p) == pytest.approx((at40 + at110) / 2, abs=0.5)   # half way


def test_below_40_the_time_gap_of_40_is_kept_and_above_110_that_of_110():
  for p in (P.relaxed, P.standard, P.aggressive):
    for v in (0., 2., 5., V_LO - 0.1):
      assert follow_t(1.45, p, v) == follow_t(1.45, p, V_LO)
    assert follow_t(1.45, p, 40.) == follow_t(1.45, p, V_HI)
  assert follow_t(1.45, P.relaxed, 3.) == pytest.approx(1.95, abs=0.01)
  assert follow_t(1.45, P.standard, 3.) == pytest.approx(1.54, abs=0.01)
  assert follow_t(1.25, P.aggressive, 3.) == pytest.approx(1.23, abs=0.01)


def test_no_step_and_the_settings_stay_in_order():
  prev = None
  for i in range(0, 400):
    v = i * 0.1
    t = [follow_t(1.45, p, v) for p in (P.aggressive, P.standard, P.relaxed)]
    assert t[0] < t[1] < t[2]
    if prev is not None:
      assert all(abs(a - b) < 0.01 for a, b in zip(t, prev))
    prev = t
