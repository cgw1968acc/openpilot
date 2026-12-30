import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.follow_gap import far_follow_t, STOP_DISTANCE, FAR_V_LO, FAR_V_HI

P = log.LongitudinalPersonality
T = 1.45


def gap(dash_kph, personality=P.relaxed):
  v = (dash_kph - 2.53) / 1.0677 * CV.KPH_TO_MS   # the Cross's dash speed -> true
  return far_follow_t(T, personality, v) * v + STOP_DISTANCE


def test_the_gaps_the_owner_named():
  assert gap(110.) == pytest.approx(70., abs=0.3)
  assert gap(40.) == pytest.approx(20., abs=0.3)
  assert gap(75.) == pytest.approx(45., abs=0.5)      # half way
  assert gap(60.) == pytest.approx(34.3, abs=0.5)


def test_below_40_and_the_other_settings_are_untouched():
  for kph in (0., 10., 25., 39.):
    v = kph * CV.KPH_TO_MS * 0.9
    assert far_follow_t(T, P.relaxed, v) == T
  for v in (5., FAR_V_LO, 15., 25., FAR_V_HI, 35.):
    assert far_follow_t(T, P.standard, v) == T
    assert far_follow_t(1.25, P.aggressive, v) == 1.25


def test_it_opens_smoothly_and_never_closes_the_standard_gap():
  prev = T
  for i in range(0, 400):
    v = i * 0.1
    t = far_follow_t(T, P.relaxed, v)
    assert t >= T and abs(t - prev) < 0.02           # no step anywhere, also at 40 on the dash
    prev = t
  assert far_follow_t(T, P.relaxed, 40.) == far_follow_t(T, P.relaxed, FAR_V_HI) == pytest.approx(2.29, abs=0.01)   # the time gap is kept above 110
