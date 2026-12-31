from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.controls.lib.low_speed_lead import LowSpeedLeadHold, HOLD_T

DT = 0.05
LEAD = {'present': True, 'modelProb': 1.0, 'dRel': 12.0}


def point(ident=1304, d_rel=6.2):
  return SimpleNamespace(identifier=ident, dRel=d_rel)


def run(hold, frames, track=None, lead=LEAD, t0=0.0):
  track = track or point()
  return [hold.take_over(track, lead, t0 + i * DT) for i in range(frames)]


class TestLowSpeedLeadHold:
  def test_three_frame_ghost_is_refused(self):
    # route 000000c1 09:20:18: 6.2 m, standing, three frames, in front of a confirmed lead at 12.0 m
    assert run(LowSpeedLeadHold(), 3) == [False, False, False]

  def test_six_frame_point_is_refused(self):
    assert not any(run(LowSpeedLeadHold(), 6))

  def test_a_point_that_stays_is_taken_after_the_hold(self):
    out = run(LowSpeedLeadHold(), 12)
    assert out.index(True) == round(HOLD_T / DT)
    assert all(out[out.index(True):])

  def test_stock_without_a_lead(self):
    assert run(LowSpeedLeadHold(), 2, lead={'present': False}) == [True, True]

  def test_stock_for_an_unconfirmed_lead(self):
    assert run(LowSpeedLeadHold(), 1, lead={'present': True, 'modelProb': 0.0, 'dRel': 12.0}) == [True]

  def test_stock_for_a_second_track_on_the_same_car(self):
    assert run(LowSpeedLeadHold(), 2, track=point(1145, 11.9)) == [True, True]

  def test_a_break_starts_the_hold_again(self):
    hold = LowSpeedLeadHold()
    assert not any(run(hold, 4))
    assert not any(run(hold, 4, t0=4 * DT + 0.5))

  def test_one_missing_frame_starts_the_hold_again(self):
    hold = LowSpeedLeadHold()
    assert not any(run(hold, 4))
    assert not any(run(hold, 6, t0=5 * DT))

  def test_another_point_starts_the_hold_again(self):
    hold = LowSpeedLeadHold()
    assert not any(run(hold, 5))
    assert not any(run(hold, 5, track=point(1305, 6.0), t0=5 * DT))
