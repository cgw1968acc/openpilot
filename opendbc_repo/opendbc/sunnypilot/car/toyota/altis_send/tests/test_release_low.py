"""the release make-up below 1.6 km/h: only for a large release, and the end-force cap lets that part through"""
from opendbc.sunnypilot.car.toyota.altis_send.brake_onset import BrakeHandoverFeedforward, REL_K, REL_LOW_W
from opendbc.sunnypilot.car.toyota.altis_send.end_force import end_force_cap

DT = 0.03


def _run(firmest, request, v_kph, t=2.0):
  ff = BrakeHandoverFeedforward(DT)
  for _ in range(20):
    ff.release_ff(-firmest, 20.0 / 3.6)     # the mid brake, above the band
  out = request
  for _ in range(int(t / DT)):
    out = ff.release_ff(request, v_kph / 3.6)
  return ff, out


def test_light_stop_untouched_below_the_band():
  # firmest -1.1, now -0.40 at 1 km/h: a release of 0.7 -> no make-up, as before
  ff, out = _run(1.1, -0.40, 1.0)
  assert out == -0.40 and ff.end_rel == 0.0


def test_firm_stop_keeps_the_make_up_to_the_wheel_stop():
  # 13:06 (route 0000022a): firmest -1.95, -0.40 asked at 1 km/h
  ff, out = _run(1.95, -0.40, 1.0)
  full = -0.40 - (-0.40 - REL_K * 1.95) / (1.0 + REL_K)
  assert abs((-0.40 - out) - REL_LOW_W * full) < 1e-6
  assert -0.65 < out < -0.55
  assert abs(ff.end_rel - (-0.40 - out)) < 1e-9
  # delivered = sent + 0.20 x (firmest - sent): the request or a little lighter, never firmer
  delivered = out + 0.20 * (1.95 + out)
  assert -0.40 <= delivered < -0.25


def test_between_fades_in():
  lo = _run(1.4, -0.40, 1.0)[1]            # release 1.0: half
  assert _run(1.95, -0.40, 1.0)[1] < lo < -0.40


def test_above_the_band_unchanged():
  # at 3 km/h the weight is 1 whatever the release
  for firmest in (1.1, 1.95):
    out = _run(firmest, -0.60, 3.0)[1]
    assert abs((-0.60 - out) - (-0.60 - (-0.60 - REL_K * firmest) / (1.0 + REL_K))) < 1e-6


def test_cap_lets_the_low_part_through_only():
  ff, out = _run(1.95, -0.40, 1.0)
  assert end_force_cap(out, -0.40 - ff.end_rel, 1.0 / 3.6, False, out, DT) == out
  # without it the cap would walk the command back to the request
  assert end_force_cap(out, -0.40, 1.0 / 3.6, False, out, DT) > out
  ff, out = _run(1.1, -0.40, 1.0)
  assert end_force_cap(-0.50, -0.40 - ff.end_rel, 1.0 / 3.6, False, None, DT) == -0.40


def test_not_while_standing_or_inactive():
  ff = BrakeHandoverFeedforward(DT)
  for _ in range(20):
    ff.release_ff(-1.95, 20.0 / 3.6)
  for _ in range(40):
    out = ff.release_ff(-0.32, 0.0, active=False)
  assert out == -0.32 and ff.end_rel == 0.0
