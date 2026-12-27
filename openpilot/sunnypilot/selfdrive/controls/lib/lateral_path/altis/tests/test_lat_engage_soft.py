from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.altis.lat_engage_soft import LatEngageSoft, RAMP_T

DT = 0.01


def _run(s, seq):
  return [s.update(a, t, 1.0) for a, t in seq]


def test_a_full_torque_request_right_after_activating_builds_up():
  s = LatEngageSoft(DT)
  out = _run(s, [(False, 0.0)] * 100 + [(True, -1.0)] * 400)[100:]
  assert abs(out[0]) <= DT / RAMP_T + 1e-9
  assert abs(out[int(RAMP_T / 2 / DT) - 1] + 0.5) < 0.01          # half way: half the authority
  assert all(b <= a + 1e-12 for a, b in zip(out, out[1:]))         # only builds
  assert out[int(RAMP_T / DT) + 1] == -1.0 and out[-1] == -1.0     # afterwards untouched


def test_a_small_request_is_not_changed_at_all():
  s = LatEngageSoft(DT)
  seq = [(False, 0.0)] * 100 + [(True, 0.02 * min(k * DT, 1.0)) for k in range(400)]
  assert _run(s, seq) == [t for _, t in seq]


def test_a_short_drop_out_does_not_restart_the_ramp():
  s = LatEngageSoft(DT)
  _run(s, [(False, 0.0)] * 100 + [(True, 0.0)] * 400)
  assert _run(s, [(False, 0.0)] * 20 + [(True, 1.0)] * 5)[-1] == 1.0
  assert abs(_run(s, [(False, 0.0)] * 60 + [(True, 1.0)] * 5)[-1]) < 0.05   # a real drop-out does


def test_inactive_passes_through():
  s = LatEngageSoft(DT)
  assert _run(s, [(False, 0.0)] * 10) == [0.0] * 10
