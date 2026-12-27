from types import SimpleNamespace as N

import openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.altis as A


def test_order_is_bias_then_centring_then_lane_change_rate(monkeypatch):
  calls = []
  monkeypatch.setattr(A, "apply_curve_outward_bias", lambda k, v: calls.append("bias") or k * 0.9)
  monkeypatch.setattr(A, "centre_lane", lambda lc, k, m, cs, active, curv: calls.append(("centre", active)) or k + 0.001)
  al = A.AltisLateral(0.01, learn=False)
  monkeypatch.setattr(al.lane_change_rate, "update", lambda k, prev, state, v: calls.append("rate") or k)
  model = N(meta=N(laneChangeState=0))
  cs = N(vEgo=20.0)
  assert al.update(0.01, 0.0, model, cs, True, True, 0.0) == 0.01 * 0.9 + 0.001
  assert calls == ["bias", ("centre", True), "rate"]
  # lateral control off: no bias, the centring is told so (it resets), the rate limiter still runs
  calls.clear()
  assert al.update(0.01, 0.0, model, cs, False, True, 0.0) == 0.011
  assert calls == [("centre", False), "rate"]
  # a lateral maneuver plan's request: neither bias nor centring, as in dppb's controlsd
  calls.clear()
  assert al.update(0.01, 0.0, model, cs, True, False, 0.0) == 0.01
  assert calls == ["rate"]
