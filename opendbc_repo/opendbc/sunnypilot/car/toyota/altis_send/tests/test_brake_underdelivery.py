import unittest
from types import SimpleNamespace

from opendbc.sunnypilot.car.toyota.altis_send.brake_onset import (BrakeHandoverFeedforward, HANDOVER_EXTRA_MAX,
                                                       HANDOVER_EXTRA_FRAC, HANDOVER_RATE, PID_BLEED_NEG, PID_BLEED_POS,
                                                       LOW_EXTRA, LOW_EXTRA_V_BP, REL_K, REL_MAX, REL_RATE, REL_T)

DT = 0.03
class TestHandoverFeedforward(unittest.TestCase):
  def run_steady(self, req, v_kph, n=200):
    c = BrakeHandoverFeedforward(DT)
    for _ in range(n):
      c.update(req, v_kph / 3.6)
    return c

  def test_full_extra_in_the_dip(self):
    c = self.run_steady(-0.84, 12.0)   # route 0000010e: asked -0.84 at 12-9 km/h, the car gave -0.61
    self.assertAlmostEqual(c.extra, HANDOVER_EXTRA_MAX, places=9)
    self.assertAlmostEqual(c.apply(-0.84), -0.84 - HANDOVER_EXTRA_MAX, places=9)

  def test_lighter_request_gets_a_quarter(self):
    self.assertAlmostEqual(self.run_steady(-0.5, 12.0).extra, HANDOVER_EXTRA_FRAC * 0.5, places=9)

  def test_fades_at_the_edges(self):
    self.assertAlmostEqual(self.run_steady(-1.0, 8.0).extra, 0.5 * HANDOVER_EXTRA_MAX + self.low(8.0), places=6)
    self.assertEqual(self.run_steady(-1.0, 2.5).extra, 0.0)
    self.assertEqual(self.run_steady(-1.0, 20.0).extra, 0.0)
    self.assertEqual(self.run_steady(-0.25, 12.0).extra, 0.0)

  @staticmethod
  def low(v_kph):
    import numpy as np
    return float(np.interp(v_kph / 3.6, LOW_EXTRA_V_BP, LOW_EXTRA))

  def test_low_speed_extra(self):
    # dppb 2026-12-21: the speed-dependent part of the Altis's deficit (333 stops), 0.13-0.15 at 6-7 km/h, none from 4.5 km/h down
    self.assertAlmostEqual(self.run_steady(-0.67, 6.0).extra, 0.13, places=6)
    self.assertAlmostEqual(self.run_steady(-0.67, 7.0).extra, 0.15 + 0.25 * min(HANDOVER_EXTRA_MAX, HANDOVER_EXTRA_FRAC * 0.67), places=6)
    self.assertAlmostEqual(self.run_steady(-0.67, 5.0).extra, self.low(5.0), places=6)
    self.assertTrue(0.04 < self.low(5.0) < 0.08)
    self.assertEqual(self.run_steady(-0.62, 4.5).extra, 0.0)   # from 4.5 km/h down the car gives what is sent: nothing is added
    self.assertEqual(self.run_steady(-0.62, 4.0).extra, 0.0)
    self.assertEqual(self.run_steady(-0.6, 3.0).extra, 0.0)
    self.assertEqual(self.run_steady(-0.25, 6.0).extra, 0.0)  # not for a request lighter than HANDOVER_MIN_REQUEST
    self.assertEqual(self.run_steady(-1.5, 6.0).extra, 0.0)   # nor for a firm one
    self.assertLessEqual(max(LOW_EXTRA), 0.15)

  def test_fades_out_for_a_firm_request(self):
    self.assertEqual(self.run_steady(-1.5, 12.0).extra, 0.0)   # 0000010d: at -1.46 the car delivered -1.72
    self.assertAlmostEqual(self.run_steady(-1.25, 12.0).extra, 0.5 * HANDOVER_EXTRA_MAX, places=6)

  def test_gradual(self):
    c = BrakeHandoverFeedforward(DT)
    prev = 0.0
    for _ in range(50):
      e = c.update(-1.0, 12 / 3.6)
      self.assertLessEqual(e - prev, HANDOVER_RATE * DT + 1e-9)
      prev = e

class TestPidHold(unittest.TestCase):
  def test_braking_integral_bleeds_and_freezes_below_9kph(self):
    c = BrakeHandoverFeedforward(DT)
    pid = SimpleNamespace(i=-0.15)
    self.assertTrue(c.condition_pid(pid, -0.6, 5 / 3.6))
    self.assertAlmostEqual(pid.i, -0.15 + PID_BLEED_NEG * DT, places=9)
    for _ in range(100):
      c.condition_pid(pid, -0.6, 5 / 3.6)
    self.assertEqual(pid.i, 0.0)

  def test_gas_integral_left_from_a_launch_bleeds_fast(self):
    c = BrakeHandoverFeedforward(DT)
    pid = SimpleNamespace(i=0.3)
    c.condition_pid(pid, -0.2, 3 / 3.6)
    self.assertAlmostEqual(pid.i, 0.3 - PID_BLEED_POS * DT, places=9)

  def test_untouched_above_9kph_or_when_not_braking(self):
    c = BrakeHandoverFeedforward(DT)
    pid = SimpleNamespace(i=-0.15)
    self.assertFalse(c.condition_pid(pid, -0.6, 12 / 3.6))
    self.assertFalse(c.condition_pid(pid, 0.3, 3 / 3.6))
    self.assertEqual(pid.i, -0.15)



class TestReleaseHysteresisFeedforward(unittest.TestCase):
  """dppb 2026-12-06: after a firmer command the Altis gives REL_K x (firmest of the last REL_T s - command) less"""
  def car(self, sent, firmest):   # the fitted plant: what the car gives for a sent command
    return sent + REL_K * max(firmest + sent, 0.0)

  def run_release(self, peak, end, v_kph, hold=1.0, n_rel=20, n_end=30):   # 1.5 s from the firm part: inside REL_T
    c = BrakeHandoverFeedforward(DT); out = []
    for _ in range(int(hold / DT)):
      out.append(c.release_ff(peak, 30.0 / 3.6))               # the firm middle, above the band
    for i in range(n_rel):
      out.append(c.release_ff(peak + (end - peak) * (i + 1) / n_rel, v_kph / 3.6))
    for _ in range(n_end):
      out.append(c.release_ff(end, v_kph / 3.6))
    return c, out

  def test_delivered_is_the_request_after_a_firm_middle(self):
    # 12-06 10:55: -2.8 in the middle, then -0.66 asked at 5 km/h and the car gave -0.15
    c, out = self.run_release(-2.8, -0.66, 5.0)
    self.assertAlmostEqual(self.car(-0.66, 2.8), -0.17, places=2)          # without it: the road's number
    self.assertLess(out[-1], -0.66)                                         # the sent command is firmer ...
    self.assertAlmostEqual(self.car(out[-1], 2.8), -0.66, places=2)         # ... and the car gives what was asked

  def test_light_stop_gets_a_light_addition(self):
    c, out = self.run_release(-1.0, -0.5, 5.0)
    self.assertAlmostEqual(out[-1], -0.5 - REL_K * 0.5 / (1.0 + REL_K), places=3)
    self.assertAlmostEqual(self.car(out[-1], 1.0), -0.5, places=3)

  def test_nothing_while_the_command_is_the_firmest(self):
    c = BrakeHandoverFeedforward(DT)
    for i in range(100):                                                    # a build, then a hold: no release yet
      a = max(-0.02 * i, -1.2)
      self.assertAlmostEqual(c.release_ff(a, 6.0 / 3.6), a, places=9)

  def test_bounded_and_rate_limited(self):
    c, out = self.run_release(-3.5, -0.3, 5.0, n_rel=5, n_end=60)
    self.assertGreaterEqual(min(o - (-0.3) for o in out[-60:]), -REL_MAX - 1e-9)
    d = [abs((out[i + 1] - out[i])) for i in range(len(out) - 61, len(out) - 1)]   # the request is steady there
    self.assertLessEqual(max(d), REL_RATE * DT + 1e-9)

  def test_fades_out_of_the_band_and_with_time(self):
    c, out = self.run_release(-2.5, -0.6, 20.0)
    self.assertAlmostEqual(out[-1], -0.6, places=6)
    # below the band (2026-12-30): a small release is left alone as before, a large one keeps REL_LOW_W of the make-up
    # down to the wheel stop (test_release_low.py)
    c, out = self.run_release(-1.2, -0.6, 1.0)
    self.assertAlmostEqual(out[-1], -0.6, places=6)
    c, out = self.run_release(-2.5, -0.6, 1.0)
    self.assertLess(out[-1], -0.6 - 0.2)
    c, out = self.run_release(-2.5, -0.6, 5.0, n_end=int(REL_T / DT) + 80)   # REL_T after the firm part: what is left is
    self.assertLess(c.rel, 0.10)                                              # only the addition's own history, fading

  def test_inactive_passes_through_and_forgets(self):
    c = BrakeHandoverFeedforward(DT)
    for _ in range(50):
      c.release_ff(-2.5, 5.0 / 3.6)
    for _ in range(int(REL_T / DT) + 5):
      self.assertEqual(c.release_ff(-2.0, 5.0 / 3.6, active=False) <= -2.0, True)
    self.assertAlmostEqual(c.release_ff(-0.5, 5.0 / 3.6), -0.5, places=1)

if __name__ == "__main__":
  unittest.main()
