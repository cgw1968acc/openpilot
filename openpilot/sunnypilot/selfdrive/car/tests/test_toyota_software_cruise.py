# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""Toyota (Corolla Cross TSS2) software-owned cruise set speed: short press +/-5 on openpilot's own target, long press
only moves the PCM ceiling, target capped at PCM + headroom, CANCEL/RES keep the target, dial calibration on the HUD.
Host runnable: only needs Params for the CustomAcc* increments (tncr18 7bbad13422..f89b54e8e0, ported to tncr19)."""
import unittest

from opendbc.car import structs
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import VCruiseHelper, V_CRUISE_UNSET, TOYOTA_VIRTUAL_CRUISE_LONG_PRESS
from openpilot.sunnypilot.selfdrive.car.cruise_ext import (TOYOTA_PCM_SET_SPEED_HEADROOM_KPH, toyota_dial_from_canonical,
                                                           toyota_canonical_from_dial)

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type

PCM_KPH = 80.      # the PCM's own set speed (0xB4 units) after a SET at ~80
PCM_DIAL_KPH = 86. # what the cluster shows for it (UI_SET_SPEED)


class TestToyotaSoftwareCruise(unittest.TestCase):
  def setUp(self):
    params = Params()
    params.put_bool("CustomAccIncrementsEnabled", True)
    params.put("CustomAccShortPressIncrement", 5)
    params.put("CustomAccLongPressIncrement", 5)

    CP = car.CarParams.new_message(brand="toyota", pcmCruise=True, openpilotLongitudinalControl=True)
    CP_SP = structs.CarParamsSP()
    CP_SP.pcmCruiseSpeed = False
    self.helper = VCruiseHelper(CP, CP_SP)
    self.assertTrue(self.helper.software_pcm_cruise_speed)

    self.pcm_kph = PCM_KPH
    self.pcm_dial_kph = PCM_DIAL_KPH
    self.engaged = True
    self.v_ego_kph = 80.

  def cs(self, events=()):
    CS = car.CarState.new_message()
    CS.cruiseState.available = True
    CS.cruiseState.enabled = self.engaged
    CS.cruiseState.speed = self.pcm_kph * CV.KPH_TO_MS
    CS.cruiseState.speedCluster = self.pcm_dial_kph * CV.KPH_TO_MS
    CS.vEgo = self.v_ego_kph * CV.KPH_TO_MS
    CS.buttonEvents = [ButtonEvent.new_message(type=t, pressed=p) for t, p in events]
    return CS

  def step(self, enabled=True, events=(), n=1):
    for _ in range(n):
      self.helper.update_v_cruise(self.cs(events), enabled, is_metric=True)
      events = ()

  def engage_with_set(self):
    """SET at 80: openpilot sees the PCM number first (controls not yet enabled), then the software branch takes over."""
    self.engaged = True
    self.step(enabled=False, events=[(ButtonType.decelCruise, True)])
    self.step(enabled=False, events=[(ButtonType.decelCruise, False)])
    self.step(enabled=True, n=3)

  def tap(self, button, hold_frames=5):
    self.step(events=[(button, True)])
    self.step(n=hold_frames - 1)
    self.step(events=[(button, False)])

  # --- dial calibration -------------------------------------------------------------------------------------------
  def test_dial_calibration_round_trips(self):
    for dial in (30., 55., 80., 100., 120.):
      self.assertAlmostEqual(toyota_dial_from_canonical(toyota_canonical_from_dial(dial)), dial, places=6)
    # PCM pairs read off the Corolla Cross (rlog 2026-09-25): SET_SPEED 80 (0xB4 units, ~canonical 78.4) shows as dial 86,
    # 112 -> 120; the HUD number IS the dial number, so dial 86 must drive canonical ~78.2
    self.assertAlmostEqual(toyota_canonical_from_dial(86.), 78.2, delta=0.3)
    self.assertAlmostEqual(toyota_dial_from_canonical(112. / 1.021), 120., delta=0.8)   # the offset is 0.5 under the measured line (2026-09-26, 2026-12-30)

  # --- SET mirrors the PCM once, on the dial's calibration ---------------------------------------------------------
  def test_set_mirrors_pcm_on_dial_calibration(self):
    self.engage_with_set()
    self.assertEqual(self.helper.v_cruise_cluster_kph, PCM_DIAL_KPH)
    self.assertAlmostEqual(self.helper.v_cruise_kph, toyota_canonical_from_dial(PCM_DIAL_KPH), delta=0.1)
    self.assertLess(self.helper.v_cruise_kph, PCM_KPH)  # NOT the raw PCM number (would land ~2 km/h high on the dial)
    self.assertEqual(self.helper.v_cruise_planner_kph, self.helper.v_cruise_kph)

  # --- short press +/-5 snaps the displayed number onto the 5 km/h grid --------------------------------------------
  def test_short_press_steps_the_display_by_the_increment(self):
    self.engage_with_set()
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 90.)  # 86 snaps up to 90
    self.assertAlmostEqual(self.helper.v_cruise_kph, toyota_canonical_from_dial(90.), delta=0.1)
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 85.)
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 80.)
    self.assertEqual(self.helper.v_cruise_planner_kph, self.helper.v_cruise_kph)

  def test_rapid_taps_accumulate(self):
    self.engage_with_set()
    for _ in range(3):
      self.tap(ButtonType.decelCruise, hold_frames=3)  # 86 -> 85 -> 80 -> 75, three taps in 90 ms
    self.assertEqual(self.helper.v_cruise_cluster_kph, 75.)
    self.tap(ButtonType.accelCruise, hold_frames=2)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 80.)

  # --- long press moves only the PCM ceiling ----------------------------------------------------------------------
  def test_long_press_leaves_the_target_alone(self):
    self.engage_with_set()
    target, cluster = self.helper.v_cruise_kph, self.helper.v_cruise_cluster_kph
    self.step(events=[(ButtonType.accelCruise, True)])
    for i in range(TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 140):
      # the PCM in a hold (497 holds, routes 09-15..12-28): at 0.57 s its number goes to the next multiple of 5,
      # then on by 5 every 0.72 s
      if i == 57:
        self.pcm_kph, self.pcm_dial_kph = self.pcm_kph + 4, 90.
      elif i > 57 and (i - 57) % 72 == 0:
        self.pcm_kph, self.pcm_dial_kph = self.pcm_kph + 5, self.pcm_dial_kph + 5
      self.step()
    self.step(events=[(ButtonType.accelCruise, False)])
    self.assertEqual(self.helper.v_cruise_kph, target)
    self.assertEqual(self.helper.v_cruise_cluster_kph, cluster)
    self.assertGreater(self.pcm_kph, PCM_KPH)

  # --- the planner target is capped at PCM + headroom -------------------------------------------------------------
  def test_target_capped_at_pcm_plus_headroom(self):
    self.engage_with_set()
    for _ in range(6):
      self.tap(ButtonType.accelCruise)
    cap = round(PCM_KPH + TOYOTA_PCM_SET_SPEED_HEADROOM_KPH, 1)
    self.assertEqual(self.helper.v_cruise_kph, cap)
    self.assertEqual(self.helper.v_cruise_planner_kph, cap)
    self.assertEqual(self.helper.v_cruise_cluster_kph, toyota_dial_from_canonical(cap))
    # parking the ceiling higher releases the cap for the next + press
    self.pcm_kph, self.pcm_dial_kph = 120., 128.
    self.tap(ButtonType.accelCruise)
    self.assertGreater(self.helper.v_cruise_kph, cap)
    self.assertEqual(self.helper.v_cruise_cluster_kph % 5, 0)

  # --- CANCEL and a RES resume keep openpilot's target; SET mirrors again ------------------------------------------
  def test_cancel_then_res_keeps_the_target(self):
    self.engage_with_set()
    self.tap(ButtonType.decelCruise)
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 80.)
    target = self.helper.v_cruise_kph
    # driver cancels; the PCM keeps its (higher) parked number
    self.engaged = False
    self.pcm_kph, self.pcm_dial_kph = 120., 128.
    self.step(enabled=False, n=20)
    self.assertEqual(self.helper.v_cruise_kph, target)
    # RES: the PCM re-engages at its parked number, openpilot keeps its own
    self.step(enabled=False, events=[(ButtonType.accelCruise, True)])
    self.engaged = True
    self.step(enabled=False, events=[(ButtonType.accelCruise, False)])
    self.step(enabled=False, n=5)
    self.step(enabled=True, n=5)
    self.assertEqual(self.helper.v_cruise_kph, target)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 80.)

  def test_cancel_then_set_mirrors_the_pcm(self):
    self.engage_with_set()
    self.tap(ButtonType.decelCruise)
    self.engaged = False
    self.step(enabled=False, n=20)
    # SET at the current speed: PCM takes 70 (dial 76), openpilot mirrors it
    self.pcm_kph, self.pcm_dial_kph = 70., 76.
    self.step(enabled=False, events=[(ButtonType.decelCruise, True)])
    self.engaged = True
    self.step(enabled=False, events=[(ButtonType.decelCruise, False)])
    self.step(enabled=False, n=5)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 76.)
    self.assertAlmostEqual(self.helper.v_cruise_kph, toyota_canonical_from_dial(76.), delta=0.1)

  def test_unset_when_cruise_unavailable(self):
    self.engage_with_set()
    CS = self.cs()
    CS.cruiseState.available = False
    self.helper.update_v_cruise(CS, True, is_metric=True)
    self.assertEqual(self.helper.v_cruise_kph, V_CRUISE_UNSET)
    self.assertEqual(self.helper.v_cruise_planner_kph, V_CRUISE_UNSET)


if __name__ == "__main__":
  unittest.main()


class TestToyotaStopTarget(unittest.TestCase):
  """Set speed 0 (owner 2026-10-27): -5 presses go on below 30 down to 0; from 0 RES returns to the PCM ceiling."""
  setUp = TestToyotaSoftwareCruise.setUp
  cs = TestToyotaSoftwareCruise.cs
  step = TestToyotaSoftwareCruise.step
  engage_with_set = TestToyotaSoftwareCruise.engage_with_set
  tap = TestToyotaSoftwareCruise.tap

  def press_down_to_zero(self):
    self.engage_with_set()
    for _ in range(25):
      self.tap(ButtonType.decelCruise, hold_frames=3)

  def test_minus_presses_reach_zero_and_stay(self):
    self.press_down_to_zero()
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 0.)
    self.assertEqual(self.helper.v_cruise_planner_kph, 0.)
    self.step(n=50)  # 0 is a valid target: not unset, not re-mirrored from the PCM
    self.assertEqual(self.helper.v_cruise_kph, 0.)

  def test_steps_below_30_on_the_dial(self):
    self.engage_with_set()
    seen = []
    for _ in range(25):
      self.tap(ButtonType.decelCruise, hold_frames=3)
      seen.append(self.helper.v_cruise_cluster_kph)
    self.assertEqual([s for s in seen if s <= 30.][:3], [30., 0., 0.])  # owner 2026-12-18: from 30 straight to 0

  def hold(self, button, frames):
    self.step(events=[(button, True)])
    seen = []
    for _ in range(frames):
      self.step()
      seen.append(self.helper.v_cruise_cluster_kph)
    self.step(events=[(button, False)])
    return seen

  def set_number(self, number):
    self.engage_with_set()
    for _ in range(30):
      if self.helper.v_cruise_cluster_kph <= number:
        break
      self.tap(ButtonType.decelCruise, hold_frames=3)
    self.assertEqual(self.helper.v_cruise_cluster_kph, number)

  def test_long_minus_goes_straight_to_zero(self):
    self.set_number(60.)
    start = self.helper.v_cruise_cluster_kph
    seen = self.hold(ButtonType.decelCruise, TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 60)
    self.assertEqual(seen[TOYOTA_VIRTUAL_CRUISE_LONG_PRESS - 5], start)   # nothing during the first second
    self.assertEqual(set(seen[TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 5:]), {0.})  # then 0, and it stays 0 while held
    self.assertEqual(self.helper.v_cruise_kph, 0.)                         # the release does not step again
    self.assertEqual(self.helper.v_cruise_planner_kph, 0.)
    self.step(n=50)
    self.assertEqual(self.helper.v_cruise_kph, 0.)

  def test_short_minus_still_steps_by_five(self):
    self.engage_with_set()
    start = self.helper.v_cruise_cluster_kph
    self.tap(ButtonType.decelCruise, hold_frames=50)                       # 0.5 s: a short press
    self.assertGreater(self.helper.v_cruise_cluster_kph, start - 5.01)
    self.assertLess(self.helper.v_cruise_cluster_kph, start)

  def on_gas(self):
    plain_cs = self.cs

    def cs_on_gas(events=()):
      CS = plain_cs(events)
      CS.gasPressed = True
      return CS
    self.cs = cs_on_gas

  def test_the_gas_pedal_does_not_matter_for_going_to_zero(self):
    self.set_number(60.)
    self.on_gas()
    self.v_ego_kph = 50.
    self.hold(ButtonType.decelCruise, TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 20)
    self.assertEqual(self.helper.v_cruise_kph, 0.)                         # long press on the gas: still 0

    self.__dict__.pop('cs', None)
    self.setUp()
    self.set_number(30.)
    self.on_gas()
    self.v_ego_kph = 25.
    self.tap(ButtonType.decelCruise, hold_frames=3)
    self.assertEqual(self.helper.v_cruise_kph, 0.)                         # short press from 30 on the gas: still 0

  def test_an_ordinary_minus_step_on_the_gas_still_stops_at_the_speed(self):
    self.set_number(70.)
    self.on_gas()
    self.v_ego_kph = 64.                                                   # canonical target ~63.2
    before = self.helper.v_cruise_kph
    self.tap(ButtonType.decelCruise, hold_frames=3)
    self.assertGreaterEqual(self.helper.v_cruise_kph, before - 0.01)

  def test_long_minus_above_a_set_number_of_60_leaves_the_target_alone(self):
    for number in (85., 65.):
      self.setUp()
      self.set_number(number)
      self.v_ego_kph = 40.                                                 # the car's own speed does not matter
      self.hold(ButtonType.decelCruise, TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 60)
      self.assertEqual(self.helper.v_cruise_cluster_kph, number)
    for number in (60., 45.):
      self.setUp()
      self.set_number(number)
      self.v_ego_kph = 100.
      self.hold(ButtonType.decelCruise, TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 60)
      self.assertEqual(self.helper.v_cruise_kph, 0.)

  def test_long_minus_held_while_the_pcm_number_runs_down_goes_to_zero_at_60(self):
    """route 00000076 10:17:54: from 85 the hold pulled the set number down with the PCM's and stopped at 39"""
    self.set_number(85.)
    seen = []
    self.step(events=[(ButtonType.decelCruise, True)])
    for i in range(TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 700):
      if i >= 58 and (i - 58) % 72 == 0:                                   # the PCM steps down by 5 every 0.72 s
        self.pcm_dial_kph = max(30., self.pcm_dial_kph - 5.)               # (recorded: 80 75 70 ... 30)
        self.pcm_kph = max(26., self.pcm_kph - 5.)
      self.step()
      seen.append(self.helper.v_cruise_cluster_kph)
    self.step(events=[(ButtonType.decelCruise, False)])
    above = [x for x in seen if x > 0.]
    self.assertGreater(min(above), 55.)                                    # followed the ceiling down to about 60 ...
    self.assertEqual(seen[-1], 0.)                                         # ... then straight to 0, not on to 39
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.step(n=50)
    self.assertEqual(self.helper.v_cruise_kph, 0.)                         # the release does not step again

  def test_short_minus_from_30_goes_straight_to_zero(self):
    self.engage_with_set()
    seen = []
    for _ in range(16):
      self.tap(ButtonType.decelCruise, hold_frames=3)
      seen.append(self.helper.v_cruise_cluster_kph)
    self.assertEqual(seen[:13], [85., 80., 75., 70., 65., 60., 55., 50., 45., 40., 35., 30., 0.])
    self.assertEqual(set(seen[13:]), {0.})

  def test_long_res_from_zero_returns_to_the_ceiling(self):
    self.set_number(55.)
    self.hold(ButtonType.decelCruise, TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 20)
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.hold(ButtonType.accelCruise, TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 20)
    self.assertEqual(self.helper.v_cruise_cluster_kph, self.pcm_dial_kph)

  def test_res_from_zero_returns_to_the_ceiling(self):
    self.press_down_to_zero()
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_cluster_kph, PCM_DIAL_KPH)
    self.assertAlmostEqual(self.helper.v_cruise_kph, toyota_canonical_from_dial(PCM_DIAL_KPH), delta=0.1)

  def test_res_from_zero_at_standstill_returns_to_the_ceiling(self):
    self.press_down_to_zero()
    self.v_ego_kph = 0.
    CS = self.cs([(ButtonType.accelCruise, True)]); CS.cruiseState.standstill = True
    self.helper.update_v_cruise(CS, True, is_metric=True)
    for _ in range(4):
      CS = self.cs(); CS.cruiseState.standstill = True
      self.helper.update_v_cruise(CS, True, is_metric=True)
    CS = self.cs([(ButtonType.accelCruise, False)]); CS.cruiseState.standstill = True
    self.helper.update_v_cruise(CS, True, is_metric=True)
    self.assertEqual(self.helper.v_cruise_cluster_kph, PCM_DIAL_KPH)

  def test_cancel_at_zero_then_res_returns_to_the_ceiling(self):
    self.press_down_to_zero()
    self.engaged = False
    self.pcm_kph, self.pcm_dial_kph = 120., 128.
    self.step(enabled=False, n=20)
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.step(enabled=False, events=[(ButtonType.accelCruise, True)])
    self.engaged = True
    self.step(enabled=False, events=[(ButtonType.accelCruise, False)])
    self.step(enabled=False, n=5)
    self.step(enabled=True, n=5)
    self.assertAlmostEqual(self.helper.v_cruise_kph, toyota_canonical_from_dial(128.), delta=0.1)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 128.)


class TestToyotaRapidTaps(TestToyotaSoftwareCruise):
  """Quick taps (3-4 a second) reach openpilot as ONE long assertion of the stalk bit, because the car stretches a tap
  to at least 0.447 s; the PCM steps its own number by 1 per tap, and those steps are counted (PcmTapCounter)."""

  def burst(self, button, dial_steps, release_at):
    """one assertion of the bit; dial_steps = {frame: new cluster number}; returns the set number after each frame"""
    seen = []
    self.step(events=[(button, True)])
    for i in range(1, release_at):
      if i in dial_steps:
        self.pcm_kph += dial_steps[i] - self.pcm_dial_kph
        self.pcm_dial_kph = dial_steps[i]
      self.step()
      seen.append(self.helper.v_cruise_cluster_kph)
    self.step(events=[(button, False)])
    seen.append(self.helper.v_cruise_cluster_kph)
    return seen

  def park_ceiling(self, dial=128.):
    self.engage_with_set()
    self.pcm_kph, self.pcm_dial_kph = toyota_canonical_from_dial(dial) * 1.021, dial
    self.step(n=3)

  def test_three_minus_taps_in_one_assertion(self):
    """route 0000000c: - three times, PCM steps at 0.13 / 0.46 / 0.75 s, the bit stayed up 1.2 s: used to do nothing"""
    self.park_ceiling()
    seen = self.burst(ButtonType.decelCruise, {13: 127., 46: 126., 75: 124.}, 120)
    self.assertEqual(seen[10], 86.)
    self.assertEqual(seen[15], 85.)        # the first tap as the PCM counts it, 0.13 s after the press (86 -> 85)
    self.assertEqual(seen[50], 80.)        # the second
    self.assertEqual(seen[80], 75.)        # the third
    self.assertEqual(seen[-1], 75.)        # the release adds nothing

  def test_a_single_press_shows_as_soon_as_the_pcm_counts_it(self):
    """owner 2026-12-30: the first press must show at once; it used to wait for the release of the stretched bit"""
    self.setUp()
    self.pcm_kph, self.pcm_dial_kph = toyota_canonical_from_dial(80.) * 1.021, 80.
    self.engage_with_set()
    self.pcm_kph, self.pcm_dial_kph = toyota_canonical_from_dial(120.) * 1.021, 120.
    self.step(n=3)
    seen = self.burst(ButtonType.accelCruise, {10: 121.}, 46)
    self.assertEqual(seen[8], 80.)
    self.assertEqual(seen[10], 85.)        # 0.1 s after the press, the bit is still up for another 0.35 s
    self.assertEqual(seen[-1], 85.)        # the release does not count it again

  def test_three_plus_taps_inside_a_second_from_80(self):
    self.setUp()
    self.pcm_kph, self.pcm_dial_kph = toyota_canonical_from_dial(80.) * 1.021, 80.
    self.engage_with_set()
    self.pcm_kph, self.pcm_dial_kph = toyota_canonical_from_dial(120.) * 1.021, 120.
    self.step(n=3)
    seen = self.burst(ButtonType.accelCruise, {8: 121., 48: 122., 97: 123.}, 136)   # route 00000035
    self.assertEqual([seen[20], seen[60], seen[100], seen[-1]], [85., 90., 95., 95.])

  def test_a_press_the_pcm_does_not_answer_still_counts_at_the_release(self):
    self.park_ceiling()
    seen = self.burst(ButtonType.decelCruise, {}, 46)
    self.assertEqual(seen[-2], 86.)
    self.assertEqual(seen[-1], 85.)

  def test_four_plus_taps_at_four_a_second(self):
    self.park_ceiling()
    seen = self.burst(ButtonType.accelCruise, {12: 129., 37: 131., 62: 132., 87: 133.}, 130)
    self.assertEqual(seen[-1], 105.)       # 86 -> 90 -> 95 -> 100 -> 105

  def test_two_taps_inside_a_second(self):
    self.park_ceiling()
    seen = self.burst(ButtonType.decelCruise, {12: 127., 45: 126.}, 90)
    self.assertEqual(seen[-1], 80.)        # used to count as one press: 85

  def test_a_slow_tap_that_lands_on_a_multiple_of_five_waits_for_the_next_tap_or_the_release(self):
    self.park_ceiling(127.)
    seen = self.burst(ButtonType.decelCruise, {12: 126., 70: 125.}, 115)   # 125, 0.58 s after the step before: could be the PCM lining up for a hold
    self.assertEqual(seen[100], 85.)       # the first tap is on the target, the second waits
    self.assertEqual(seen[-1], 80.)        # released with no long-press step: it was a tap
    self.setUp()
    self.park_ceiling(127.)
    seen = self.burst(ButtonType.decelCruise, {12: 126., 70: 125., 128: 124.}, 170)
    self.assertEqual(seen[100], 85.)
    self.assertEqual(seen[135], 75.)       # the third tap confirms the second: 86 -> 85 -> 80 -> 75
    self.setUp()
    self.park_ceiling(127.)
    seen = self.burst(ButtonType.decelCruise, {12: 126., 70: 125., 142: 120., 214: 115.}, 250)
    self.assertEqual(seen[-1], 85.)        # it was the PCM lining up: a tap, then a hold that only moves the ceiling

  def test_a_quick_tap_that_lands_on_a_multiple_of_five_counts_at_once(self):
    """owner 2026-12-30 evening: "take the rate as high as it goes" - every fifth tap used to wait about 0.4 s"""
    self.park_ceiling(127.)
    seen = self.burst(ButtonType.decelCruise, {12: 126., 45: 125.}, 90)    # 0.33 s after the step before: no hold fits in there
    self.assertEqual(seen[40], 85.)
    self.assertEqual(seen[46], 80.)        # with the PCM's step, not at the next tap or the release
    self.assertEqual(seen[-1], 80.)
    self.setUp()
    self.park_ceiling(128.)
    seen = self.burst(ButtonType.accelCruise, {10: 129., 30: 130., 50: 131., 70: 132., 90: 133.}, 135)   # five a second, through 130
    self.assertEqual([seen[11], seen[31], seen[51], seen[71], seen[91], seen[-1]], [90., 95., 100., 105., 110., 110.])

  def test_quick_minus_taps_at_a_low_set_number_are_not_a_long_press_to_zero(self):
    self.park_ceiling()
    for _ in range(4):
      self.tap(ButtonType.decelCruise, hold_frames=3)                      # 86 -> 85 -> 80 -> 75 -> 70
    self.tap(ButtonType.decelCruise, hold_frames=3)
    self.tap(ButtonType.decelCruise, hold_frames=3)                        # 60: a long press of - would go to 0
    self.assertEqual(self.helper.v_cruise_cluster_kph, 60.)
    seen = self.burst(ButtonType.decelCruise, {12: 127., 40: 126., 70: 124.}, 130)   # three taps, bit up 1.3 s
    self.assertEqual(seen[-1], 45.)
    self.assertNotIn(0., seen)

  def test_taps_then_a_hold_keep_the_taps_and_then_only_move_the_ceiling(self):
    """route 000000bd: +, +, then held - PCM 30 31 32 then 35 at 1.19 s and on by 5"""
    self.park_ceiling(100.)
    seen = self.burst(ButtonType.accelCruise, {4: 101., 37: 102., 119: 105., 191: 110., 263: 115.}, 300)
    self.assertEqual(seen[60], 95.)        # two taps: 86 -> 90 -> 95
    self.assertEqual(seen[-1], 95.)        # the hold after them moves the ceiling only

  def test_a_hold_whose_first_step_is_small_is_still_a_long_press(self):
    """the PCM lining up on the next multiple of 5 can be a step of 1 or 2 (84 % of the holds with one small step)"""
    self.park_ceiling(128.)
    before = self.helper.v_cruise_cluster_kph
    seen = self.burst(ButtonType.accelCruise, {57: 130., 129: 135., 201: 140.}, 240)
    self.assertEqual(set(seen), {before})
    self.setUp()
    self.pcm_kph, self.pcm_dial_kph = toyota_canonical_from_dial(64.) * 1.021, 64.
    self.engage_with_set()
    self.tap(ButtonType.decelCruise, hold_frames=3)                        # 64 -> 60 on the set number
    self.assertEqual(self.helper.v_cruise_cluster_kph, 60.)
    seen = self.burst(ButtonType.decelCruise, {57: 60., 129: 55., 201: 50.}, 240)   # 64 -> 60 is a step of 4
    self.assertEqual(seen[-1], 0.)         # long press of - at 60: straight to 0, as before

  def test_a_held_minus_goes_to_zero_with_the_pcms_own_long_step_and_res_brings_the_old_target_back(self):
    """owner 2026-12-30 21:00, route 000000bc: set 60, - held for zero while the PCM ran its number down to 50; RES
    then only came back to 51 and every further + crawled up under the ceiling cap: "after zero RES does nothing"."""
    self.setUp()
    self.pcm_kph, self.pcm_dial_kph = toyota_canonical_from_dial(60.) * 1.021, 60.
    self.engage_with_set()
    self.assertEqual(self.helper.v_cruise_cluster_kph, 60.)
    seen = self.burst(ButtonType.decelCruise, {57: 55.}, 80)      # the PCM's long-press step at 0.57 s, let go at 0.8 s
    self.assertEqual(seen[50], 60.)
    self.assertEqual(seen[58], 0.)                                # zero with that step, not at the 1 s mark
    self.assertEqual(seen[-1], 0.)                                # and the early release is not a short press
    seen = self.burst(ButtonType.accelCruise, {10: 56.}, 46)      # RES: the PCM counts it too
    self.assertEqual(seen[-1], 60.)                               # back at the 60 he had, not at the PCM's 56
    self.setUp()
    self.pcm_kph, self.pcm_dial_kph = toyota_canonical_from_dial(60.) * 1.021, 60.
    self.engage_with_set()
    seen = self.burst(ButtonType.decelCruise, {57: 55., 129: 50.}, 150)   # held longer: the PCM is at 50
    self.assertEqual(seen[-1], 0.)
    seen = self.burst(ButtonType.accelCruise, {10: 51.}, 46)
    self.assertGreaterEqual(seen[-1], 57.)                        # as far as the ceiling cap lets it (PCM + 7), not 51
    self.assertLessEqual(seen[-1], 60.)

