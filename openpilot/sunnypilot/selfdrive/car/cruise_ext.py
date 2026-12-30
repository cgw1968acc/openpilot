"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.cereal import custom
from opendbc.car.structs import car
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import get_minimum_set_speed
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import ACTIVE_STATES as SLA_ACTIVE_STATES
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import compare_cluster_target

ButtonType = car.CarState.ButtonEvent.Type
SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState

CRUISE_BUTTON_TIMER = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0,
                       ButtonType.setCruise: 0, ButtonType.resumeCruise: 0,
                       ButtonType.cancel: 0, ButtonType.mainCruise: 0}

V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255

# Toyota software set speed: the PCM will not hold the car more than roughly 8 kph above its OWN set speed even while
# openpilot commands positive acceleration. It cuts throttle somewhere above +11 and only resumes below about +7.5,
# which turns a larger gap into a speed oscillation (option1b_findings14 section 8). The driver's target is therefore
# capped at the PCM set speed plus this headroom, so the HUD never shows a number the car cannot reach.
# 7 km/h keeps the target-to-PCM gap below the ~+11 throttle-cut point (so no oscillation) while giving the + button
# more room before it hits the cap; the PCM holds the car up to about +7-8 (findings14 §8). Raised from 5 after the
# Corolla Cross reported + presses doing nothing once the target sat at the ceiling (rlog 2026-09-20, tncr18 a2e52997a8).
TOYOTA_PCM_SET_SPEED_HEADROOM_KPH = 7.
# Toyota's speedometer is NOT the canonical CAN speed. The PCM keeps its set speed in two units: SET_SPEED (internal,
# in the same units as the 0xB4 speed signal = ~true speed) and UI_SET_SPEED (what the cluster shows). Pairs read off
# the Corolla Cross while the ceiling was being long-pressed up (rlog 2026-09-25, route 47): 26->30, 50->55, 74->80,
# 93->100, 112->120, 120->128. Least squares: UI = 1.0457*internal + 2.73 (max residual 0.5, the internal value is
# an integer). The dial follows the same calibration, so a target the driver reads on the HUD must be converted on
# that line, not by the 1.021 that 0xB4/vEgo alone gives. Combined with 0xB4/vEgo = 1.021:
#   dial = TOYOTA_DIAL_SLOPE * canonical + TOYOTA_DIAL_OFFSET_KPH
# Road check the same day: a displayed 80 drove canonical 78.4 while the dial read 86; a displayed 100 drove 97.9
# and the dial read 107. The line predicts 86.4 and 107.2. (The earlier 1.014/1.021 ratios only used vEgoCluster or
# 0xB4, neither of which is the dial, hence the 7% miss.) The car drives canonical = (display - offset) / slope
# (tncr18 f89b54e8e0).
TOYOTA_DIAL_SLOPE = 1.0457 * 1.021
TOYOTA_DIAL_OFFSET_KPH = 2.23  # 2.73 measured; -0.2 on 2026-09-26 so the dial sits ~0.2 above the set number instead of
                                #  fractionally below it (the driver saw the dial round down to N-1 at times); another
                                #  -0.3 on 2026-12-30: "set 70, the dash reads 69" (routes b7 / bc: the car held 63.24
                                #  for a target of 63.20, so the dash itself is that much under the line at 70)
# A long press is how the driver moves the PCM's own number (this car steps it by 1 every ~0.25 s while held). With
# openpilot owning the set speed, the driver uses a long press to park the PCM ceiling high (e.g. 120) once per drive
# and openpilot's own target is left untouched by it; short presses then move openpilot's target by the custom
# increment underneath that ceiling (findings14 §15, tncr18 47f4349310).


# Owner 2026-12-18 00:30 on tncrb: "a long press of - goes to zero when the speed is 60 or below, and at 30 a short
# press of - goes to zero as well."
LONG_MINUS_ZERO_BELOW_KPH = 60.       # the set number: a long press of - goes to 0 from here or below
SHORT_MINUS_ZERO_FROM_DIAL_KPH = 30.  # the set number: one short - from here or below goes straight to 0


# Rapid taps (owner 2026-12-30: "can quick repeated presses, 3-4 a second, be made to work?"). The stalk bits in CLUTCH
# (0x361) are stretched by the car: a tap is never shorter than 0.447 s on the bus (5,336 presses, routes 09-15..12-28),
# so taps less than about half a second apart arrive as ONE long assertion. Two taps then counted as one press, and
# three or more ran past the long-press threshold and did nothing at all (41 of 45 on the tncr branches) - or, with -
# at a set number of 60 or below, went to 0 as a "long press". The PCM, however, does see every tap: its own number
# steps by 1 per tap (209 merged bursts: steps down to 0.16 s apart, median 0.38 s, none missed), 0.3-0.45 s before
# the stretched bit drops. A real hold looks different: one step of 1 at ~0.12 s, then the PCM lines its number up
# on the next multiple of 5 and goes on in steps of 5 every 0.73 s.
# So while + or - is asserted the steps of the cluster number are counted:
#   - a step of 1 (2 where the cluster scale skips a number) in the press direction is a tap;
#   - a step of 3 or more, or one against the press direction, is the PCM's long press: counting stops;
#   - a later step that lands ON a multiple of 5 could be a tap or the PCM lining up for its long press. It waits:
#     another tap step or the release confirms it, a long-press step discards it.
# Every tap moves the target as the PCM counts it, the first one too (owner 2026-12-30: "the first press has to show
# at once, or my ordinary single press reacts late") - about 0.1 s after the press instead of at the release of the
# stretched bit, 0.45 s or more. That is safe because the two cases are apart in time: the first step of a tap comes
# 0.10 s after the bit (99 % within 0.22 s, 3,271 presses), the first step of a hold - the PCM lining up - not before
# 0.53 s (449 holds). So a first step inside TAP_FIRST_T is a tap; a later first step that lands on a multiple of 5
# waits like any other. A press the PCM does not answer (its number at a limit) is still applied at the release.
# Owner 2026-12-30 evening, after driving it: "good, repeated presses react faster - take the rate as high as it goes."
# The only wait left on our side was that step ON a multiple of 5: 91 of the 771 steps of 256 recorded bursts (every
# fifth tap), kept back 0.39 s (median) until the next step or the release. Inside a run of taps it cannot be the PCM
# lining up: that needs the stalk held 0.53 s, counted from a press that comes after the previous tap's step. So a
# step within TAP_NEXT_T of the step before it counts at once (92 % of those 91; the rest wait as before). Nothing
# else is in the way: the cluster number is as early as the PCM's own set speed (0x1D3, median 0.01 s apart), no step
# of a burst was ever 2, and the PCM itself answers 0.10 s after each press (steps 0.20 s apart at the fast 5 %,
# i.e. five a second, 0.16 s at the shortest clean ones).
TAP_STEP_MAX = 2      # cluster units: the largest step that is still one tap
TAP_GRID = 5          # the PCM's long press lines its number up on multiples of this
TAP_FIRST_T = 0.35    # s from the press: a first step this early is a tap, the PCM's long press starts at 0.53 s or later
TAP_NEXT_T = 0.50     # s after the previous step: a step this soon is another tap, also when it lands on a multiple of 5
TAP_DT = 0.01         # s, the set speed runs with card at 100 Hz


class PcmTapCounter:
  def __init__(self) -> None:
    self.button: int | None = None
    self.dial = 0
    self.taps = 0        # confirmed taps of this press
    self.pending = 0     # a step that may be the PCM lining up for a long press
    self.long = False    # the PCM is in its long press
    self.applied = 0     # taps already put on the target
    self.frames = 0      # cycles since the press
    self.step_frame: int | None = None   # cycle of the last counted step

  def start(self, button: int, dial: int) -> None:
    self.button, self.dial, self.taps, self.pending, self.long, self.applied = button, dial, 0, 0, False, 0
    self.frames, self.step_frame = 0, None

  def stop(self) -> None:
    self.button = None

  def update(self, dial: int, sign: int) -> None:
    self.frames += 1
    step = (dial - self.dial) * sign
    self.dial = dial
    if step == 0 or self.long:
      return
    if step < 0 or step > TAP_STEP_MAX:
      self.long, self.pending = True, 0
      return
    early_first = self.taps == 0 and self.pending == 0 and self.frames * TAP_DT <= TAP_FIRST_T
    quick = self.step_frame is not None and (self.frames - self.step_frame) * TAP_DT <= TAP_NEXT_T
    self.step_frame = self.frames
    self.taps += self.pending
    self.pending = 0
    if dial % TAP_GRID == 0 and not early_first and not quick:
      self.pending = 1
    else:
      self.taps += 1

  def release(self) -> None:
    if not self.long:
      self.taps += self.pending
    self.pending = 0

  @property
  def burst(self) -> bool:
    """two or more taps in this press (counting one that still waits), and no long press"""
    return self.button is not None and not self.long and self.taps + self.pending >= 2

  @property
  def due(self) -> int:
    """taps not yet put on the target"""
    return max(0, self.taps - self.applied)


def toyota_dial_from_canonical(kph: float) -> float:
  if kph <= 0.0:
    return 0.0  # the stop target (set speed 0) shows 0
  dial = TOYOTA_DIAL_SLOPE * kph + TOYOTA_DIAL_OFFSET_KPH
  # the canonical target is kept to 0.1, which can put the dial number 0.1 off the integer the driver dialed; snap
  # back onto it so the HUD shows the round number and the +/- snap grid keeps working
  nearest = round(dial)
  return float(nearest) if abs(dial - nearest) < 0.15 else round(dial, 1)


def toyota_canonical_from_dial(kph: float) -> float:
  return max(0.0, (kph - TOYOTA_DIAL_OFFSET_KPH) / TOYOTA_DIAL_SLOPE)


def update_manual_button_timers(CS: car.CarState, button_timers: dict[car.CarState.ButtonEvent.Type, int]) -> None:
  # increment timer for buttons still pressed
  for k in button_timers:
    if button_timers[k] > 0:
      button_timers[k] += 1

  for b in CS.buttonEvents:
    if b.type.raw in button_timers:
      # Start/end timer and store current state on change of button pressed
      button_timers[b.type.raw] = 1 if b.pressed else 0


class VCruiseHelperSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> None:
    self.CP = CP
    self.CP_SP = CP_SP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.params = Params()
    self.v_cruise_min = 0
    self.enabled_prev = False

    self.custom_acc_enabled = self.params.get_bool("CustomAccIncrementsEnabled")
    self.short_increment = self.params.get("CustomAccShortPressIncrement", return_default=True)
    self.long_increment = self.params.get("CustomAccLongPressIncrement", return_default=True)

    self.enable_button_timers = CRUISE_BUTTON_TIMER

    # Speed Limit Assist
    self.sla_state = SpeedLimitAssistState.disabled
    self.prev_sla_state = SpeedLimitAssistState.disabled
    self.has_speed_limit = False
    self.speed_limit_final_last = 0.
    self.speed_limit_final_last_kph = 0.
    self.prev_speed_limit_final_last_kph = 0.
    self.req_plus = False
    self.req_minus = False

    self.v_cruise_planner_kph = V_CRUISE_UNSET  # what the longitudinal planner tracks, see pcm_ceiling_sp
    # Toyota software set speed: remember how cruise was (re)engaged so a RES resume keeps openpilot's own target
    # (tncr18 30449669e7)
    self._toyota_frame = 0
    self._toyota_last_press: tuple[int | None, int] = (None, -10**9)
    self._toyota_engaged_prev = False
    self._toyota_engaged_by_set = True
    self._toyota_taps = PcmTapCounter()
    self._toyota_before_zero = 0.0  # the last target above 0, for RES / + from the stop target

  def read_custom_set_speed_params(self) -> None:
    self.custom_acc_enabled = self.params.get_bool("CustomAccIncrementsEnabled")
    self.short_increment = self.params.get("CustomAccShortPressIncrement", return_default=True)
    self.long_increment = self.params.get("CustomAccLongPressIncrement", return_default=True)

  def update_v_cruise_delta(self, long_press: bool, v_cruise_delta: float) -> tuple[bool, float]:
    if not self.custom_acc_enabled:
      v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
      return long_press, v_cruise_delta

    # Apply user-specified multipliers to the base increment
    short_increment = np.clip(self.short_increment, 1, 10)
    long_increment = np.clip(self.long_increment, 1, 10)

    actual_increment = long_increment if long_press else short_increment
    round_to_nearest = actual_increment in (5, 10)
    v_cruise_delta = v_cruise_delta * actual_increment

    return round_to_nearest, v_cruise_delta

  def get_minimum_set_speed(self, is_metric: bool) -> None:
    if self.software_pcm_cruise_speed:
      # Toyota software set speed (tncr, owner 2026-10-27): the -5 presses go on below 30 km/h down to 0, a stop
      # target - with no lead the car slows on the eco schedule and stops (accel_controller.py); RES resumes to the
      # PCM ceiling (resume_to_ceiling_sp)
      self.v_cruise_min = 0
      return
    if self.CP_SP.pcmCruiseSpeed:
      self.v_cruise_min = V_CRUISE_MIN
      return

    self.v_cruise_min = get_minimum_set_speed(is_metric)

  def update_enabled_state(self, CS: car.CarState, enabled: bool) -> bool:
    # special enabled state for non pcmCruiseSpeed, unchanged for non pcmCruise
    if not self.CP_SP.pcmCruiseSpeed:
      update_manual_button_timers(CS, self.enable_button_timers)
      button_pressed = any(self.enable_button_timers[k] > 0 for k in self.enable_button_timers)

      if enabled and not self.enabled_prev:
        self.enabled_prev = not button_pressed
        enabled = False
      elif not enabled:
        self.enabled_prev = enabled

      return enabled and self.enabled_prev

    return enabled

  def update_speed_limit_assist(self, is_metric, LP_SP: custom.LongitudinalPlanSP) -> None:
    resolver = LP_SP.speedLimit.resolver
    self.has_speed_limit = resolver.speedLimitValid or resolver.speedLimitLastValid
    self.speed_limit_final_last = LP_SP.speedLimit.resolver.speedLimitFinalLast
    self.speed_limit_final_last_kph = self.speed_limit_final_last * CV.MS_TO_KPH
    self.sla_state = LP_SP.speedLimit.assist.state
    self.req_plus, self.req_minus = compare_cluster_target(self.v_cruise_cluster_kph * CV.KPH_TO_MS,
                                                           self.speed_limit_final_last, is_metric)

  @property
  def update_speed_limit_final_last_changed(self) -> bool:
    return self.has_speed_limit and bool(self.speed_limit_final_last_kph != self.prev_speed_limit_final_last_kph)

  def update_speed_limit_assist_pre_active_confirmed(self, button_type: car.CarState.ButtonEvent.Type) -> bool:
    if self.sla_state == SpeedLimitAssistState.preActive or self.prev_sla_state == SpeedLimitAssistState.preActive:
      if button_type == ButtonType.decelCruise and self.req_minus:
        return True
      if button_type == ButtonType.accelCruise and self.req_plus:
        return True

    return False

  def update_speed_limit_assist_v_cruise_non_pcm(self) -> None:
    if self.sla_state in SLA_ACTIVE_STATES and (self.prev_sla_state not in SLA_ACTIVE_STATES or
                                                self.update_speed_limit_final_last_changed):
      self.v_cruise_kph = np.clip(round(self.speed_limit_final_last_kph, 1), self.v_cruise_min, V_CRUISE_MAX)

    self.prev_sla_state = self.sla_state
    self.prev_speed_limit_final_last_kph = self.speed_limit_final_last_kph

  def apply_dial_cruise_delta_sp(self, delta_kph: float) -> bool:
    """Toyota software set speed: apply a delta in DISPLAY (speedometer) space and keep the canonical target on the
    dial's calibration line, so the set number the driver sees and snaps on lands on the speedometer's scale (tncr18
    8a4cb53d8a + f89b54e8e0). The display number is re-derived from the bounded canonical target, so both stay inside
    [v_cruise_min, V_CRUISE_MAX]. Stock calls this only for the software set speed; always handled."""
    new_kph = toyota_canonical_from_dial(self.v_cruise_cluster_kph + delta_kph)
    self.v_cruise_kph = round(float(np.clip(new_kph, self.v_cruise_min, V_CRUISE_MAX)), 1)
    self.v_cruise_cluster_kph = toyota_dial_from_canonical(self.v_cruise_kph)
    return True

  def mirror_pcm_target_sp(self, CS, v_cruise_kph: float) -> float:
    """A fresh SET mirrors the PCM: keep the cluster's number and drive the canonical speed that puts the dial on it
    (the PCM's own SET_SPEED is in 0xB4 units and would land ~2 km/h high on the dial, tncr18 f89b54e8e0)."""
    if self.software_pcm_cruise_speed and CS.cruiseState.speedCluster > 0:
      return round(toyota_canonical_from_dial(self.v_cruise_cluster_kph), 1)
    return v_cruise_kph

  def hold_own_target_sp(self, CS, _enabled: bool) -> bool:
    """Toyota software set speed only. While cruise is cancelled (brake, CANCEL) and through a RES resume, openpilot's
    own target is kept. Only a fresh SET (or an engagement we did not see a RES press for) mirrors the PCM, whose
    number then equals the current speed. Never holds before the target is initialized (tncr18 30449669e7)."""
    if not (self.software_pcm_cruise_speed and self.software_pcm_cruise_initialized):
      return False

    self._toyota_frame += 1
    for b in CS.buttonEvents:
      if b.pressed and b.type in (ButtonType.accelCruise, ButtonType.decelCruise):
        self._toyota_last_press = (b.type.raw, self._toyota_frame)

    engaged = CS.cruiseState.enabled
    if engaged and not self._toyota_engaged_prev:
      press_type, press_frame = self._toyota_last_press
      resumed_with_res = press_type == ButtonType.accelCruise and self._toyota_frame - press_frame < 150
      self._toyota_engaged_by_set = not resumed_with_res
      if resumed_with_res and self.v_cruise_kph == 0:
        self.resume_to_ceiling_sp(CS)  # cancelled while stopping to 0: RES goes back up to the ceiling
    self._toyota_engaged_prev = engaged

    if _enabled:
      return False  # the software set speed branch owns the target
    if not engaged:
      return True   # cancelled: hold
    return not self._toyota_engaged_by_set  # engagement transition frames: hold after RES, mirror after SET

  def resume_to_ceiling_sp(self, CS) -> None:
    """From the stop target (0): the target goes back to the PCM ceiling, the number on the dash (owner 2026-10-27)."""
    ceiling_dial = CS.cruiseState.speedCluster * CV.MS_TO_KPH
    if ceiling_dial <= 0.0:
      return
    target = toyota_canonical_from_dial(ceiling_dial)
    # Owner 2026-12-30 21:00 (route 000000bc): "after going to zero RES does nothing". He had set 60 and held - for
    # zero; while it was held the PCM ran its own number down 60 -> 55 -> 50, so RES came back to 51 and every further
    # + only gave what the ceiling cap let through (55, 60, 63.7, 64.8 ..). The target he had before the zero is taken
    # again when it is above the PCM's number, as far as the ceiling cap allows (the PCM holds no more than that).
    if self._toyota_before_zero > target and CS.cruiseState.speed > 0:
      target = min(self._toyota_before_zero, CS.cruiseState.speed * CV.MS_TO_KPH + TOYOTA_PCM_SET_SPEED_HEADROOM_KPH)
    self.v_cruise_kph = round(float(np.clip(target, self.v_cruise_min, V_CRUISE_MAX)), 1)
    self.v_cruise_cluster_kph = toyota_dial_from_canonical(self.v_cruise_kph)

  def pcm_ceiling_sp(self, CS) -> None:
    """Toyota software set speed only. The PCM will not hold the car more than ~8 kph above its own set speed
    (findings14 §8), so the driver's target is capped at the PCM number + headroom. The driver raises that ceiling
    with a long press (the PCM steps by 1 every ~0.25 s while held); openpilot's target does not move on a long press.
    The planner target equals the driver's target after the cap. Other brands and PCM mirroring are untouched
    (tncr18 ce25c42170 + cefe9d7fe4)."""
    self.v_cruise_planner_kph = self.v_cruise_kph

    if not (self.software_pcm_cruise_speed and self.software_pcm_cruise_initialized and CS.cruiseState.speed > 0):
      return

    pcm_kph = round(CS.cruiseState.speed * CV.MS_TO_KPH, 1)

    self.v_cruise_kph = min(self.v_cruise_kph, round(pcm_kph + TOYOTA_PCM_SET_SPEED_HEADROOM_KPH, 1))
    # show the set speed on the speedometer's scale so set number == speedometer reading at every speed
    self.v_cruise_cluster_kph = toyota_dial_from_canonical(self.v_cruise_kph)
    self.v_cruise_planner_kph = self.v_cruise_kph

  def long_minus_to_zero_sp(self, CS, is_metric) -> None:
    """Software set speed (Toyota): once - has been held past a short press (1 s) the target goes straight to the stop
    target 0 and stays there however long - stays held (port of dpcr toyota_set_speed.repeat_long_minus, owner
    2026-11-17; on tncrb 2026-12-17: "the long press of - does not go to zero, bring that over too", then: "only when
    the speed is 60 or below" - corrected by the owner on 2026-12-18: the SET speed, the number shown). The PCM's own
    number stays what it is: the ceiling RES / + returns to. It depends on the set number alone: not on the car's
    speed and not on the gas pedal (owner 2026-12-18; dpcr kept the target at the current speed while overriding).
    The release of such a press is ignored by software_pcm_short_press_sp.

    Checked on every cycle of the hold, not only at the 1 s mark (owner 2026-12-19, route 00000076 10:17:54: set
    number 85, - held 12.7 s - the PCM's number ran down from 97 to 30 and pulled the set number with it through the
    ceiling cap, 85 -> 80 -> ... -> 39, and it never went to 0 because 85 was above 60 at the one moment that was
    looked at). Now a held - goes to 0 as soon as the set number is 60 or below, whenever that happens in the hold."""
    # the PCM's own long-press step (0.53 s or later, PcmTapCounter.long) shows the hold before the 1 s mark does: the
    # driver sees 0 and lets go sooner, and the PCM's number - the ceiling - is run down by one step less (2026-12-30)
    pcm_long = self._toyota_taps.button == ButtonType.decelCruise and self._toyota_taps.long and self.button_timers[ButtonType.decelCruise] > 0
    if self.button_timers[ButtonType.decelCruise] <= self.cruise_long_press_frames and not pcm_long:
      return
    if not self.button_change_states[ButtonType.decelCruise]["enabled"]:
      return
    if self._toyota_taps.button == ButtonType.decelCruise and self._toyota_taps.burst:
      return  # quick taps that arrived as one long assertion, not a long press (PcmTapCounter)
    if self.v_cruise_cluster_kph > LONG_MINUS_ZERO_BELOW_KPH + 0.05:
      return  # set number above 60: a long press only moves the PCM's number, as before
    delta_kph = 0. - self.v_cruise_cluster_kph
    if self.v_cruise_kph > 0. and delta_kph < 0.:
      self._apply_software_pcm_cruise_delta(delta_kph, is_metric)

  def software_pcm_short_press_sp(self, CS, is_metric) -> bool:
    """Software set speed (Toyota): apply EVERY short-press release this cycle, in order, so rapid +/- taps
    accumulate. Each press uses the same snap-or-add rule as a single press (a custom increment of 5/10 snaps the
    displayed number to the nearest multiple in the press direction, otherwise it steps by the increment), so the
    set speed stays on round numbers. A long press (held beyond the threshold) only moves the PCM ceiling and is not
    counted. It need not keep up with the taps in real time; N taps land N steps (tncr18 2d2dd4a0ee + 2b4c19d9e8).
    Returns True when it handled the presses (Toyota software set speed), False to let stock handle them."""
    if not self.software_pcm_cruise_speed:
      return False
    if self.v_cruise_kph > 0:
      self._toyota_before_zero = self.v_cruise_kph
    self._count_pcm_taps_sp(CS, is_metric)
    self.long_minus_to_zero_sp(CS, is_metric)
    for b in CS.buttonEvents:
      if b.type.raw not in self.button_timers or b.pressed:
        continue
      hold = self.button_timers[b.type.raw]
      if hold <= 0:
        continue  # spurious
      taps = self._toyota_taps
      if taps.button == b.type.raw:
        pcm_long_minus = taps.long and b.type.raw == ButtonType.decelCruise
        taps.release()
        self._apply_due_taps_sp(CS, is_metric)
        handled = taps.applied > 0
        taps.stop()
        if handled or pcm_long_minus:
          continue  # a burst of taps: each one was applied as the PCM counted it; a - the PCM took as a hold is no tap
      st = self.button_change_states[b.type.raw]
      if b.type.raw == ButtonType.accelCruise and self.v_cruise_kph == 0 and st["enabled"]:
        # set speed 0 (stopping or stopped): RES / +, short or long, goes back up to the ceiling (dpcr, road 11-06
        # 00:03:41: a long RES left the target at 0)
        self.resume_to_ceiling_sp(CS)
        continue
      if hold > self.cruise_long_press_frames:
        continue  # a long press of + only moves the PCM ceiling; a long press of - went to 0 while held
      self._short_press_step_sp(CS, b.type.raw, is_metric)
    return True

  def _short_press_step_sp(self, CS, button: int, is_metric: bool) -> bool:
    """One short press of + or - on the software set speed. False when the press does not count (see the checks)."""
    # stock cruise.py imports this module, so its button tables are imported here, at call time
    from openpilot.selfdrive.car.cruise import CRUISE_INTERVAL_SIGN, CRUISE_NEAREST_FUNC, IMPERIAL_INCREMENT
    base = 1. if is_metric else IMPERIAL_INCREMENT
    st = self.button_change_states[button]
    if button == ButtonType.accelCruise and (st["standstill"] or CS.cruiseState.standstill):
      return False
    if not st["enabled"]:
      return False
    if self.update_speed_limit_assist_pre_active_confirmed(button):
      return False

    round_to_nearest, delta = VCruiseHelperSP.update_v_cruise_delta(self, False, base)
    ref = self.v_cruise_cluster_kph
    if round_to_nearest and ref % delta != 0:  # snap the displayed number onto the increment grid
      ref_new = CRUISE_NEAREST_FUNC[button](ref / delta) * delta
    else:
      ref_new = ref + delta * CRUISE_INTERVAL_SIGN[button]
    to_zero = button == ButtonType.decelCruise and ref <= SHORT_MINUS_ZERO_FROM_DIAL_KPH + 0.05
    if to_zero:
      ref_new = 0.  # set number 30 or below: one short - goes straight to the stop target (dpcr 2026-11-07)
    delta_kph = ref_new - ref
    # if SET is tapped while overriding, do not lower the target below the current speed - except the step to 0,
    # which depends on the set number alone (owner 2026-12-18)
    if CS.gasPressed and delta_kph < 0. and not to_zero:
      delta_kph = max(delta_kph, CS.vEgo * CV.MS_TO_KPH - self.v_cruise_kph)
    self._apply_software_pcm_cruise_delta(delta_kph, is_metric)
    return True

  def _count_pcm_taps_sp(self, CS, is_metric: bool) -> None:
    """Quick taps reach us as one long assertion of the stalk bit; the PCM counts each of them on its own number
    (PcmTapCounter). Follow that number while + or - is asserted and apply each tap as it is counted."""
    taps = self._toyota_taps
    dial = int(round(CS.cruiseState.speedCluster * (CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH)))  # the cluster's own unit
    for b in CS.buttonEvents:
      if b.pressed and b.type.raw in self.button_timers:
        taps.start(b.type.raw, dial)
    if taps.button is None:
      return
    released = any(not b.pressed and b.type.raw == taps.button for b in CS.buttonEvents)
    if self.button_timers[taps.button] <= 0 and not released and not any(b.pressed for b in CS.buttonEvents):
      taps.stop()  # the press ended while we were not looking (not enabled)
      return
    if self.v_cruise_kph == 0 and taps.button == ButtonType.accelCruise:
      return  # from the stop target + goes back to the ceiling on its release
    taps.update(dial, +1 if taps.button == ButtonType.accelCruise else -1)
    self._apply_due_taps_sp(CS, is_metric)

  def _apply_due_taps_sp(self, CS, is_metric: bool) -> None:
    taps = self._toyota_taps
    for _ in range(taps.due):
      if not self._short_press_step_sp(CS, taps.button, is_metric):
        break
      taps.applied += 1
