"""
dragonpilot (dppb, Corolla Altis Hybrid): the steering takes over gradually when lateral control becomes active.

Owner 2026-12-16 (bookmark 11:35:41, route 00000206): "at low speed it sways left and right badly" -> "it seems to
happen when the car is not on a straight track when the self-driving starts".

What the logs show (11 routes 12-06..12-16, 61 activations below 30 km/h, most of them the car pulling away - lateral
becomes active as the wheels start to turn):
- the wheel near straight and still when it activates (28): torque at its limit 3 % of the next 8 s, wheel swing 15 deg
  (medians); the wheel turned or still turning (33): 65 % and 186 deg. Hands off only: about 2 of 19 sway against 8 of 11.
- 11:35:30: active at 15 km/h with the wheel at -26 deg unwinding after a sharp turn. The torque controller's gain is
  very high at low speed (KP 250 at 1 m/s .. 2 at 15 m/s), so the request went to full torque at once; Toyota's torque
  rate limit lets the sent torque follow only at ~1.0 per second, the wheel overshot, the request flipped to full the
  other way: +44 / -62 / +88 / -77 deg, one swing every ~3 s.
The 11-17 attempt (KP x0.4 below 10 km/h plus a low-pass on the desired curvature, dc0624c40) was felt worse and
reverted: it still saturated and added lag. Nothing of that kind here - no gain change, no filter.

Here only the AUTHORITY grows after an activation: for RAMP_T seconds the torque request is limited to
steer_max * t / RAMP_T. An activation with the wheel where the controller wants it asks for little torque, stays
inside that limit and is not changed at all; one that would have kicked to full torque builds up instead. After
RAMP_T nothing is limited. A drop-out shorter than BLIP_T (a momentary fault flag) does not restart the ramp.
"""

RAMP_T = 2.5   # s
BLIP_T = 0.5   # s


class LatEngageSoft:
  def __init__(self, dt: float):
    self.dt = dt
    self.t = RAMP_T      # time since the activation (saturates at RAMP_T)
    self.off_t = BLIP_T  # time inactive

  def update(self, active: bool, torque: float, steer_max: float) -> float:
    if not active:
      self.off_t = min(self.off_t + self.dt, BLIP_T)
      return torque
    if self.off_t >= BLIP_T:
      self.t = 0.0
    self.off_t = 0.0
    if self.t >= RAMP_T:
      return torque
    self.t += self.dt
    lim = steer_max * min(self.t / RAMP_T, 1.0)
    return max(-lim, min(lim, torque))
