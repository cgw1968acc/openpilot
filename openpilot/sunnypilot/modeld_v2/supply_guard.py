# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Hand the driving back to the small model in good order when the chestnut dock's 12 V supply leaves 9 - 16 V
(owner 2026-12-28: "set the 16 to 9 V upper and lower limits for me, I will test it for a while").

What it is for: when the supply really gives way the GPU's link drops in the middle of a frame ('AMD failed with -1',
12-17: three times with the supply at 8.4 - 8.5 V). Leaving the big model one step earlier is the same fallback
(modeld's own: the small model takes over, eased in, no disengagement), only not in the middle of a failing run.
It does not keep the GPU alive and it protects neither the socket nor the battery.

  above V_MAX (16.0 V)                    at once: no 12 V car system gives that, the dock is not built for more
  below V_MIN (9.0 V) for LOW_T (0.5 s)   not on a single reading: fed from the cigarette socket (~0.22 ohm) the
                                          supply dips under every current pulse of the model

The numbers are from this car (Corolla Cross Hybrid, 31 routes 12-22..12-25, the dock's own readings at 10 Hz):
the big model runs with 9 - 10 V for 1 % of the time, lowest 8.8 V; the five heaviest routes (4.1 h): under 9.0 V
62 times, never longer than 0.30 s; under 9.5 V 2932 times, the longest 0.51 s; highest ever 13.96 V.
This class replayed over all 34 routes (9.6 h of readings with the link up): 0 faults at 9.0 V / 0.5 s (also 0 at
9.5 V / 0.5 s, which the longest dip misses by one reading); a plain 11.4 V limit would have tripped 54739 times in
17 routes, 11.9 V 85387 times.

Only readings of a valid chestnutState message count, each message once (the bridge is read at 10 Hz), and a reading
of 0 mV is "not read", not "0 V": a dead supply is the link drop's business. After the fallback the big model comes
back the usual way (big_model_retry.py: in place once openpilot is disengaged, else the Park / MAIN-off cycle); the
supply is not looked at while the small model runs.
"""
V_MAX_MV = 16000
V_MIN_MV = 9000
LOW_T = 0.5  # s


class SupplyFault(RuntimeError):
  pass


class SupplyGuard:
  def __init__(self):
    self.low_since: float | None = None

  def reset(self) -> None:
    self.low_since = None

  def fault(self, t: float, voltage_mv: int) -> str | None:
    """one new supply reading at time t (s): the reason to leave the big model now, or None"""
    if voltage_mv <= 0:
      return None
    if voltage_mv > V_MAX_MV:
      return f"{voltage_mv} mV above {V_MAX_MV} mV"
    if voltage_mv >= V_MIN_MV:
      self.low_since = None
      return None
    if self.low_since is None:
      self.low_since = t
    if t - self.low_since >= LOW_T:
      return f"under {V_MIN_MV} mV for {t - self.low_since:.2f} s, now {voltage_mv} mV"
    return None

  def check_sp(self, sm, big: bool) -> None:
    """called before every run of the model: raises SupplyFault while the big model runs outside the window"""
    if not big:
      self.reset()
      return
    if not (sm.updated['chestnutState'] and sm.valid['chestnutState']):
      return
    reason = self.fault(sm.logMonoTime['chestnutState'] * 1e-9, sm['chestnutState'].supplyVoltage)
    if reason is not None:
      self.reset()
      raise SupplyFault(f"chestnut supply {reason}")
