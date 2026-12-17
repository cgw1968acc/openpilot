# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Reload the big model without restarting the car (owner 2026-12-17: "I cannot keep restarting the car, change it").

When the big model fails while driving (routes 0000005c 22:11:55 and 0000005d 22:21:07: 'AMD failed with -1', the
GPU's PCIe link dropped, 12 V supply sagging to 8.5 V under 11.7 A) modeld falls back to the small model and stock
stays there until the next ignition cycle ("Restart the car to retry").

This asks for the existing onroad cycle (OnroadCycleRequested, the same mechanism the stock load failure and the
settings use) once the car is in PARK: every onroad process restarts and modeld loads the big model again, about
half a minute, the car does not have to be switched off.

Why only in Park: the cycle stops openpilot completely for that time. In Park the car cannot move. At a red light in
D it would drop the longitudinal standstill hold and the automatic brake hold, and the car would creep. Loading the
big model in the background while the small one keeps driving was not done: it would have to re-open a GPU device
that tinygrad holds in an error state from inside the process that must not stop, and that cannot be tried without
the failing hardware on the bench.

  failed (once)        -> armed
  armed, Park for PARK_T, openpilot not engaged -> request one cycle, disarmed (the new modeld starts clean)
A failure of the load after the cycle is stock's business (its own single retry, then the small model).
"""
PARK_T = 2.0  # s in Park before the cycle is requested


class BigModelRetry:
  def __init__(self, dt: float):
    self.dt = dt
    self.armed = False
    self.park_t = 0.0

  def failed(self) -> None:
    self.armed = True
    self.park_t = 0.0

  def update(self, in_park: bool, engaged: bool) -> bool:
    """True exactly once: request the onroad cycle now"""
    if not self.armed:
      return False
    self.park_t = self.park_t + self.dt if (in_park and not engaged) else 0.0
    if self.park_t < PARK_T:
      return False
    self.armed = False
    return True
