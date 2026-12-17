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
  armed, openpilot fully disengaged for RECOVER_T -> recover_in_place() once; success: big model back, disarmed
  still armed, Park for PARK_T, openpilot not engaged -> request one cycle, disarmed (the new modeld starts clean)
The same cycle is requested when the driver switches the cruise MAIN off for PARK_T (owner 2026-12-17: "the big
model came back after the update restarted openpilot - so let me switch MAIN off and have it restart"). With MAIN
off openpilot controls nothing and the driver is driving, so nothing is taken away by the cycle; it is what
tn_autoupdate already does when it installs in Drive with MAIN off. No need to stop the car.

A failure of the load after the cycle is stock's business (its own single retry, then the small model).
"""
from openpilot.common.swaglog import cloudlog

PARK_T = 2.0     # s in Park, or with the cruise MAIN switch off, before the cycle is requested
RECOVER_T = 0.5  # s with openpilot fully disengaged before the in-place recovery is tried


def recover_in_place(big_model) -> bool:
  """
  Bring the failed big model back inside the running modeld, no reload (owner 2026-12-17: "I want B", the automatic
  way; tested first with the car parked at the roadside).

  tinygrad's own hang recovery for this GPU (ops_amd: reset the compute engine, re-init SDMA, clear the link's error
  word, reset the USB transfers) and then the model's own warmup: one run on dummy frames, which raises if the GPU
  reports an error or the output is not finite, and which clears the recurrent inputs. The weights stay in the GPU's
  memory, so this takes a fraction of a second instead of the 10 s load.

  It runs in modeld's main thread on purpose: tinygrad is not thread-safe and the small model runs in this thread.
  The model output can pause for as long as this takes, so the caller only asks for it while openpilot is fully
  disengaged (after a failure it is: bigModelFailed is a soft disable).
  It cannot help if the GPU lost its state (power dip that reset it): then the warmup fails and the Park cycle
  below stays armed.
  """
  try:
    from tinygrad import Device
    dev = Device[big_model.DEV]
    if getattr(dev, "can_recover", False):
      dev.iface._collect_interrupts(reset=True)
    big_model.warmup()
    return True
  except Exception:
    cloudlog.exception("big model in-place recovery failed")
    return False


class BigModelRetry:
  def __init__(self, dt: float):
    self.dt = dt
    self.armed = False
    self.tried = False
    self.idle_t = 0.0
    self.park_t = 0.0

  def failed(self) -> None:
    self.armed = True
    self.tried = False
    self.idle_t = 0.0
    self.park_t = 0.0

  def recover_due(self, disengaged: bool) -> bool:
    """True exactly once per failure: try the in-place recovery now"""
    if not self.armed or self.tried:
      return False
    self.idle_t = self.idle_t + self.dt if disengaged else 0.0
    if self.idle_t < RECOVER_T:
      return False
    self.tried = True
    return True

  def recovered(self) -> None:
    self.armed = False

  def update(self, in_park: bool, engaged: bool, main_off: bool = False) -> bool:
    """True exactly once: request the onroad cycle now (only after the in-place recovery was tried and failed)"""
    if not self.armed or not self.tried:
      return False
    self.park_t = self.park_t + self.dt if ((in_park or main_off) and not engaged) else 0.0
    if self.park_t < PARK_T:
      return False
    self.armed = False
    return True
