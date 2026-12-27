"""
dragonpilot (dpcr, Corolla Cross): when the urgent brake is on - shared by the planner (dragonpilot urgent_brake.py,
which shapes the brake) and the Toyota send side (carcontroller, which then sends that brake as is: no soft onset, no
PID back-off), so both decide from the same radar lead with the same rules.

The switch is the decel needed to stop GAP behind where the lead will stop, from the present speed and distance:
  need = v^2 / (2 (dRel + lead's stopping distance - GAP - v T_REACT)),  lead's stopping distance = vLead^2 / (2 |aLead|)
  (a lead that is not braking: the closing speed against the gap)
ON at v >= V_ON when need >= NEED_ON (a moving lead) or NEED_ON_STOPPED (a stopped lead); within CUTIN_T of a cut-in
(a lead appearing / jumping CUTIN_JUMP closer within CUTIN_HW x v at >= CUTIN_V) when need >= CUTIN_NEED (then without
the soft start). OFF when need < NEED_OFF or v < V_OFF. History and numbers: see urgent_brake.py.

dppb (Corolla Altis), owner 2026-12-16 (route 0000020a 15:33:18, bookmark 15:33:30, 1ebed3728: "again a rather heavy
brake ... do not give this much force"): the "regime" rule is gone - until now the switch also came on AT ONCE, whatever
the need, at >= 50 km/h with a time gap <= 2.0 s when the lead's aLeadK reached -1.75 (from the Cross's f8 00:39). At
15:33 the car followed 30 m (1.65 s) behind a lead at 64 km/h that slowed to 48 km/h in 2 s and then held its speed;
the regime switched on at need 1.9, the request went -0.2 -> -2.7 in 0.8 s (K x need 2.2-2.5, sent as is), the car
gave -3.4 and slowed to 43 km/h, 5 km/h below the lead, with the gap never under 24.3 m (1.6 s). Keeping the same time
gap needed about -1.3. The same rule made 12-01 20:41 (lead 57 -> 35 km/h, car -4.45), 12-16 14:44:14 / 14:44:41 and
the Cross's fe 14:17 (lead 103 -> 86 km/h): each time a lead that slowed, not one that stopped.
Full-chain closed loop (claude_work/dppb_1216/hb/hb.py: x86 MPC + planner + long layers + the real send side + the
Altis plant; the recorded 15:33 is reproduced: sent -2.64 / car -3.35 vs -2.75 / -3.42 on the road), rule on -> off:
  15:33               sent -2.64 -> -2.12, car -3.35 -> -2.71, build -6.5 -> -2.2 m/s^3, min gap 25.7 -> 23.9 m (1.59 s)
  90 km/h 40 m, lead -2.0 for 2 s    sent -1.97 -> -1.53, car -2.56 -> -2.00, build -5.2 -> -1.2
  65 km/h 30 m, lead -2.2 for 2 s    sent -2.53 -> -2.14, car -3.25 -> -2.64
  65 km/h 30 m, lead -2.2 / -3.5 / -5.0 to a stop    stops at 3.67 / 3.64 / 3.78 -> 3.39 / 3.52 / 3.71 m
  90 km/h 40 m, lead -3.0 to a stop  3.98 -> 3.79 m;   50 km/h 20 m, lead -3.5 to a stop  3.82 -> 3.82 m
  14:44:41 (the lead braked to 5 km/h)  sent -2.67 -> -2.93 (0.3 s later, a little firmer), min gap 6.2 -> 5.6 m
The need rule (>= NEED_ON) and the cut-in rule stay: a lead that really stops is still caught by them, as above.
Tried there and not taken: no urgent brake at all (65 km/h, lead -5.0: stops at 2.6 m; with a car that gives only what
is asked: hits it); a floor on the MPC's lead-decel time constant, so the lead is not assumed to brake to a standstill
(15:33 only -2.12 -> -1.93 sent, but an ordinary slowing lead, 14:44:14, is braked for later and firmer: min gap
14.8 -> 11.9 m, and real stops end 0.2-0.5 m closer); the dynamic follow gap off (no difference).
"""
GAP = 3.2               # m
T_REACT = 0.5           # s
V_ON = 40.0 / 3.6       # m/s
V_OFF = 20.0 / 3.6      # m/s
# 2026-12-16 (owner, route 0000020d on 1872f1502, bookmark GPS 16:58:56: "a lead braking a little hard like this does not
# need to set off a heavy brake in my car - loosen the trigger a little"): 48 km/h, 21 m (1.55 s) behind a lead that
# braked 47 -> 25 km/h in 2 s (aLeadK -2.4 .. -3.15) and went on down to 12 km/h. The need read 2.54 / 3.59 / 3.41 / 2.34
# (0.5 s apart), the switch came on at the first of them, the plan went -0.4 -> -3.5 within 0.5 s and the car gave -4.25;
# its gap never got below 11.3 m and it ended 2-3 s behind the lead. The lead's own track, driven with a brake built
# at 3 m/s^3 to -2.5, keeps 10-12 m: the MPC's own brake is enough for this. NEED_ON 2.5 -> 4.0 for a moving lead
# (3.0 would still have switched on here, the need peaked at 3.59); a standing lead keeps NEED_ON_STOPPED.
# Closed loop (hb.py, full chain): 16:58 sent -3.13 -> -2.33, the car -3.86 -> -2.79, build 10 -> 3.3 m/s^3, smallest gap
# 13.8 -> 8.8 m; 50 km/h 21 m lead -3.0 for 2 s: the car -3.36 -> -2.82. The price is 0.2-0.25 s later on a real
# emergency: lead -5.0 to a stop from 50 km/h 21 m ends 3.34 -> 2.87 m, 80 km/h 35 m 3.39 -> 2.88 m, 65 km/h 30 m
# 3.71 -> 3.37 m (lead -3.5: 3.52 -> 3.41 m), 90 km/h 40 m lead -3.0 3.86 -> 3.74 m.
NEED_ON = 4.0           # m/s^2, a moving lead (2.5 until 2026-12-16)
NEED_ON_STOPPED = 3.0   # m/s^2, a stopped lead
NEED_OFF = 1.5          # m/s^2
LEAD_MOVING_V = 3.0     # m/s
CUTIN_V = 20.0 / 3.6    # m/s
CUTIN_HW = 1.0          # s
CUTIN_JUMP = 5.0        # m
CUTIN_T = 2.0           # s
CUTIN_NEED = 1.5        # m/s^2


def need_decel(v_ego: float, d_rel: float, v_lead: float, a_lead: float) -> float:
  if a_lead < -0.5:
    d_lead = v_lead * v_lead / (2.0 * -a_lead)
    return v_ego * v_ego / (2.0 * max(d_rel + d_lead - GAP - v_ego * T_REACT, 0.5))
  if v_lead < v_ego:
    dv = v_ego - v_lead
    return dv * dv / (2.0 * max(d_rel - GAP - dv * T_REACT, 0.5))
  return 0.0


def lead_present(lead) -> bool:
  """radarState's lead says `present` (the planner), CarControlSP's copy of it `status` (the carcontroller)"""
  return bool(lead.present if hasattr(lead, "present") else lead.status)


class UrgentSwitch:
  def __init__(self, dt: float):
    self.dt = dt
    self.active = False
    self.cutin = False      # this switch-on came from a cut-in (no soft start)
    self.need = 0.0
    self.prev_d = None      # last lead distance (cut-in detection)
    self.cutin_t = 0.0      # time left in the cut-in window

  def update(self, v_ego: float, lead, off: bool) -> bool:
    """returns True on the frame it switches on"""
    ok = not off and lead is not None and lead_present(lead)
    self.need = need_decel(v_ego, lead.dRel, lead.vLead, lead.aLeadK) if ok else 0.0
    moving = ok and lead.vLead >= LEAD_MOVING_V
    d_now = lead.dRel if ok else None
    appeared = d_now is not None and (self.prev_d is None or self.prev_d - d_now >= CUTIN_JUMP)
    if appeared and v_ego >= CUTIN_V and d_now <= CUTIN_HW * v_ego:
      self.cutin_t = CUTIN_T
    else:
      self.cutin_t = max(self.cutin_t - self.dt, 0.0)
    self.prev_d = d_now
    if off:
      self.active = False
      return False
    if not self.active:
      cutin = self.cutin_t > 0.0 and self.need >= CUTIN_NEED
      if cutin or (v_ego >= V_ON and self.need >= (NEED_ON if moving else NEED_ON_STOPPED)):
        self.active, self.cutin = True, cutin
        return True
    elif self.need < NEED_OFF or v_ego < V_OFF:
      self.active = False
    return False


class UrgentSend:
  """The carcontroller's side (tnpbb, Altis Hybrid only): while the plan is at full brake above 20 km/h, or the urgent
  brake switch is on and the plan brakes, the command is sent as it is - no soft onset, no PID, no make-up - so the
  car gets the build the planner's urgent brake designed (dppb carcontroller, dpcr 2026-11-08)."""
  V_MIN = 20.0 / 3.6  # m/s

  def __init__(self, dt: float, enabled: bool):
    self.enabled = enabled
    self.switch = UrgentSwitch(dt)

  def update(self, v_ego: float, lead, long_active: bool, accel: float, accel_min: float) -> bool:
    if not self.enabled:
      return False
    self.switch.update(v_ego, lead, not long_active)
    return bool(long_active and v_ego > self.V_MIN and (accel <= accel_min + 1e-3 or (self.switch.active and accel < 0.0)))
