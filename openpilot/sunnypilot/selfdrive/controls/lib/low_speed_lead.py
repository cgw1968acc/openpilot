# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
At low speed a radar point the camera does not know has to stay for HOLD_T before it replaces a lead the camera does
know.

Owner 2026-12-31, Corolla Cross, route 000000c1 bookmark 09:20:24: "at about 30 the car braked sharply for a moment -
did it pick a different target?" It did. Following a slowing car 12.0 m ahead at 11.9 kph (model lead probability
1.00, radar tracks 1126 / 1145 on it), radard's low-speed rule made a radar point that had just appeared the lead for
three frames (09:20:18.15-18.27): track 1304, 6.2 m ahead, standing, 0.32 m to the right, model probability 0. The
lead MPC went from -0.50 to -1.21 / -1.38 / -1.63 in three plans, the command to -1.91, the car from -0.5 to -1.47
m/s^2 in 0.6 s and back to -0.4 a second later; the model itself asked -0.43. The car then drove over the place the
point had been, and stood 5.8 m behind the real lead.

The stock rule (radard.get_lead, low_speed_override): below 4 m/s the closest radar point within 1 m to either side
and 25 m ahead is the lead when it is nearer than the one the camera matched - no confirmation, no age. That is right
when nothing else is known. With a camera-confirmed lead in front it lets one frame of radar clutter halve the gap.

All rlogs of 2026-12-28..31 (claude_work/cross_1231b/lowlead_scan.py; 130 min below 4.2 m/s with a lead): a
camera-confirmed lead was replaced by an unconfirmed point more than 1.5 m nearer 106 times, 26 of them while moving.
Of those 26: back at the old lead afterwards 9 times (eight for under 0.2 s, one for 0.30 s, i.e. six frames), the
point became the real lead 10 times (nine of them camera-confirmed within 0.30 s, one after 0.75 s - a standing
object 4.3 m ahead at 7.4 kph), 7 unclear. With HOLD_T all nine false ones are refused; the one real case is taken
0.3 s later (0.6 m at its speed; 1.2 m at the rule's top speed of 14.4 kph).

Unchanged: no lead present, a point the camera also knows (that is the lead already), a point less than GAP_MIN
nearer than the lead (two tracks on the same car swap all the time, harmlessly), and leadTwo (no override there).
"""
import time

HOLD_T = 0.3        # s the nearer point has to be the nearest candidate without a break
GAP_MIN = 1.5       # m nearer than the camera's lead before the hold applies
BREAK_T = 0.09      # s without a call = the candidate was gone for a frame (radard runs at 20 Hz)
CONFIRMED = 0.5     # model lead probability of a lead the camera knows (radard's own threshold)


class LowSpeedLeadHold:
  def __init__(self):
    self.track_id = None
    self.t_first = 0.0
    self.t_last = 0.0

  def take_over(self, track, lead_dict: dict, now: float | None = None) -> bool:
    """May `track` (the nearest low-speed radar point) replace lead_dict? Stock: always."""
    if not lead_dict.get('present', False) or lead_dict.get('modelProb', 0.0) <= CONFIRMED:
      self.track_id = None
      return True
    if lead_dict['dRel'] - track.dRel < GAP_MIN:
      self.track_id = None
      return True
    now = time.monotonic() if now is None else now
    if track.identifier != self.track_id or now - self.t_last > BREAK_T:
      self.track_id = track.identifier
      self.t_first = now
    self.t_last = now
    return now - self.t_first >= HOLD_T - 1e-3


low_speed_lead_hold = LowSpeedLeadHold()  # radard picks leadOne once a cycle, in one process
