# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The owner's fixed lane change settings (2026-12-17, as on dpcr since 2026-11-02): "permanently: change lanes by itself
0.5 s after the blinker is switched on, always".

On this branch the two settings were device parameters with the defaults 'nudge' and 'off', so every lane change
needed a push on the wheel (routes 0000003c - 0000004e: the 'Steer Left / Right' prompt on every lane change, driver
torque 200 - 390). A parameter can be reset by a reinstall or a settings sync; these values cannot.

  AUTO_LANE_CHANGE_TIMER_SP   AutoLaneChangeMode.HALF_SECOND (2): 0.5 s after the blinker, no push on the wheel
  ROAD_EDGE_LANE_CHANGE_SP    True: no automatic lane change towards a road edge (a push on the wheel still overrides)

Unchanged: a car in the blind spot always blocks the lane change; the brake pedal cancels the automatic start; the
minimum speed (20 mph) and the eased curvature at the start of the lane change (controlsd_ext).
"""
AUTO_LANE_CHANGE_TIMER_SP = 2  # AutoLaneChangeMode.HALF_SECOND
ROAD_EDGE_LANE_CHANGE_SP = True
