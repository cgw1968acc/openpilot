# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The Corolla Altis Hybrid's longitudinal modules from the dragonpilot branch dppb (tnpbb, owner 2026-12-28: "the ones
not moved yet are all to be moved together"). Each file is dppb's (f22ea58ce) with only the import paths and, where
radarState is read, the lead field name changed (dragonpilot: `status`, here: `present`). Their texts still say
"dragonpilot (dppb ...)": that is where each was built and road-tested.

Everything here is used only when car_variant.is_altis(CP_SP); nothing of it is created on the Cross.
"""
