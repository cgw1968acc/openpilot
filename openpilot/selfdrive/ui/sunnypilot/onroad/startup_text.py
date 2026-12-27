# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The startup (welcome) alert in the UI language (owner 2026-11-18 on the C3X: the welcome message in Chinese). Only its
two lines are translated; every other alert, the safety alerts included, keeps its original wording. The translations
are in app_<language>.po (zh-CHT has them); a language without them shows the English text.
"""
from openpilot.system.ui.lib.multilang import tr

STARTUP_ALERT_TEXTS = ("Be ready to take over at any time", "Always keep hands on wheel and eyes on road")


def tr_startup(text: str) -> str:
  return tr(text) if text in STARTUP_ALERT_TEXTS else text
