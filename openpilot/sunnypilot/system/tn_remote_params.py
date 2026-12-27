# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Settings carried in the branch (owner 2026-12-17: "plan A").

The owner's device is only reachable over SSH on the home Wi-Fi. On the road a wrong setting (2026-12-17, route
0000003c: the +/-5 short-press increment was missing after a branch switch, so every press moved the set speed by 1)
could not be fixed until the car was home. Remote SSH through comma needs a prime subscription and the owner does not
want third-party VPN software. The branch itself already reaches the car: tn_autoupdate fetches it every minute and
installs it in P / D with MAIN ACC off.

So the settings ride along: tn_remote_params.json next to this file holds a short list of Params values. After an
install tn_autoupdate starts again and calls apply() once; when the file's content differs from what was applied last
time (hash kept in STATE_FILE under /data), every listed key that is on the ALLOWED list is written. An unchanged file
does nothing, so a value the owner changes on the screen is not overwritten at every start - only a new push does that.

Limits, on purpose:
  - only the owner's device: same switch as tn_autoupdate (ENABLE_FLAG file), off for everybody else;
  - only the keys in ALLOWED, with a type check; anything else in the file is skipped and logged. No key that opens
    access to the device (SSH, ADB, GitHub keys), none that disables updates, none that touches calibration or the
    learned values;
  - one way: the result is a log line (errorLogMessage, kept in the qlog) saying which keys were written.
"""
import hashlib
import json
import os

from openpilot.common.swaglog import cloudlog

SETTINGS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tn_remote_params.json")
STATE_FILE = "/data/tn_remote_params_applied"

# key -> accepted Python type(s). bool is checked before int (bool is an int in Python).
ALLOWED: dict[str, type | tuple[type, ...]] = {
  "CustomAccIncrementsEnabled": bool,
  "CustomAccShortPressIncrement": int,
  "CustomAccLongPressIncrement": int,
  "CarPlatformBundle": dict,
  "ModelManager_DownloadRef": str,
  "LaneTurnDesire": bool,
  "Blendful": bool,  # sunnypilot's own lane-centring nudge on top of the model (alpha toggle; needs a non-default model)
}


def type_ok(key: str, value) -> bool:
  want = ALLOWED[key]
  if want is int:
    return isinstance(value, int) and not isinstance(value, bool)
  return isinstance(value, want)


def read_settings(path: str = SETTINGS_FILE) -> tuple[str, dict]:
  """(content hash, {key: value}); ('', {}) when the file is missing or unreadable"""
  try:
    with open(path, "rb") as f:
      raw = f.read()
    values = json.loads(raw).get("params", {})
    if not isinstance(values, dict):
      return "", {}
    return hashlib.sha256(raw).hexdigest(), values
  except Exception as e:
    cloudlog.warning(f"tn_remote_params: cannot read {path}: {e}")
    return "", {}


def applied_hash(state_file: str = STATE_FILE) -> str:
  try:
    with open(state_file) as f:
      return f.read().strip()
  except OSError:
    return ""


def apply(params, enabled: bool, path: str = SETTINGS_FILE, state_file: str = STATE_FILE) -> list[str]:
  """write the listed, allowed keys once per content of the file; returns the keys written"""
  if not enabled:
    return []
  digest, values = read_settings(path)
  if not digest or digest == applied_hash(state_file):
    return []
  written, skipped = [], []
  for key, value in values.items():
    if key not in ALLOWED or not type_ok(key, value):
      skipped.append(key)
      continue
    try:
      if isinstance(value, bool):
        params.put_bool(key, value)
      else:
        params.put(key, value)
      written.append(key)
    except Exception as e:
      skipped.append(f"{key} ({str(e)[-60:]})")
  try:
    with open(state_file, "w") as f:
      f.write(digest)
  except OSError as e:
    cloudlog.warning(f"tn_remote_params: cannot write {state_file}: {e}")
  cloudlog.event("tn_remote_params: applied", written=written, skipped=skipped, digest=digest[:8], error=True)
  return written
