# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import json

import openpilot.sunnypilot.system.tn_remote_params as M


class FakeParams:
  def __init__(self):
    self.d = {}
  def put(self, k, v):
    self.d[k] = v
  def put_bool(self, k, v):
    self.d[k] = bool(v)


def write(tmp_path, values):
  p = tmp_path / "s.json"
  p.write_text(json.dumps({"params": values}))
  return str(p), str(tmp_path / "applied")


def test_shipped_file_is_valid_and_only_allowed_keys():
  digest, values = M.read_settings()
  assert digest and values
  assert all(k in M.ALLOWED and M.type_ok(k, v) for k, v in values.items())
  assert values["CustomAccShortPressIncrement"] == 5 and values["CarPlatformBundle"]["platform"] == "TOYOTA_COROLLA_TSS2"
  assert values["LaneTurnDesire"] is True


def test_off_without_the_owner_flag(tmp_path):
  path, state = write(tmp_path, {"CustomAccShortPressIncrement": 5})
  params = FakeParams()
  assert M.apply(params, False, path, state) == [] and params.d == {}


def test_applied_once_per_content(tmp_path):
  path, state = write(tmp_path, {"CustomAccIncrementsEnabled": True, "CustomAccShortPressIncrement": 5})
  params = FakeParams()
  assert M.apply(params, True, path, state) == ["CustomAccIncrementsEnabled", "CustomAccShortPressIncrement"]
  assert params.d == {"CustomAccIncrementsEnabled": True, "CustomAccShortPressIncrement": 5}
  # the owner changes it on the screen: the next start must not put the file's value back
  params.d["CustomAccShortPressIncrement"] = 1
  assert M.apply(params, True, path, state) == [] and params.d["CustomAccShortPressIncrement"] == 1
  # a new push does
  path, _ = write(tmp_path, {"CustomAccShortPressIncrement": 10})
  assert M.apply(params, True, path, state) == ["CustomAccShortPressIncrement"] and params.d["CustomAccShortPressIncrement"] == 10


def test_keys_outside_the_list_and_wrong_types_are_skipped(tmp_path):
  path, state = write(tmp_path, {"SshEnabled": True, "GithubSshKeys": "ssh-ed25519 x", "DisableUpdates": True,
                                 "CustomAccShortPressIncrement": "5", "CustomAccLongPressIncrement": True,
                                 "CustomAccIncrementsEnabled": 1, "CarPlatformBundle": "x"})
  params = FakeParams()
  assert M.apply(params, True, path, state) == [] and params.d == {}


def test_missing_or_broken_file_does_nothing(tmp_path):
  params = FakeParams()
  assert M.apply(params, True, str(tmp_path / "none.json"), str(tmp_path / "applied")) == []
  bad = tmp_path / "bad.json"
  bad.write_text("{not json")
  assert M.apply(params, True, str(bad), str(tmp_path / "applied")) == [] and params.d == {}


def test_only_on_the_listed_device_types(tmp_path):
  p = tmp_path / "s.json"
  p.write_text(json.dumps({"device_types": ["mici"], "params": {"CustomAccShortPressIncrement": 5}}))
  state = str(tmp_path / "applied")
  three_x = FakeParams()
  assert M.apply(three_x, True, str(p), state, device_type="tizi") == [] and three_x.d == {}   # the Altis's comma 3X
  four = FakeParams()
  assert M.apply(four, True, str(p), state, device_type="mici") == ["CustomAccShortPressIncrement"]


def test_shipped_file_is_for_the_comma_four_only():
  assert M.device_types() == ["mici"]
