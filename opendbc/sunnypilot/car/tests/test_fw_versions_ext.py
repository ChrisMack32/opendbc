"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest

from opendbc.car.structs import CarParams
from opendbc.sunnypilot.car.fw_versions_ext import get_matched_ecus, resolve_exact_fw_matches

Ecu = CarParams.Ecu

CAMERA = (Ecu.fwdCamera, 0x7c4, None)
RADAR = (Ecu.fwdRadar, 0x7d0, None)
EPS = (Ecu.eps, 0x7d4, None)


class TestResolveExactFwMatches(unittest.TestCase):
  def setUp(self):
    self.live = {(0x7c4, None): {b"cam"}, (0x7d0, None): {b"radar"}, (0x7d4, None): {b"eps"}}

  def test_matched_ecus(self):
    fws = {CAMERA: [b"cam"], RADAR: [b"other"], EPS: [b"eps"]}
    self.assertEqual(get_matched_ecus(self.live, fws), {(0x7c4, None), (0x7d4, None)})
    self.assertEqual(get_matched_ecus({}, fws), set())

  def test_single_match_unchanged(self):
    self.assertEqual(resolve_exact_fw_matches({"A"}, self.live, {"A": {CAMERA: [b"cam"]}}), {"A"})
    self.assertEqual(resolve_exact_fw_matches(set(), self.live, {}), set())

  def test_strict_subset_dropped(self):
    candidates = {
      "SCC": {CAMERA: [b"cam"], RADAR: [b"radar"], EPS: [b"eps"]},
      "NON_SCC": {CAMERA: [b"cam"]},
    }
    self.assertEqual(resolve_exact_fw_matches({"SCC", "NON_SCC"}, self.live, candidates), {"SCC"})

  def test_equal_sets_stay_ambiguous(self):
    candidates = {"A": {CAMERA: [b"cam"], EPS: [b"eps"]}, "B": {CAMERA: [b"cam"], EPS: [b"eps"]}}
    self.assertEqual(resolve_exact_fw_matches({"A", "B"}, self.live, candidates), {"A", "B"})

  def test_disjoint_sets_stay_ambiguous(self):
    candidates = {"A": {CAMERA: [b"cam"]}, "B": {EPS: [b"eps"]}}
    self.assertEqual(resolve_exact_fw_matches({"A", "B"}, self.live, candidates), {"A", "B"})

  def test_unmatched_database_ecus_do_not_count(self):
    # B lists a radar that was not seen, so it is not more specific than A
    live = {(0x7c4, None): {b"cam"}}
    candidates = {"A": {CAMERA: [b"cam"]}, "B": {CAMERA: [b"cam"], RADAR: [b"radar"]}}
    self.assertEqual(resolve_exact_fw_matches({"A", "B"}, live, candidates), {"A", "B"})


if __name__ == "__main__":
  unittest.main()
