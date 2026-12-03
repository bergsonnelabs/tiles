#!/usr/bin/env python3
"""Unit tests for tile hardware revisions in coregen.

A project's tile entry may name the tile's revision (config.json
tiles[].rev, e.g. "c"). coregen then reads that revision's definition, and
warns when the revision has no definition (it falls back to the newest) or is
not among the revisions the tile's driver declares (`@studio tile ... revs=`).
Neither warning stops the build; a rev that is not revision letters does.

Run:
    python3 tools/test_coregen_tile_rev.py
"""

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools" / "coregen"))
import coregen  # noqa: E402

PUBLIC = str(ROOT / "definitions")


def cfg(*tiles):
    return {"core": "Core.ST.L4", "tiles": list(tiles)}


def imu(rev=None, kind="Sense.I.9"):
    t = {"tile": kind, "bus": "I2C1", "instance": 0}
    if rev is not None:
        t["rev"] = rev
    return t


class TileRevs(unittest.TestCase):
    def setUp(self):
        # A private definitions dir holding a rev d, standing in for an overlay.
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.extra = self._tmp.name
        Path(self.extra, "Sense-I-9-d.json").write_text(json.dumps({"rev": "d", "pads": []}))

    def test_definition_follows_rev(self):
        dirs = [PUBLIC, self.extra]
        self.assertEqual(coregen._tile_definition(dirs, "Sense.I.9", "c")["rev"], "c")
        self.assertEqual(coregen._tile_definition(dirs, "Sense.I.9", "d")["rev"], "d")
        self.assertEqual(coregen._tile_definition(dirs, "Sense.I.9")["rev"], "d")   # newest
        self.assertEqual(coregen._tile_definition([PUBLIC], "Sense.I.9", "d")["rev"], "c")   # fallback

    def test_driver_revs(self):
        drivers = coregen.tile_driver_map()
        self.assertEqual(coregen.driver_revs(drivers["Sense.I.9"]), ["c"])
        self.assertIsNone(coregen.driver_revs(drivers["Sense.I.6P6"]))

    def test_no_rev_and_supported_rev_are_quiet(self):
        for t in (imu(), imu("c"), imu("C")):
            self.assertEqual(coregen.validate_tile_revs(cfg(t), [PUBLIC]), ([], []), t)

    def test_rev_without_definition_or_driver(self):
        warnings, errors = coregen.validate_tile_revs(cfg(imu("d")), [PUBLIC])
        self.assertEqual(errors, [])
        self.assertEqual(warnings, [
            "Sense.I.9 rev d has no definition (have rev c); using rev c",
            "Sense.I.9 rev d has no driver yet; tile_sense_i_9 supports rev c",
        ])

    def test_rev_with_definition_but_no_driver(self):
        warnings, errors = coregen.validate_tile_revs(cfg(imu("d")), [PUBLIC, self.extra])
        self.assertEqual(errors, [])
        self.assertEqual(warnings, ["Sense.I.9 rev d has no driver yet; tile_sense_i_9 supports rev c"])

    def test_driver_without_revs_makes_no_claim(self):
        warnings, _ = coregen.validate_tile_revs(cfg(imu("z", kind="Sense.I.6P6")), [PUBLIC])
        self.assertEqual(len(warnings), 1)
        self.assertIn("has no definition", warnings[0])

    def test_malformed_rev_is_an_error(self):
        for bad in ("1", "c,d", "rev c"):
            warnings, errors = coregen.validate_tile_revs(cfg(imu(bad)), [PUBLIC])
            self.assertEqual(warnings, [])
            self.assertEqual(len(errors), 1, bad)
            self.assertIn("is not a revision letter", errors[0])


if __name__ == "__main__":
    unittest.main()
