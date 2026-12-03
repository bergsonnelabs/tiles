#!/usr/bin/env python3
"""Unit tests for the @studio annotation parser.

Focused on the enum-label extension landed for Pre-A4 — the rest of
gen_studio_manifest.py is exercised end-to-end by `--check` against
the shipped manifests, so these tests cover just the path that can't
be validated that way (no driver uses enum labels yet; the tests are
the enforcement until one does).

Run:
    python3 tools/test_gen_studio_manifest.py
    # or
    python3 -m unittest tools.test_gen_studio_manifest
"""

import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stderr
from pathlib import Path

# Make the generator module importable whether this file is run as a
# script or via unittest discovery.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from gen_studio_manifest import (  # noqa: E402
    build_doc_entry,
    build_host_entry,
    driver_revs,
    extract_signature,
    first_brief,
    load_bus_addresses,
    parse_enum_body,
    parse_layer_docs,
    parse_sdk_gaps,
    parse_studio_tags,
    tile_usage,
)
from parse_driver_header import parse_file_header, parse_tile_revs  # noqa: E402


# ---- Console encoding ----------------------------------------------------
# Windows Python falls back to the legacy ANSI code page (cp1252) whenever
# stdout isn't a real console — which is exactly the case under make, where it
# is a pipe. Any non-ASCII in our progress output then raises
# UnicodeEncodeError and takes the build down with it. Force UTF-8 on the
# streams we own; errors="replace" keeps a terminal that genuinely cannot
# render a character from crashing over it.
for _stream in (sys.stdout, sys.stderr):
    try:
        if (getattr(_stream, "encoding", "") or "").lower().replace("-", "") != "utf8":
            _stream.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, OSError, ValueError):
        pass


class ParseEnumBody(unittest.TestCase):
    def test_simple(self):
        self.assertEqual(
            parse_enum_body("A=alpha, B=beta"),
            [
                {"c_name": "A", "label": "alpha"},
                {"c_name": "B", "label": "beta"},
            ],
        )

    def test_strips_whitespace(self):
        self.assertEqual(
            parse_enum_body("  A  =  alpha  ,  B=beta"),
            [
                {"c_name": "A", "label": "alpha"},
                {"c_name": "B", "label": "beta"},
            ],
        )

    def test_trailing_comma_ignored(self):
        self.assertEqual(
            parse_enum_body("A=alpha, B=beta,"),
            [
                {"c_name": "A", "label": "alpha"},
                {"c_name": "B", "label": "beta"},
            ],
        )

    def test_missing_label_uses_cname(self):
        self.assertEqual(
            parse_enum_body("A, B"),
            [
                {"c_name": "A", "label": "A"},
                {"c_name": "B", "label": "B"},
            ],
        )

    def test_label_can_contain_spaces_and_symbols(self):
        # Labels are display strings — everything up to the next comma
        # is the label verbatim.
        self.assertEqual(
            parse_enum_body("FSR_4G=±4 g, FSR_8G=±8 g"),
            [
                {"c_name": "FSR_4G", "label": "±4 g"},
                {"c_name": "FSR_8G", "label": "±8 g"},
            ],
        )


class ParseStudioTagsEnum(unittest.TestCase):
    def test_param_enum_tag(self):
        lines = [
            "@studio expose category=tile name=set_range",
            "@studio param range enum {FSR_2G=2g, FSR_4G=4g, FSR_8G=8g}",
        ]
        tags = parse_studio_tags(lines)
        self.assertEqual(len(tags), 2)
        expose = tags[0]
        self.assertEqual(expose[0], "expose")
        param_tag = tags[1]
        self.assertEqual(param_tag[0], "param")
        self.assertEqual(param_tag[1], "range")  # positional = C param name
        self.assertIn("enum", param_tag[2])
        self.assertEqual(
            param_tag[2]["enum"],
            [
                {"c_name": "FSR_2G", "label": "2g"},
                {"c_name": "FSR_4G", "label": "4g"},
                {"c_name": "FSR_8G", "label": "8g"},
            ],
        )

    def test_comma_inside_braces_survives(self):
        # Before the brace-aware extraction, rest.split() would have
        # shredded the enum body at every comma.
        lines = ["@studio param mode enum {A=a, B=b, C=c}"]
        tags = parse_studio_tags(lines)
        self.assertEqual(len(tags[0][2]["enum"]), 3)

    def test_other_attrs_still_parsed(self):
        lines = [
            "@studio expose category=tile name=foo icon=★",
        ]
        tags = parse_studio_tags(lines)
        _, _, attrs = tags[0]
        self.assertEqual(attrs["category"], "tile")
        self.assertEqual(attrs["name"], "foo")
        self.assertEqual(attrs["icon"], "★")

    def test_no_braces_no_enum(self):
        lines = ["@studio param range"]
        tags = parse_studio_tags(lines)
        _, positional, attrs = tags[0]
        self.assertEqual(positional, "range")
        self.assertNotIn("enum", attrs)


class BuildHostEntryEnum(unittest.TestCase):
    """Integration: a studio-exposed function with an enum param emits
    the enum labels in its dsl_params entry."""

    def _build(self, studio_param_attrs):
        doxy_lines = [
            "@brief Set accelerometer range.",
            "@studio expose category=tile name=set_accel_range",
            "@param range Full-scale range setting.",
            f"@studio param range enum {{{studio_param_attrs}}}",
        ]
        tags = parse_studio_tags(doxy_lines)
        expose = next((a for v, _, a in tags if v == "expose"), None)
        sig = {
            "returns": "void",
            "name": "tile_sense_i_6p6_set_accel_range",
            "params": [
                {"name": "tile", "ctype": "tile_t *"},
                {"name": "range", "ctype": "sense_i_6p6_accel_range_t"},
            ],
        }
        return build_host_entry(
            expose,
            doxy_lines,
            sig,
            "tile_sense_i_6p6.h",
            scope="tile",
            all_tags=tags,
        )

    def test_enum_attached_to_param(self):
        host = self._build("FSR_2G=2g, FSR_4G=4g, FSR_8G=8g")
        params = host["params"]
        self.assertEqual(len(params), 1)
        p = params[0]
        self.assertEqual(p["name"], "range")
        self.assertEqual(len(p["enum"]), 3)
        self.assertEqual(p["enum"][0], {"c_name": "FSR_2G", "label": "2g"})

    def test_no_enum_when_not_annotated(self):
        doxy_lines = [
            "@studio expose category=tile name=set_accel_range",
            "@param range Full-scale range setting.",
        ]
        tags = parse_studio_tags(doxy_lines)
        expose = next((a for v, _, a in tags if v == "expose"), None)
        sig = {
            "returns": "void",
            "name": "x",
            "params": [
                {"name": "tile", "ctype": "tile_t *"},
                {"name": "range", "ctype": "sense_i_6p6_accel_range_t"},
            ],
        }
        host = build_host_entry(expose, doxy_lines, sig, "x.h", scope="tile", all_tags=tags)
        self.assertNotIn("enum", host["params"][0])


class BuildHostEntryChoicesAndControls(unittest.TestCase):
    """Enum-typed params carry the header's own enum members as `choices`
    (name / value / human label), and `@studio control` marks an argument of
    an exposed function as a user-facing setting with a tier + default."""

    HEADER = """
typedef enum {
    SENSE_X_ACCEL_8G = 0x02,  /**< +/- 8g */
    SENSE_X_ACCEL_2G = 0x04,  /**< +/- 2g */
} sense_x_accel_range_t;
"""

    def _build(self, extra=()):
        import gen_studio_manifest as gsm

        gsm.collect_enum_types(self.HEADER)
        doxy_lines = [
            "@brief Set accelerometer range.",
            "@studio expose category=tile name=set_accel_range section=runtime",
            "@param range Full-scale range setting.",
            *extra,
        ]
        tags = parse_studio_tags(doxy_lines)
        expose = next((a for v, _, a in tags if v == "expose"), None)
        sig = {
            "returns": "void",
            "name": "tile_sense_x_set_accel_range",
            "params": [
                {"name": "tile", "ctype": "tile_t *"},
                {"name": "range", "ctype": "sense_x_accel_range_t"},
            ],
        }
        err = io.StringIO()
        with redirect_stderr(err):
            host = build_host_entry(expose, doxy_lines, sig, "x.h", scope="tile", all_tags=tags)
        return host, err.getvalue()

    def test_enum_param_gets_choices_with_values_and_human_labels(self):
        host, _ = self._build()
        self.assertEqual(
            host["params"][0]["choices"],
            [
                {"name": "SENSE_X_ACCEL_8G", "value": 2, "label": "±8 g"},
                {"name": "SENSE_X_ACCEL_2G", "value": 4, "label": "±2 g"},
            ],
        )
        self.assertNotIn("controls", host)

    def test_control_with_quoted_label_tier_and_enum_default(self):
        host, err = self._build(
            ['@studio control range label="Accel range" tier=basic default=SENSE_X_ACCEL_8G']
        )
        self.assertEqual(
            host["controls"],
            [
                {
                    "param": "range",
                    "label": "Accel range",
                    "tier": "basic",
                    "scope": "config",
                    "default": 2,
                }
            ],
        )
        self.assertEqual(err, "")

    def test_control_on_unknown_param_warns_and_is_dropped(self):
        host, err = self._build(["@studio control nope tier=basic"])
        self.assertNotIn("controls", host)
        self.assertIn("doesn't match any parameter", err)

    def test_bad_tier_falls_back_to_advanced(self):
        host, err = self._build(["@studio control range tier=loud"])
        self.assertEqual(host["controls"][0]["tier"], "advanced")
        self.assertIn("must be basic|advanced", err)


class VibeSettingsRulesAndLints(unittest.TestCase):
    """The second pass (`resolve_vibe_settings`): expressions become ASTs with
    every name resolved, and authoring mistakes fail the build."""

    HEADER = """
typedef enum {
    SENSE_Y_ODR_100HZ = 0x08,  /**< 100 Hz @studio value=100 */
    SENSE_Y_ODR_6HZ   = 0x0C,  /**< 6.25 Hz @studio value=6.25 */
} sense_y_odr_t;
typedef enum {
    SENSE_Y_MODE_LP = 0x02,  /**< Low power */
    SENSE_Y_MODE_LN = 0x03,  /**< Low noise */
    SENSE_Y_MODE_ALIAS = 0x03,  /**< Same register value, another name */
} sense_y_mode_t;
"""

    def _hosts(self, odr_tags, mode_tags=('@studio control mode label="Power mode" tier=advanced default=SENSE_Y_MODE_LN allow=SENSE_Y_MODE_LP,SENSE_Y_MODE_LN',)):
        import gen_studio_manifest as gsm

        gsm.VIBE_ERRORS.clear()
        gsm.collect_enum_types(self.HEADER)
        hosts = []
        for name, arg, ctype, extra in (
            ("set_odr", "odr", "sense_y_odr_t", odr_tags),
            ("set_mode", "mode", "sense_y_mode_t", mode_tags),
        ):
            lines = [f"@studio expose category=tile name={name} section=config", *extra]
            tags = parse_studio_tags(lines)
            sig = {
                "returns": "void",
                "name": f"tile_sense_y_{name}",
                "params": [{"name": "tile", "ctype": "tile_t *"}, {"name": arg, "ctype": ctype}],
            }
            with redirect_stderr(io.StringIO()):
                hosts.append(
                    build_host_entry(tags[0][2], lines, sig, "y.h", scope="tile", all_tags=tags)
                )
        gsm.resolve_vibe_settings(hosts, "y.h")
        return hosts, list(gsm.VIBE_ERRORS)

    ODR = '@studio control odr label="Data rate" tier=basic default=SENSE_Y_ODR_100HZ role=sample_rate'

    def test_member_quantity_is_lifted_out_of_the_label(self):
        hosts, errors = self._hosts([self.ODR])
        self.assertEqual(errors, [])
        self.assertEqual(
            hosts[0]["params"][0]["choices"][0],
            {"name": "SENSE_Y_ODR_100HZ", "value": 8, "label": "100 Hz", "quantity": 100},
        )
        self.assertEqual(hosts[0]["controls"][0]["role"], "sample_rate")

    def test_require_becomes_an_ast_with_cross_function_refs_resolved(self):
        hosts, errors = self._hosts(
            [
                self.ODR,
                '@studio require expr="value(odr) >= 12.5" when="set_mode.mode == SENSE_Y_MODE_LN" message="Too slow for low-noise."',
            ]
        )
        self.assertEqual(errors, [])
        rule = hosts[0]["requires"][0]
        self.assertEqual(rule["expr"], {"op": ">=", "args": [{"value": "set_odr.odr"}, {"num": 12.5}]})
        self.assertEqual(
            rule["when"],
            {"op": "==", "args": [{"ref": "set_mode.mode"}, {"member": "SENSE_Y_MODE_LN", "num": 3}]},
        )

    def test_scale_is_for_numeric_arguments_only(self):
        # on an enum argument it is an authoring error
        _, errors = self._hosts([self.ODR + " scale=0.1 unit=dB"])
        self.assertTrue(any("scale= only applies to a numeric argument" in e for e in errors))
        _, errors = self._hosts([self.ODR + " scale=zero"])
        self.assertTrue(any("must be a positive number" in e for e in errors))

    def test_control_when_is_compiled_and_must_resolve(self):
        hosts, errors = self._hosts(
            [self.ODR + ' when="set_mode.mode != SENSE_Y_MODE_LP"']
        )
        self.assertEqual(errors, [])
        self.assertEqual(
            hosts[0]["controls"][0]["when"],
            {"op": "!=", "args": [{"ref": "set_mode.mode"}, {"member": "SENSE_Y_MODE_LP", "num": 2}]},
        )
        _, errors = self._hosts([self.ODR + ' when="set_nope.mode == 1"'])
        self.assertTrue(any("no exposed function named 'set_nope'" in e for e in errors))

    def test_sample_rate_must_be_computable(self):
        # enum members carry it…
        _, errors = self._hosts([self.ODR])
        self.assertEqual(errors, [])
        # …a member without a quantity would make the rule silently never fire
        import gen_studio_manifest as gsm

        header = self.HEADER
        try:
            type(self).HEADER = header.replace(" @studio value=6.25", "")
            gsm.ENUM_MEMBERS.clear()
            _, errors = self._hosts([self.ODR])
        finally:
            type(self).HEADER = header
            gsm.ENUM_MEMBERS.clear()
        self.assertTrue(any("needs `@studio value=<Hz>`" in e and "SENSE_Y_ODR_6HZ" in e for e in errors), errors)
        # an explicit rate= expression is parsed like any other, and needs the role
        hosts, errors = self._hosts(
            ['@studio control odr label="Data rate" tier=basic default=SENSE_Y_ODR_100HZ role=sample_rate rate="1000 / (1 + odr)"']
        )
        self.assertEqual(errors, [])
        self.assertEqual(hosts[0]["controls"][0]["rate"]["op"], "/")
        _, errors = self._hosts(
            ['@studio control odr label="Data rate" tier=basic default=SENSE_Y_ODR_100HZ rate="1000 / odr"']
        )
        self.assertTrue(any("only means something with role=sample_rate" in e for e in errors))

    def test_allow_narrows_a_shared_enum_to_this_arguments_members(self):
        hosts, errors = self._hosts([self.ODR])
        self.assertEqual(errors, [])
        self.assertEqual(
            [c["name"] for c in hosts[1]["controls"][0]["choices"]],
            ["SENSE_Y_MODE_LP", "SENSE_Y_MODE_LN"],
        )

    def test_hazard_resolves_members_to_values(self):
        hosts, errors = self._hosts(
            [self.ODR + ' hazard="too slow (6.25 Hz)" hazard_values=SENSE_Y_ODR_6HZ']
        )
        self.assertEqual(errors, [])
        self.assertEqual(
            hosts[0]["controls"][0]["hazard"],
            {"reason": "too slow (6.25 Hz)", "values": [0x0C]},
        )
        # no hazard= → no key
        hosts, errors = self._hosts([self.ODR])
        self.assertEqual(errors, [])
        self.assertNotIn("hazard", hosts[0]["controls"][0])

    def test_hazard_on_an_allow_narrowed_enum(self):
        hosts, errors = self._hosts(
            [self.ODR],
            mode_tags=['@studio control mode label="Power mode" tier=advanced default=SENSE_Y_MODE_LN '
                       'allow=SENSE_Y_MODE_LP,SENSE_Y_MODE_LN hazard="drains the battery" hazard_values=SENSE_Y_MODE_LP'],
        )
        self.assertEqual(errors, [])
        self.assertEqual(hosts[1]["controls"][0]["hazard"], {"reason": "drains the battery", "values": [2]})

    def test_hazard_mistakes_fail_the_build(self):
        cases = {
            # hazard_values without a reason
            'needs hazard="<short reason>"': [self.ODR + " hazard_values=SENSE_Y_ODR_6HZ"],
            # a reason without values
            "needs hazard_values=": [self.ODR + ' hazard="x"'],
            # an unknown member
            "hazard_values=SENSE_Y_ODR_1HZ is not a member": [
                self.ODR + ' hazard="x" hazard_values=SENSE_Y_ODR_1HZ'
            ],
            # the default must never be hazardous
            "the default is a hazard value": [
                self.ODR + ' hazard="x" hazard_values=SENSE_Y_ODR_100HZ'
            ],
        }
        for needle, tags in cases.items():
            hosts, errors = self._hosts(tags)
            self.assertTrue(any(needle in e for e in errors), f"{needle!r} not in {errors}")
            self.assertNotIn("hazard", hosts[0]["controls"][0])
        # a member the argument does not offer (allow=) is not a hazard it can take
        _, errors = self._hosts(
            [self.ODR],
            mode_tags=['@studio control mode label="Power mode" tier=advanced default=SENSE_Y_MODE_LN '
                       'allow=SENSE_Y_MODE_LN hazard="x" hazard_values=SENSE_Y_MODE_LP'],
        )
        self.assertTrue(any("not one of the offered members" in e for e in errors), errors)

    def _limit_hosts(self, control_tag, range_doc="@param neg_v [0..95] V Negative limit"):
        """One numeric-argument setter (`set_limit(tile, uint8_t neg_v)`) for hazard_above."""
        import gen_studio_manifest as gsm

        gsm.VIBE_ERRORS.clear()
        lines = ["@studio expose category=tile name=set_limit section=config", control_tag]
        if range_doc:
            lines.append(range_doc)
        tags = parse_studio_tags(lines)
        sig = {
            "returns": "void",
            "name": "tile_sense_y_set_limit",
            "params": [{"name": "tile", "ctype": "tile_t *"}, {"name": "neg_v", "ctype": "uint8_t"}],
        }
        with redirect_stderr(io.StringIO()):
            host = build_host_entry(tags[0][2], lines, sig, "y.h", scope="tile", all_tags=tags)
        gsm.resolve_vibe_settings([host], "y.h")
        return host, list(gsm.VIBE_ERRORS)

    LIMIT = '@studio control neg_v label="Negative limit" tier=basic default=10'

    def test_hazard_above_on_a_numeric_argument(self):
        host, errors = self._limit_hosts(self.LIMIT + ' hazard="damages PowerHap" hazard_above=10')
        self.assertEqual(errors, [])
        self.assertEqual(host["controls"][0]["hazard"], {"reason": "damages PowerHap", "above": 10})
        # the default may sit AT the threshold, and hex works like default=
        host, errors = self._limit_hosts(
            '@studio control neg_v label="Negative limit" tier=basic default=0x0A hazard="x" hazard_above=0x0A'
        )
        self.assertEqual(errors, [])
        self.assertEqual(host["controls"][0]["hazard"]["above"], 10)

    def test_hazard_above_mistakes_fail_the_build(self):
        cases = {
            # a threshold without a reason
            'hazard_above=… needs hazard="<short reason>"': self.LIMIT + " hazard_above=10",
            # both forms at once
            "not both": self.LIMIT + ' hazard="x" hazard_values=20 hazard_above=10',
            # not an integer
            "must be an integer": self.LIMIT + ' hazard="x" hazard_above=10.5',
            # outside [min..max]
            "hazard_above=96 must lie within [0..95)": self.LIMIT + ' hazard="x" hazard_above=96',
            # at max it marks nothing
            "hazard_above=95 must lie within": self.LIMIT + ' hazard="x" hazard_above=95',
            "hazard_above=-1 must lie within": self.LIMIT + ' hazard="x" hazard_above=-1',
            # the default must not be hazardous
            "the default 20 is above hazard_above=10": (
                '@studio control neg_v label="Negative limit" tier=basic default=20 hazard="x" hazard_above=10'
            ),
        }
        for needle, tag in cases.items():
            host, errors = self._limit_hosts(tag)
            self.assertTrue(any(needle in e for e in errors), f"{needle!r} not in {errors}")
            self.assertNotIn("hazard", host["controls"][0])
        # no [min..max] to check it against (also its own numeric-range error)
        host, errors = self._limit_hosts(self.LIMIT + ' hazard="x" hazard_above=10', range_doc=None)
        self.assertTrue(any("needs the argument's `@param [min..max]`" in e for e in errors), errors)
        # an enum argument takes hazard_values=, not a threshold
        hosts, errors = self._hosts([self.ODR + ' hazard="x" hazard_above=8'])
        self.assertTrue(any("only applies to a numeric argument" in e for e in errors), errors)
        self.assertNotIn("hazard", hosts[0]["controls"][0])

    def test_authoring_mistakes_fail_the_build(self):
        cases = {
            "no exposed function named 'set_nope'": [self.ODR, '@studio require expr="set_nope.x == 1" message="m"'],
            "has no argument 'speed'": [self.ODR, '@studio require expr="speed > 1" message="m"'],
            "unexpected": [self.ODR, '@studio require expr="odr >" message="m"'],
            "needs default=": ['@studio control odr label="Data rate" tier=basic'],
            'needs expr="…" and message="…"': [self.ODR, '@studio require expr="odr > 1"'],
        }
        for needle, tags in cases.items():
            _, errors = self._hosts(tags)
            self.assertTrue(any(needle in e for e in errors), f"{needle!r} not in {errors}")
        # two offered members with one register value is ambiguous…
        _, errors = self._hosts(
            [self.ODR],
            mode_tags=['@studio control mode label="Power mode" tier=advanced default=SENSE_Y_MODE_LN'],
        )
        self.assertTrue(any("share a value" in e for e in errors))
        # …and one label may name only one setting
        _, errors = self._hosts(
            [self.ODR],
            mode_tags=['@studio control mode label="Data rate" tier=advanced default=SENSE_Y_MODE_LN allow=SENSE_Y_MODE_LN'],
        )
        self.assertTrue(any("already used" in e for e in errors))


class BuildHostEntryOutBuffer(unittest.TestCase):
    """`@studio out_buffer <cname> type=... length=...` strips the
    param from the DSL-facing list and emits `c_out_buffer` on the host.
    """

    def _build(self, extra_lines=None):
        doxy_lines = [
            "@brief Read raw accelerometer [X, Y, Z].",
            "@studio expose category=tile name=get_raw_accels returns=int[3]",
            "@studio out_buffer buffer type=int16_t length=3",
            "@param buffer Caller-owned buffer receiving the 3 axes.",
        ]
        if extra_lines:
            doxy_lines.extend(extra_lines)
        tags = parse_studio_tags(doxy_lines)
        expose = next((a for v, _, a in tags if v == "expose"), None)
        sig = {
            "returns": "void",
            "name": "tile_sense_i_6p6_get_raw_accels",
            "params": [
                {"name": "tile", "ctype": "tile_t *"},
                {"name": "buffer", "ctype": "int16_t *"},
            ],
        }
        return build_host_entry(
            expose, doxy_lines, sig, "tile_sense_i_6p6.h",
            scope="tile", all_tags=tags,
        )

    def test_out_buffer_stripped_from_params(self):
        host = self._build()
        # Buffer param should not appear in DSL-facing params.
        param_names = [p["name"] for p in host["params"]]
        self.assertNotIn("buffer", param_names)

    def test_c_out_buffer_metadata_emitted(self):
        host = self._build()
        self.assertEqual(
            host["c_out_buffer"],
            {"type": "int16_t", "length": 3},
        )

    def test_dsl_returns_carries_array_type(self):
        host = self._build()
        self.assertEqual(host["dsl_returns"], "int[3]")

    def test_no_out_buffer_no_field(self):
        # Without @studio out_buffer, c_out_buffer must be absent even
        # on void-returning hosts. Gatekeeps against a future default
        # that would emit it unconditionally.
        doxy_lines = [
            "@studio expose category=tile name=sleep",
        ]
        tags = parse_studio_tags(doxy_lines)
        expose = next((a for v, _, a in tags if v == "expose"), None)
        sig = {
            "returns": "void",
            "name": "tile_x_sleep",
            "params": [{"name": "tile", "ctype": "tile_t *"}],
        }
        host = build_host_entry(expose, doxy_lines, sig, "x.h", scope="tile", all_tags=tags)
        self.assertNotIn("c_out_buffer", host)


class BuildHostEntryArrayInParam(unittest.TestCase):
    """`@studio param <cname> type=int[N]` overrides the DSL type for
    a pointer-typed C param so it appears as a fixed-length array in
    the manifest."""

    def test_array_in_param_type_override(self):
        doxy_lines = [
            "@studio expose category=tile name=play_sequence",
            "@studio param effects type=int[16]",
            "@param effects Array of effect indices.",
            "@param count Number of effects.",
        ]
        tags = parse_studio_tags(doxy_lines)
        expose = next((a for v, _, a in tags if v == "expose"), None)
        sig = {
            "returns": "void",
            "name": "tile_drive_h_play_sequence",
            "params": [
                {"name": "tile", "ctype": "tile_t *"},
                {"name": "effects", "ctype": "const uint8_t *"},
                {"name": "count", "ctype": "uint8_t"},
            ],
        }
        host = build_host_entry(
            expose, doxy_lines, sig, "tile_drive_h.h",
            scope="tile", all_tags=tags,
        )
        by_name = {p["name"]: p for p in host["params"]}
        self.assertEqual(by_name["effects"]["type"], "int[16]")
        # count stays int (no override)
        self.assertEqual(by_name["count"]["type"], "int")


class DoxyParamNameAlignmentAfterStripping(unittest.TestCase):
    """When @studio out_buffer strips a param from the middle of the C
    signature, remaining dsl_params still pick up the correct @param
    metadata — aligned by name, not position."""

    def test_out_buffer_doesnt_misalign_neighbour(self):
        doxy_lines = [
            "@studio expose category=tile name=sample_many returns=int[3]",
            "@studio out_buffer buffer type=int16_t length=3",
            "@param buffer Caller-owned buffer.",
            "@param channel [0..3] ADC channel to sample.",
        ]
        tags = parse_studio_tags(doxy_lines)
        expose = next((a for v, _, a in tags if v == "expose"), None)
        sig = {
            "returns": "void",
            "name": "tile_x_sample_many",
            "params": [
                {"name": "tile", "ctype": "tile_t *"},
                {"name": "buffer", "ctype": "int16_t *"},
                {"name": "channel", "ctype": "uint8_t"},
            ],
        }
        host = build_host_entry(
            expose, doxy_lines, sig, "x.h", scope="tile", all_tags=tags,
        )
        by_name = {p["name"]: p for p in host["params"]}
        # channel should carry its own @param metadata, not buffer's.
        # Without by-name alignment this would land the buffer's empty
        # meta on channel and drop the [0..3] range.
        self.assertEqual(by_name["channel"].get("range"), [0, 3])
        self.assertIn("ADC channel", by_name["channel"].get("description", ""))


class LoadBusAddresses(unittest.TestCase):
    """`load_bus_addresses` reads a tile-definition JSON and
    surfaces `interfaces[].parameters.addresses` onto the manifest,
    keyed by bus name."""

    def _write_def(self, payload):
        tmp = Path(tempfile.mkstemp(suffix=".json")[1])
        tmp.write_text(json.dumps(payload))
        self.addCleanup(tmp.unlink)
        return tmp

    def test_none_path_returns_empty(self):
        self.assertEqual(load_bus_addresses(None), {})

    def test_missing_file_returns_empty(self):
        missing = Path("/tmp/does-not-exist-studio-test.json")
        self.assertEqual(load_bus_addresses(missing), {})

    def test_invalid_json_returns_empty(self):
        tmp = Path(tempfile.mkstemp(suffix=".json")[1])
        tmp.write_text("{not valid")
        self.addCleanup(tmp.unlink)
        self.assertEqual(load_bus_addresses(tmp), {})

    def test_extracts_i2c_addresses_with_default(self):
        tmp = self._write_def({
            "interfaces": [
                {
                    "name": "I2C",
                    "parameters": {
                        "addresses": [
                            {"address": "0x69", "is_default": True},
                            {"address": "0x68"},
                        ],
                    },
                }
            ]
        })
        self.assertEqual(
            load_bus_addresses(tmp),
            {"I2C": [
                {"address": "0x69", "is_default": True},
                {"address": "0x68"},
            ]},
        )

    def test_strips_extra_fields_from_address_entries(self):
        # Schema-growth safety: if the tile-def format adds fields per
        # address (e.g., a future `pad_select`), we don't leak them
        # into the manifest until we explicitly surface them. Keeps
        # the manifest shape stable across tile-def schema bumps.
        tmp = self._write_def({
            "interfaces": [
                {
                    "name": "I2C",
                    "parameters": {
                        "addresses": [
                            {"address": "0x50", "future_field": "ignored"},
                        ],
                    },
                }
            ]
        })
        self.assertEqual(
            load_bus_addresses(tmp),
            {"I2C": [{"address": "0x50"}]},
        )

    def test_skips_interfaces_without_addresses(self):
        # I3C (dynamic address assignment) and SPI (CS-based) typically
        # carry no `addresses` list. Omitting them from the output lets
        # the frontend treat "bus key present" as a positive signal
        # that an address variant is selectable for this bus.
        tmp = self._write_def({
            "interfaces": [
                {"name": "I3C", "parameters": {"max_clock_speed": "12.5MHz"}},
                {"name": "SPI", "parameters": {}},
                {
                    "name": "I2C",
                    "parameters": {"addresses": [{"address": "0x42"}]},
                },
            ]
        })
        result = load_bus_addresses(tmp)
        self.assertIn("I2C", result)
        self.assertNotIn("I3C", result)
        self.assertNotIn("SPI", result)

    def test_empty_interfaces_list_returns_empty(self):
        tmp = self._write_def({"interfaces": []})
        self.assertEqual(load_bus_addresses(tmp), {})

    def test_no_interfaces_key_returns_empty(self):
        tmp = self._write_def({"name": "x"})
        self.assertEqual(load_bus_addresses(tmp), {})


class ParseLayerDocs(unittest.TestCase):
    """The hal_/ll_ layer-docs path: dedup of #if variants, curation +
    ordering via `only`, layer tagging, and a warning for missing names."""

    HEADER = """\
#if defined(STM32L011xx)
/** Enable the oscillator. */
static inline void ll_x_enable(void) { }
#elif defined(STM32H523xx)
static inline void ll_x_enable(void) { }
#endif

/** Read the thing. */
static inline uint32_t ll_x_read(uint32_t mask) { return mask; }

/** Not in the curated list. */
static inline void ll_x_extra(void) { }
"""

    def _write(self):
        tmp = Path(tempfile.mkstemp(suffix=".h")[1])
        tmp.write_text(self.HEADER)
        return tmp

    def test_dedup_and_layer_tag(self):
        out = parse_layer_docs(self._write(), "ll")
        # the family-gated #if variant collapses to one entry, source order
        self.assertEqual(
            [f["name"] for f in out], ["ll_x_enable", "ll_x_read", "ll_x_extra"]
        )
        self.assertTrue(all(f["layer"] == "ll" for f in out))
        self.assertEqual(out[0]["brief"], "Enable the oscillator.")

    def test_only_curates_and_orders(self):
        out = parse_layer_docs(self._write(), "ll", only=["ll_x_read", "ll_x_enable"])
        self.assertEqual([f["name"] for f in out], ["ll_x_read", "ll_x_enable"])

    def test_only_warns_on_missing(self):
        err = io.StringIO()
        with redirect_stderr(err):
            out = parse_layer_docs(self._write(), "ll", only=["ll_x_read", "ll_x_nope"])
        self.assertEqual([f["name"] for f in out], ["ll_x_read"])
        self.assertIn("ll_x_nope", err.getvalue())


class FirstBriefTests(unittest.TestCase):
    def test_wrapped_brief_keeps_its_ending(self):
        lines = [
            "@brief  Store the current settings on the tile so they survive a",
            "        power cycle.",
            "",
            "Longer description that is not part of the brief.",
        ]
        self.assertEqual(
            first_brief(lines),
            "Store the current settings on the tile so they survive a power cycle.",
        )

    def test_brief_ends_at_the_next_command(self):
        lines = ["@brief  Read it.", "@studio expose category=tile", "@param x  X."]
        self.assertEqual(first_brief(lines), "Read it.")


class ExtractSignatureShapes(unittest.TestCase):
    """Declaration shapes the SDK reference used to drop or mangle."""

    def sig(self, decl):
        return extract_signature(decl, 0)

    def test_pointer_glued_to_name(self):
        s = self.sig("hal_i2c_t *core_i2c_handle_for_bus(uint8_t bus);")
        self.assertEqual(s["name"], "core_i2c_handle_for_bus")
        self.assertEqual(s["returns"], "hal_i2c_t *")

    def test_spaced_pointer_unchanged(self):
        s = self.sig("static inline uint8_t * f(void) { return 0; }")
        self.assertEqual((s["name"], s["returns"]), ("f", "uint8_t *"))

    def test_core_inline_is_a_storage_class_not_a_return_type(self):
        s = self.sig("CORE_INLINE core_status_t core_x_init(core_x_t *h,\n"
                     "                                    uint32_t hz) { return CORE_OK; }")
        self.assertEqual(s["name"], "core_x_init")
        self.assertEqual(s["returns"], "core_status_t")
        self.assertEqual([p["ctype"] for p in s["params"]], ["core_x_t *", "uint32_t"])
        s = self.sig("CORE_INLINE uint8_t *core_x_buf(void) { return 0; }")
        self.assertEqual((s["name"], s["returns"]), ("core_x_buf", "uint8_t *"))

    def test_function_pointer_typedef_is_not_a_function(self):
        self.assertIsNone(self.sig("typedef void (*cb_t)(void *ctx, int x);"))

    def test_variadic_kept_in_doc_signature_only(self):
        src = "int hal_x_printf(const char *fmt, ...)\n    __attribute__((format(printf, 1, 2)));"
        s = self.sig(src)
        self.assertTrue(s["variadic"])
        self.assertEqual([p["name"] for p in s["params"]], ["fmt"])
        doc = build_doc_entry(["Printf."], s, False, src, 0)
        self.assertEqual(doc["signature"], "hal_x_printf(const char * fmt, ...)")


class ArrayParamsInDocs(unittest.TestCase):
    def test_array_param_in_doc_signature_not_in_host_params(self):
        src = "static inline void core_uid_read(uint32_t out[3]) { }"
        s = extract_signature(src, 0)
        self.assertEqual(s["params"], [])
        doc = build_doc_entry(["Read the ID."], s, False, src, 0)
        self.assertEqual(doc["signature"], "core_uid_read(uint32_t out[3])")
        self.assertEqual(doc["params"][0]["ctype"], "uint32_t[3]")


class ParseSdkGaps(unittest.TestCase):
    HEADER = """/**
 * core_demo.h
 *
 * @studio category demo label=Core.Demo icon=x
 *
 * @studio coverage
 *   id:    demo
 *   name:  Demo — a subsystem
 *   page:  /docs/sdk/demo
 *   blurb: Not published.
 */
void core_demo(void);

// @studio unsupported tier=1 value=H title="First gap"
//   Two lines of
//   explanation.
//
// @studio unsupported tier=2 value=L title="Second gap"
//   One line.
#endif
"""

    def test_blocks_and_identity(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "core_demo.h"
            p.write_text(self.HEADER)
            g = parse_sdk_gaps(p)
        self.assertEqual(
            (g["id"], g["name"], g["page"], g["category"], g["header"]),
            ("demo", "Demo — a subsystem", "/docs/sdk/demo", "demo", "core_demo.h"))
        self.assertEqual(g["gaps"], [
            {"title": "First gap", "brief": "Two lines of explanation.", "tier": 1, "value": "H"},
            {"title": "Second gap", "brief": "One line.", "tier": 2, "value": "L"},
        ])

    def test_header_without_gaps(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "core_none.h"
            p.write_text("/** core_none.h */\nvoid f(void);\n")
            self.assertIsNone(parse_sdk_gaps(p))


class TileUsage(unittest.TestCase):
    """`@studio usage` -> top-level `usage` in BOTH manifests, from one parser."""

    HEADER = """/**
 * @file   tile_demo_x.h
 * @brief  Demo tile.
 *
 * @studio tile label=Demo.X icon=x
 *
 * @studio usage
 *   Starts measuring when init returns; getters
 *   return the latest sample.
 *
 * @studio unsupported severity=niche category="Thing" section=advanced
 *   Not usage text.
 */
#ifndef X
#define X
#endif
"""

    def _write(self, d, text):
        p = Path(d) / "tile_demo_x.h"
        p.write_text(text)
        return p

    def test_multiline_block(self):
        want = "Starts measuring when init returns; getters return the latest sample."
        with tempfile.TemporaryDirectory() as d:
            p = self._write(d, self.HEADER)
            self.assertEqual(tile_usage(p), want)
            self.assertEqual(parse_file_header(self.HEADER).get("usage"), want)

    def test_inline_and_quoted(self):
        text = self.HEADER.replace(
            " * @studio usage\n *   Starts measuring when init returns; getters\n"
            " *   return the latest sample.\n",
            ' * @studio usage "Call read() first."\n')
        self.assertEqual(parse_file_header(text).get("usage"), "Call read() first.")

    def test_absent(self):
        text = self.HEADER.split(" * @studio usage")[0] + " */\n#endif\n"
        with tempfile.TemporaryDirectory() as d:
            p = self._write(d, text)
            self.assertIsNone(tile_usage(p))
        self.assertNotIn("usage", parse_file_header(text))


class DriverRevs(unittest.TestCase):
    """`revs=` on `@studio tile` -> `driver.revs` (palette) and `revs` (docs)."""

    HEADER = """/**
 * @file   tile_demo_x.h
 * @brief  Demo tile.
 *
 * @studio tile label=Demo.X icon=x revs=c,d
 */
#ifndef X
#define X
#endif
"""

    def test_listed(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "tile_demo_x.h"
            p.write_text(self.HEADER)
            self.assertEqual(driver_revs(p), ["c", "d"])
        self.assertEqual(parse_file_header(self.HEADER).get("revs"), ["c", "d"])

    def test_absent(self):
        text = self.HEADER.replace(" revs=c,d", "")
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "tile_demo_x.h"
            p.write_text(text)
            self.assertIsNone(driver_revs(p))
        self.assertNotIn("revs", parse_file_header(text))

    def test_malformed(self):
        for bad in ("revs=", "revs=C", "revs=c,,d", "revs=c;d"):
            with self.assertRaises(ValueError, msg=bad):
                parse_tile_revs([f"@studio tile label=Demo.X {bad}"])

    def test_shipped_driver(self):
        root = Path(__file__).resolve().parent.parent
        self.assertEqual(driver_revs(root / "drivers/tile_sense_i_9.h"), ["c"])
        manifest = json.loads((root / "manifests/tile_sense_i_9.json").read_text())
        self.assertEqual(manifest["driver"]["revs"], ["c"])
        self.assertNotIn("revs", manifest["palette"])


if __name__ == "__main__":
    unittest.main()
