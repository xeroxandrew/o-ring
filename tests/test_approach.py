import copy
import json
import unittest
from unittest.mock import patch

from cloud import adapt, approach, paired
from tests.test_ten import inventory


class ApproachTests(unittest.TestCase):
    def setUp(self):
        self.pins = inventory()
        self.commit = "a"*40
        self.parent = dict(commit="b"*40, adapter="c"*64, frozen_before="d"*64, final="e"*64)
        errors = {key: {p: {str(n): dict(arm_rad=.1, arm_rad_max=.2, clip=.3, clip_max=.4)
                            for n in (1, 4, 16)} for p in ("A", "B")}
                  for key in ("pretrained", "one_step", "continued")}
        self.report = dict(commit=self.commit, protocol=approach.protocol(self.pins), updates=48,
                           original_predictions=self.parent["final"], origin=adapt.digest(self.parent),
                           frozen_before="d"*64, frozen_after="d"*64, adapter_bytes=adapt.PARAMETERS*4+256,
                           samples="0"*64, targets="1"*64, adapter="2"*64, initial="3"*64,
                           final="4"*64, reloaded="4"*64, changed_factors=10, changed_predictions=30,
                           parameters=adapt.PARAMETERS, before=[.2]*120, after=[.3]*120, errors=errors,
                           gradient_norm=[.2]*48, update_norm=[.1]*48, training_loss=[.3]*48)

    @patch("cloud.adapt.validate")
    def test_pin_same_parent_and_account_for_all_updates_even_if_loss_increases(self, validate):
        check = lambda report: approach.validate(report, self.pins, self.commit, self.parent)
        check(self.report)
        validate.assert_called_once_with(self.parent, self.pins, self.parent["commit"])
        for edit in (dict(origin="e"*64), dict(original_predictions="a"*64), dict(frozen_after="a"*64),
                     dict(adapter="c"*64), dict(adapter_bytes=20), dict(updates=47), dict(changed_factors=5),
                     dict(changed_predictions=31), dict(reloaded="f"*64), dict(gradient_norm=[.3]*47),
                     dict(update_norm=[0.]*48), dict(after=[float("nan")]*120), dict(before=[.2]*119),
                     dict(protocol=dict(self.report["protocol"], frames=list(range(1, 13))))):
            with self.subTest(fields=edit.keys()), self.assertRaises(ValueError):
                check(dict(self.report, **edit))
        bad = copy.deepcopy(self.report)
        bad["errors"]["continued"]["B"]["4"]["clip"] = float("inf")
        with self.assertRaises(ValueError):
            check(bad)

    @patch("cloud.adapt.validate")
    def test_fresh_worker_reproduces_same_windows_and_predictions(self, validate):
        self.assertLess(len(json.dumps(self.report)), 65536)
        self.assertEqual(approach.CHECKS, [*range(10), *range(40, 50), *range(80, 90)])
        fresh = dict(self.report, updates=0, parent=adapt.digest(self.report), commit="7"*40)
        check = lambda report: approach.validate(report, self.pins, fresh["commit"], self.parent, self.report)
        check(fresh)
        for edit in (dict(parent="9"*64), dict(samples="8"*64), dict(targets="5"*64), dict(updates=48),
                     dict(adapter="6"*64), dict(reloaded="9"*64, final="9"*64), dict(after=[.1]*120)):
            with self.subTest(fields=edit.keys()), self.assertRaises(ValueError):
                check(dict(fresh, **edit))

    @patch("cloud.ten.validate")
    @patch("cloud.approach.validate", side_effect=ValueError("Invalid origin"))
    def test_parent_required_before_loading_continued_weights(self, validate, roster):
        with self.assertRaisesRegex(ValueError, "Invalid origin"):
            paired._source(None, self.pins, "art_"+"a"*32, self.report, self.parent)
        validate.assert_called_once_with(self.report, self.pins, self.commit, self.parent)
