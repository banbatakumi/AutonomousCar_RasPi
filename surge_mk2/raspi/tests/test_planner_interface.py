"""planning_node が planner を呼ぶ口（`raspi/auto/base.py` の `Planner`）の約束のテスト（レビュー VC-3）。

以前は planning_node が `getattr(planner, "set_engaged", None)` のように「持っていれば呼ぶ」で
約12個の口を呼び分けていた。名前を1文字打ち間違えると、エラーも出ずに安全機能（解除時に経路に
沿って止める、など）が働かなくなる。今は口を全部基底に宣言し、**基底に無い public メソッドを
planner が持ったら落ちる**ようにしてある。
"""

import difflib
import inspect
import unittest

from raspi.auto.base import Planner
from raspi.auto.registry import PLANNERS

#: 基底に無いが、planning_node からは呼ばれない public メソッド（planner の中の部品・試験の手順）。
#: 足すときは「planning_node から呼ばれる口ではない」ことを確かめてから。呼ばれる口なら基底に宣言する
_OWN_PUBLIC = {
    "build_path",                               # E2EFusion: 経路点から経路を組む（tick と plan の部品）
    "done", "failed",                           # ParkToPoint: 状態の読み出し（property）
    # 直線の試験（`raspi/auto/_calib_common.StraightTest`）の手順を各試験が埋める口
    "leg_count", "leg_step", "leg_title", "leg_speed", "leg_torque", "leg_stop_decel",
    "leg_overrides", "keep_limit", "profile", "cycles", "kind", "ramp_s",
    "decel_by_speed", "brake_decel_guess",
}

_HOOKS = {n for n, v in vars(Planner).items() if not n.startswith("_") and callable(v)}


def _public_methods(cls: type) -> dict[str, str]:
    """`cls` が（基底より下で）定義した public メソッド → 定義したクラス名。"""
    out: dict[str, str] = {}
    for c in cls.__mro__:
        if c is Planner or c is object:
            continue
        for n, v in vars(c).items():
            if n.startswith("_"):
                continue
            if inspect.isfunction(v) or isinstance(v, (staticmethod, classmethod, property)):
                out.setdefault(n, c.__name__)
    return out


def _unknown(cls: type) -> list[str]:
    return [f"{owner}.{n}" for n, owner in _public_methods(cls).items()
            if not (n in _HOOKS or n in _OWN_PUBLIC or hasattr(Planner, n))]


class TestPlannerInterface(unittest.TestCase):

    def test_no_unknown_public_methods(self):
        """基底に無い名前の public メソッドは、打ち間違いか、基底への宣言漏れ。"""
        bad = [f"{pid}: {u}" for pid, cls in PLANNERS.items() for u in _unknown(cls)]
        self.assertEqual(bad, [], "基底 `Planner` に無い public メソッド（口なら base.py に宣言する）")

    def test_a_typo_is_caught(self):
        """検査そのものが打ち間違いを見つけられること（検証器を先に確かめる）。"""
        class Typo(Planner):
            def set_engage(self, engaged: bool) -> None:     # set_engaged の打ち間違い
                pass
        self.assertEqual(_unknown(Typo), ["Typo.set_engage"])

    def test_own_public_names_are_not_typos_of_hooks(self):
        """許可した名前が、基底の口の打ち間違いに見えないこと（`set_engage` を許可してしまわない）。"""
        for n in _OWN_PUBLIC:
            close = difflib.get_close_matches(n, _HOOKS, n=1, cutoff=0.85)
            self.assertEqual(close, [], f"{n} は {close} の打ち間違いに見える")

    def test_overridden_hooks_keep_the_base_signature(self):
        """口を上書きするときに引数の数を変えない（planning_node は基底の形で呼ぶ）。"""
        for pid, cls in PLANNERS.items():
            for n in _HOOKS:
                base_fn = inspect.getattr_static(Planner, n)
                fn = inspect.getattr_static(cls, n)
                if fn is base_fn or not inspect.isfunction(fn):
                    continue
                want = len(inspect.signature(base_fn).parameters)
                got = inspect.signature(fn).parameters
                required = sum(p.default is inspect.Parameter.empty
                               and p.kind in (p.POSITIONAL_ONLY, p.POSITIONAL_OR_KEYWORD)
                               for p in got.values())
                self.assertLessEqual(required, want, f"{pid}.{n} の必須引数が基底より多い")
                self.assertGreaterEqual(len(got), required)

    def test_base_hooks_do_nothing(self):
        """既定の口は何もしない（呼んでも例外にならず、判断を変えない値を返す）。"""
        p = Planner()
        p.on_vehicle_state(None)
        p.set_engaged(True)
        p.close()
        p.request_routes("{}")
        p.request_route("a")
        p.request_signal("left")
        self.assertFalse(p.reload_if_changed("x"))
        self.assertIsNone(p.tick(None))
        self.assertIsNone(p.release_stop_decel({}))
        p.on_disengage()                            # 既定は reset()

    def test_overrides(self):
        from raspi.auto.follow_the_gap import FollowTheGap
        from raspi.auto.slam2d_raceline import Slam2dRaceLine
        self.assertTrue(Slam2dRaceLine.overrides("on_disengage"))
        self.assertFalse(FollowTheGap.overrides("on_disengage"))


if __name__ == "__main__":
    unittest.main()
