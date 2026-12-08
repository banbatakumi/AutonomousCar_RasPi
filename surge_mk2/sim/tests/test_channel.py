"""`sim/channel.py` の SimChannel: コースの一覧のキャッシュ（レビュー P-11）と、形の合わない操作の扱い。"""

from __future__ import annotations

import types

import sim.channel as ch
from sim.params import SimParams


def _channel(monkeypatch, calls: list) -> ch.SimChannel:
    # ポートを開かずに作る（動いているシムとぶつからない）
    c = ch.SimChannel.__new__(ch.SimChannel)
    c.course_dir = None
    c._next_ns = 0
    c.enabled = True
    c._courses = []
    c._courses_ns = None

    def fake_list(*a):
        calls.append(1)
        return []
    monkeypatch.setattr(ch, "list_courses", fake_list)
    return c


def test_course_list_is_cached(monkeypatch):
    calls: list = []
    c = _channel(monkeypatch, calls)
    for i in range(40):                                # 20Hz で 2 秒
        c._course_names(i * 50_000_000)
    assert len(calls) == 1
    c._course_names(2_000_000_000)                     # 間隔を過ぎたら読み直す
    assert len(calls) == 2


def test_apply_ignores_malformed_messages(monkeypatch):
    c = _channel(monkeypatch, [])
    saved = []
    params = SimParams()
    params.save = lambda: saved.append(1)
    sim = types.SimpleNamespace(params=params, vehicle=types.SimpleNamespace(x=0.0, y=0.0, yaw=0.0))
    for msg in (b"x", 3, ["set_param"], None,
                {"type": "set_param", "key": "lidar_drop_rate", "value": "0.5"},
                {"type": "set_param", "key": "lidar_drop_rate", "value": float("nan")},
                {"type": "set_param", "key": "lidar_drop_rate"},
                {"type": "nudge", "dx": "a"}):
        c._apply(msg, sim)                             # 例外を出さない
    assert params.lidar_drop_rate == SimParams().lidar_drop_rate and not saved
    c._apply({"type": "set_param", "key": "lidar_drop_rate", "value": 0.1}, sim)
    assert params.lidar_drop_rate == 0.1 and saved
