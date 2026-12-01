"""`raspi/tools/encoder_mirror.py`: 前輪の生の角度から鏡像の区間を拾う。"""

import numpy as np

from raspi.tools.encoder_mirror import mirrored, segments, steer_table

R_WHEEL = 0.031


def _run(mirror_from: int, mirror_to: int, n: int = 400, v: float = 2.0):
    """100Hz・一定速度。FL は取付が逆（角度が減る）、FR は増える。[mirror_from, mirror_to) の間だけ両輪が鏡像。"""
    t = np.arange(n) * 0.01
    true = np.stack([-v / R_WHEEL * t, v / R_WHEEL * t], axis=1) % (2 * np.pi)
    fa = true.copy()
    fa[mirror_from:mirror_to] = (2 * np.pi - true[mirror_from:mirror_to]) % (2 * np.pi)
    rear = np.full(n, v)
    steer = np.where((np.arange(n) >= mirror_from) & (np.arange(n) < mirror_to), 0.4, 0.0)
    return t, fa, rear, np.full(n, v), steer


def test_finds_the_mirrored_span_on_both_wheels():
    t, fa, rear, speed, steer = _run(200, 230)
    flags = mirrored(t, fa, rear)
    # 入る瞬間・戻る瞬間の 1 標本は飛び（量も向きも当てにならない）なので、内側だけ確かめる
    assert flags[202:229].all()
    assert not flags[:199].any() and not flags[232:].any()
    segs = segments(t, flags, speed, steer)
    assert {s.wheel for s in segs} == {"FL", "FR"}
    assert all(abs(s.t0 - 2.0) < 0.03 and 250 < s.ms < 320 for s in segs)


def test_no_mirror_no_segments_and_stopped_is_ignored():
    t, fa, rear, speed, steer = _run(0, 0)
    assert not mirrored(t, fa, rear).any()
    rear[:] = 0.0                                  # 止まっている（後輪 0）なら判定しない
    assert not mirrored(t, fa, rear).any()


def test_steer_table_reports_the_share_per_band():
    t, fa, rear, speed, steer = _run(200, 300)
    rows = steer_table(mirrored(t, fa, rear), rear, steer)
    left = [r for r in rows if r[0] == 0.35][0]
    straight = [r for r in rows if r[0] == -0.05][0]
    assert left[3] > 0.95 and straight[3] < 0.02
