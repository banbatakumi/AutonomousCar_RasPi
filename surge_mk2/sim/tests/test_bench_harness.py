"""`sim.bench` の走らせ方そのもの（検証器の検証。2026-12-08 のレビュー V-1・V-2・V-6）。

- V-1: 土台のシムの設定は `SimParams()` の既定値。sim.gui が書き換える `config/sim_params.json` は
  `sim_params_from_gui` のときだけ読む。使った全値が結果に残る
- V-2: 既定は仮想時間で、同じ seed・同じ指定なら同じ結果になる（壁時計の負荷に左右されない）。
  壁時計（`realtime`）でホストが詰まった走行は `Result.invalid` で無効になる
- V-6: 組み立て・走行の途中で落ちても `mapstore.MAPS_DIR` と一時ディレクトリが残らない
"""

from __future__ import annotations

import json
import math

import pytest

import sim.params as sim_params_mod
from raspi.auto import mapstore
from sim.bench import Bench, BenchOptions, _resolve_course
from sim.bench_report import Result
from sim.clock import VirtualClock
from sim.params import SimParams


def _bench(**kw) -> Bench:
    return Bench(_resolve_course("normal"), "ftg", {}, BenchOptions(quiet=True, **kw))


@pytest.fixture
def gui_saved(tmp_path, monkeypatch):
    """sim.gui が値を触って保存した状態（drop 30%・時計のずれ 0）を作る。"""
    f = tmp_path / "sim_params.json"
    f.write_text(json.dumps({"lidar_drop_rate": 0.3, "stm_clock_ppm": 0.0}))
    monkeypatch.setattr(sim_params_mod, "SIM_PARAMS_CONF", f)
    return f


def test_bench_ignores_gui_saved_params_by_default(gui_saved):
    with _bench() as b:
        assert b.sim.params == SimParams()
        assert b.res.sim_params["lidar_drop_rate"] == SimParams().lidar_drop_rate
        assert "既定値のまま" in b.res.sim_params_line()
    # `--sim` の上書きも既定値の上に重ねる（前は保存値の上に重ねていた）
    with _bench(sim_params={"gyro_bias_dps": 0.0}) as b:
        assert b.sim.params.lidar_drop_rate == SimParams().lidar_drop_rate
        assert b.sim.params.gyro_bias_dps == 0.0
        assert "gyro_bias_dps=0" in b.res.sim_params_line()


def test_bench_reads_gui_params_only_when_asked(gui_saved):
    with _bench(sim_params_from_gui=True) as b:
        assert b.sim.params.lidar_drop_rate == 0.3
        assert b.res.sim_params["stm_clock_ppm"] == 0.0
        assert str(gui_saved) in b.res.sim_params_src
        assert "lidar_drop_rate=0.3" in b.res.sim_params_line()


def test_trace_meta_has_all_sim_params(tmp_path):
    trace = tmp_path / "t.csv"
    with _bench(trace=trace) as b:
        b.run(0.5)
    meta = json.loads((tmp_path / "t.csv.meta.json").read_text())
    assert set(meta["sim_params"]) == set(SimParams().__dataclass_fields__)
    assert meta["clock"].startswith("仮想時間")


def _fingerprint(seed: int) -> tuple:
    with _bench(seed=seed) as b:
        r = b.run(4.0)
        v = b.sim.vehicle
        return (r.plans, round(r.distance, 9), round(v.x, 9), round(v.y, 9), round(v.yaw, 9),
                tuple(round(e, 9) for e in r.pose_err[-20:]), r.loop_gap_ms, r.advance_clamps)


def test_virtual_time_is_deterministic():
    """同じ seed・同じ指定の 2 回は完全に一致する（計画の回数・車の真値・自己位置の誤差まで）。"""
    a, b = _fingerprint(3), _fingerprint(3)
    assert a == b
    assert a[0] > 30 and a[1] > 0.5          # ちゃんと走っている（4 秒で 10Hz の計画）
    assert a[-1] == 0                        # 仮想時間では頭打ちが起きない


def test_virtual_time_runs_at_the_planned_rates():
    with _bench() as b:
        assert isinstance(b.clock, VirtualClock)
        t0 = b.clock.now_ns()
        r = b.run(3.0)
        assert 3.0 <= (b.clock.now_ns() - t0) / 1e9 < 3.05
        assert 28 <= r.plans <= 31             # LiDAR 10Hz
        assert r.loop_gap_ms <= 10.0 + 1e-6    # 指令 100Hz の周期と read_timeout の内側
        assert not r.invalid


def test_realtime_stall_marks_result_invalid():
    """壁時計でホストが 0.25s を超えて止まると、仮想 STM32 のシム時間が消える → 無効。"""
    with _bench(realtime=True) as b:
        b.run(0.2)
        import time
        time.sleep(0.4)                       # ホストが詰まった
        r = b.run(0.2)
    assert r.advance_clamps >= 1 and r.advance_lost_s > 0.1
    assert any("頭打ち" in x for x in r.invalid)
    assert "無効な走行" in r.report()


def test_result_invalid_thresholds():
    r = Result()
    assert r.invalid == []
    r.loop_gap_ms = 150.0
    assert any("ループ" in x for x in r.invalid)


def test_maps_dir_restored_when_setup_fails():
    real = mapstore.MAPS_DIR
    with pytest.raises(SystemExit):
        _bench(vehicle={"no_such_field": 1.0})
    assert mapstore.MAPS_DIR == real
    with pytest.raises(SystemExit):
        _bench(map_name="no_such_map_xyz")
    assert mapstore.MAPS_DIR == real


def test_maps_dir_restored_when_run_raises():
    real = mapstore.MAPS_DIR
    tmp = None
    with pytest.raises(RuntimeError):
        with _bench() as b:
            tmp = b._tmp_maps_dir
            assert mapstore.MAPS_DIR == tmp != real

            def boom(*a, **k):
                raise RuntimeError("planner が落ちた")
            b.planner.plan = boom
            b.run(1.0)
    assert mapstore.MAPS_DIR == real
    assert tmp is not None and not tmp.exists()


def test_virtual_poll_never_spins_in_place():
    """仮想時間の `poll()` は、何も届かなくても必ず時計を進める（同じ時刻で回り続けない）。"""
    with _bench() as b:
        link = b.link
        link.wake_ns = None
        for _ in range(2000):
            t = b.clock.now_ns()
            frames = link.poll()
            assert frames or b.clock.now_ns() > t
        assert math.isfinite(b.sim.vehicle.x)


def test_slam_bench_time_sync_option():
    """`slam_bench --time-sync`: STM32 の時計（ドリフト＋オフセット）を時刻同期で Pi の時刻へ戻す。既定は通さない。"""
    from sim.slam_bench import NS, RunConfig, StmClockSync
    assert RunConfig().stm_clock_ppm is None             # 既定は今までどおり（時刻同期は完全）
    cs = StmClockSync(3378.0, seed=0)
    assert cs.to_pi(cs.stm_us(0), 123) == 123            # 収束前は受信時刻で代用
    errs = []
    for k in range(1, 3001):                             # 30 秒、100Hz
        t = k * NS // 100
        cs.step(t)
        if k > 2000:                                     # 回帰は 15 秒ぶん貯まってから（TimeSync）
            errs.append(abs(cs.to_pi(cs.stm_us(t), t) - t))
    assert max(errs) < 1_000_000                         # 回帰の後は 1ms 以内（ドリフト 3378ppm を除けている）
    assert cs.stm_us(10 * NS) - cs.stm_us(0) > 10_030_000  # 時計は実際に進みが速い
