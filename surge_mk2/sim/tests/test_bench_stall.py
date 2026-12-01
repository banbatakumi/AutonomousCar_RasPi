"""`sim/bench_faults.StallRunner`（`sim.bench --stall`）: 決めた場所に入るたびに 1 回、決めた時間だけ止まる。"""

import pytest

from sim.bench_faults import StallRunner, parse_stall


def test_parse():
    assert parse_stall("8.0,2.9,0.3:0.34") == (8.0, 2.9, 0.3, 0.34, "all")
    assert parse_stall("1,2,0.5:1:plan") == (1.0, 2.0, 0.5, 1.0, "plan")
    for bad in ("8,2.9:0.3", "8,2.9,0.3", "8,2.9,0.3:0.3:x"):
        with pytest.raises(SystemExit):
            parse_stall(bad)


def test_stalls_once_per_entry_for_the_duration():
    r = StallRunner([(0.0, 0.0, 0.3, 0.34, "all")])
    assert r.step(0.0, None, 0.0, 0.0) == ""          # 走り出す前は止めない
    assert r.step(1.0, 0.5, 0.0, 0.0) == "all"        # 入った瞬間から
    assert r.step(1.3, 0.5, 0.05, 0.0) == "all"
    assert r.step(1.35, 0.5, 0.1, 0.0) == ""          # 0.34s で終わる。円の中に居続けても繰り返さない
    assert r.step(2.0, 0.5, 1.0, 0.0) == ""           # 出た
    assert r.step(3.0, 0.5, 0.0, 0.0) == "all"        # 次の周で入り直したらもう 1 回
    assert r.items[0].count == 2
    assert "2 回" in r.lines()[0]
