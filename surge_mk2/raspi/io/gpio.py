"""GPIO — E-Stop ハートビート（第1安全層）と状態表示。

配線は `docs/system_overview.md` §2 / §8.1。

| ピン | 用途 |
|---|---|
| GPIO6 | **E-Stop ハートビート** 100Hz 矩形波 → STM32 PB12 |
| GPIO19 | LED 緑 |
| GPIO13 | LED 赤 |
| GPIO18 | 圧電ブザー |

## ハートビートの考え方

単純なアクティブ Low の E-Stop は**フェイルセーフにならない**。断線するとプルアップで
High（正常）に戻ってしまうため。矩形波を出し続け、STM32 が「エッジが 50ms 途切れたら
即ブレーキ」とすることで、**Pi のフリーズ・電源断・断線・プロセスクラッシュを
1本の線で同時に検出**できる。

### だからこそ、ハードウェア PWM を使ってはいけない

ハードウェア PWM に矩形波を任せると、**Python プロセスが死んでも波形が出続ける**。
STM32 は「Pi は生きている」と誤認し、安全機構が丸ごと無効になる。
波形を出すのは必ずプロセス自身の仕事にする。プロセスが止まれば波形も止まる。
（プロセスが死ねばトグルする者がいなくなり、ピンがどの電位で止まってもエッジが消える。
STM32 が見ているのは電位ではなくエッジ。）

### スレッドが生きているだけでは不十分 — `kick()`

専用スレッドで叩くだけだと、**メインループが固まってもスレッドが元気に波形を出し続ける**。
それでは「Pi のフリーズ」を検出できない。そこでメインループが毎周 `kick()` を呼び、
`kick_timeout_s` 途切れたら**ハートビート側が意図的に波形を止める**。

    メインループ停止 → kick 途絶 (既定 100ms) → 波形停止 → STM32 が 50ms で E-Stop
    合計およそ 150ms で駆動が切れる。

### 実機で使うのは C 版（`heartbeat_native`）。このクラスは戻り先

STM32 は 5ms ごとのトグルが **50ms** 来ないとラッチする。2026-12-11 の大会の試走で、止まっている
車が何度も E-Stop に入った（`surge_20261211_070411`。io_node の起動からの遅れの最大 140ms）。
Pi 5 で切り分けると、**CPU の取り合いでは遅れず**（nice -5〜+5 の空回り 8 本＋プロセスの起動の嵐で
最大 5.6ms）、**メインスレッドが GIL を握る重い処理（GC 176ms・JSON 化 160ms）の間はそのまま
止まった**。Python のスレッドは GIL を取らないと進めないので、SCHED_FIFO にしても変わらない
（176.6ms → 173.1ms）。そこで io_node は GIL に縛られない C のスレッド
（`raspi/io/heartbeat_native.py`）を使い、ビルドできない・GPIO を開けないときだけこのクラスに戻る。

### スレッドは実時間クラス（SCHED_FIFO）で回す

C 版もこのクラスも、ハートビートのスレッド**だけ**を SCHED_FIFO にする（GIL の待ちは消せないが、
CPU が混んだときの起床の遅れは消せる。nice は「取り分」を決めるだけで、起床の遅れの上限は決めない）。

- プロセス全体（systemd の `CPUSchedulingPolicy`）にはしない。メインループや ZeroMQ の
  スレッドが空回りしたとき、他のノードを止めてしまうため。このスレッドは 5ms ごとに
  眠るので、実時間クラスでも CPU は取らない
- 権限は systemd の `LimitRTPRIO`（`install_services.sh`）。`CAP_SYS_NICE` より狭い
- 実時間にできなくても**波形は出し続ける**（`rt=False` と理由を診断に出す）。止めると
  それ自体が E-Stop になる
- GIL は残る。起きたスレッドは GIL を待つが、持ち主は `sys.getswitchinterval()`（5ms）で
  手放すので、待ちは数 ms に収まる

### 間隔の実測（`HeartbeatStats`）

`max_gap_ns`・`gaps_over_warn`・`gaps_over_estop` は**実際に書いたエッジとエッジの間隔**。
STM32 が見ているのと同じ量なので、`gaps_over_estop`（50ms 以上）が増えた時刻が
「Pi 側の遅れで E-Stop になりえた時刻」。予定からの遅れ（`max_late_ns`）だけでは、
遅れの最大しか分からず 50ms を超えた回数が見えなかった。

### オープンドレインについて

仕様は「オープンドレイン推奨」だが、**既定はプッシュプル**にしている。
Pi も STM32 も 3.3V で電位差が無く、プッシュプルで電気的に問題が無いこと、
gpiozero がオープンドレインを直接サポートしておらず、入出力を切り替えて模擬すると
1秒あたり 200回の切り替えでジッタが増えるため。Pi が電源断になれば
ピンはハイインピーダンスになり、STM32 側プルアップが High を保つので
フェイルセーフ性は失われない。
"""

from __future__ import annotations

import os
import sys
import threading
import time
from dataclasses import dataclass, field

from ..core.cleanup import note_cleanup_failure, quiet_close

__all__ = [
    "PIN_HEARTBEAT", "PIN_LED_GREEN", "PIN_LED_RED", "PIN_BUZZER",
    "FakePin", "GpiozeroPin", "open_output",
    "Heartbeat", "HeartbeatStats", "Indication", "StatusIndicator",
    "MELODY_BOOT", "MELODY_GUI_CONNECT",
    "GpiozeroTone", "open_tone", "Buzzer",
]

PIN_HEARTBEAT = 6
PIN_LED_GREEN = 19
PIN_LED_RED = 13
PIN_BUZZER = 18

HEARTBEAT_HZ = 100
#: メインループの `kick()` がこれだけ途切れたら波形を止める
KICK_TIMEOUT_S = 0.1
#: ハートビートのスレッドの SCHED_FIFO の優先度（1〜99）。カーネルの割り込みスレッド（50）と
#: 同じ。systemd の `LimitRTPRIO`（`install_services.sh`）をこれ以上にしておくこと
HB_RT_PRIORITY = 50
#: エッジの間隔の注意の線 [ms]（周期 5ms の 4 倍。ここを超え始めたら余裕が減っている）
HB_GAP_WARN_MS = 20
#: エッジの間隔がこれ以上だと STM32 が E-Stop をラッチする [ms]（`uart_protocol.md` §9、
#: ファームの `HEARTBEAT_TIMEOUT_US`）
HB_GAP_ESTOP_MS = 50


# ── ピン ────────────────────────────────────────────────────────────────

class FakePin:
    """ハードウェアのない環境（Mac・テスト）用。遷移を記録するだけ。"""

    __slots__ = ("level", "writes", "closed", "name")

    def __init__(self, name: str = "fake") -> None:
        self.name = name
        self.level = False
        self.writes = 0
        self.closed = False

    def write(self, value: bool) -> None:
        self.level = bool(value)
        self.writes += 1

    def close(self) -> None:
        self.closed = True


class GpiozeroPin:
    """gpiozero の DigitalOutputDevice をこのモジュールの形に合わせる薄い層。"""

    __slots__ = ("_dev", "name")

    def __init__(self, gpio: int, initial: bool = False) -> None:
        from gpiozero import DigitalOutputDevice
        self.name = f"GPIO{gpio}"
        self._dev = DigitalOutputDevice(gpio, initial_value=initial)

    def write(self, value: bool) -> None:
        # on()/off() より value 代入のほうが呼び出しが浅く、100Hz でのばらつきが小さい
        self._dev.value = 1 if value else 0

    def close(self) -> None:
        with quiet_close(f"gpiozero DigitalOutputDevice ({self.name})"):
            self._dev.close()


def open_output(gpio: int, initial: bool = False):
    """出力ピンを開く。GPIO が使えなければ `None` を返す（例外にしない）。

    Mac や権限の無い環境でも io_node が起動できるようにするため。
    **黙って落とすのではなく、呼び出し側が警告を出して記録すること。**
    """
    try:
        return GpiozeroPin(gpio, initial)
    except Exception as e:
        # 呼び出し側が警告を出す約束（下の docstring）。理由は記録だけ残す
        note_cleanup_failure(f"GPIO{gpio} を開く", e)
        return None


# ── メロディ再生（起動音・GUI 接続音） ────────────────────────────────
#
# GPIO18 はパッシブ圧電ブザーで、周波数を変えて音程を出せる（`robotcar` の
# 実装と同じ配線）。STM32 の起動音（C5→E5→G5 の上昇アルペジオ）と被らない
# よう、Pi 側は音形をはっきり変えてある。

#: 1音 = (音名, 音の長さ[ms], 次の音までの無音[ms])
Note = tuple[str, int, int]

#: 起動音。STM32 側（上昇）と対になる**下降**アルペジオにして、
#: 「どちらが鳴ったか」を音の向きだけで聞き分けられるようにしてある
MELODY_BOOT: tuple[Note, ...] = (
    ("G5", 100, 20),
    ("E5", 100, 20),
    ("C5", 200, 0),
)

#: GUI 接続音。起動音とも STM32 とも別の音形（高い2音）にしてある
MELODY_GUI_CONNECT: tuple[Note, ...] = (
    ("A5", 90, 30),
    ("C6", 220, 0),
)


class GpiozeroTone:
    """gpiozero の `TonalBuzzer` をこのモジュールの形に合わせる薄い層。

    `TonalBuzzer` の既定は `mid_tone=A4, octaves=1`＝**A3〜A5（220〜880Hz）まで
    しか鳴らせない**。`MELODY_GUI_CONNECT` の C6（約1047Hz）がこれを超えて
    `ValueError` になったため、`octaves=2`（A2〜A6）に広げてある。
    """

    __slots__ = ("_dev",)

    def __init__(self, gpio: int) -> None:
        from gpiozero import TonalBuzzer
        self._dev = TonalBuzzer(gpio, octaves=2)

    def play(self, tone) -> None:
        try:
            self._dev.play(tone)
        except ValueError as e:
            # 原因を追えるように、音名・周波数・このデバイスの範囲を載せて投げ直す（2026-10 に実機で一度出たが、
            # 同じ gpiozero 2.0.1 でも手元では再現しなかった）
            from gpiozero.tones import Tone
            try:
                hz = f"{Tone(tone).frequency:.1f}Hz"
            except Exception:                         # noqa: BLE001
                hz = "?"
            raise ValueError(f"{e}: tone={tone!r}（{hz}）、範囲 {self._dev.min_tone!r}〜{self._dev.max_tone!r}"
                             f"（{self._dev.min_tone.frequency:.1f}〜{self._dev.max_tone.frequency:.1f}Hz）") from e

    def stop(self) -> None:
        self._dev.stop()

    def close(self) -> None:
        with quiet_close("gpiozero TonalBuzzer"):
            self._dev.close()


def open_tone(gpio: int = PIN_BUZZER):
    """トーン出力（周波数可変）を開く。開けなければ `None`（メロディ無しで動き続ける）。"""
    try:
        return GpiozeroTone(gpio)
    except Exception as e:
        # Mac など無い環境では正常。実機で出たら故障・権限の手がかり（黙らない）
        print(f"[warn] ブザー（GPIO のトーン出力）を開けない（無しで続行）: {type(e).__name__}: {e}", file=sys.stderr, flush=True)
        return None


class Buzzer:
    """ブザー1個を、`StatusIndicator` の単発ビープとメロディ再生の両方から使い回す。

    ハードウェアは GPIO18 に1個しか無く、E-Stop/FAULT の単発ビープ
    （`StatusIndicator` が `write(bool)` で叩く）と起動音・GUI接続音の
    メロディ（`play()`）が同じデバイスを取り合う。両方が同時に鳴ることは
    まず無いが、鳴れば安全側（単発ビープ）を優先してメロディを打ち切る。

    `write()` は `StatusIndicator.update()` から**毎フレーム**呼ばれる
    （状態が変わっていなくても）。呼ばれるたびに `_dev` を叩くと、
    再生中のメロディのスレッドと数十〜100Hz で衝突して音が壊れるため、
    **状態が実際に変化した時だけ**叩く。
    """

    #: 単発ビープの音程（E-Stop/FAULT 用）
    BEEP_TONE = "A4"
    #: 起動直後、初めてこのブザーを鳴らす前に置く無音時間 [s]。
    #: GPIO18 は STM32 と共有の1本線で、電源投入直後はまだ落ち着いていないことがあり、
    #: 一番最初の発音にパチパチとしたノイズが乗ることがある（実機で確認）。
    #: 1回だけ待てば以降は安定して鳴るので、初回だけ短く待つ
    SETTLE_S = 0.15

    def __init__(self, tone_dev) -> None:
        self._dev = tone_dev
        self._beep_on = False
        self._gen = 0
        self._primed = False
        #: 一度知らせたブザーの失敗（同じものを毎回ログに出さない）
        self._reported: set[str] = set()

    def _safe(self, what: str, fn, *args) -> bool:
        """ブザーを叩く。**失敗しても例外を外へ出さない**（鳴らないだけにする）。

        `write()` は io_node のメインループから同期で呼ばれるので、ここで例外が出ると io_node ごと落ちて
        ハートビートが止まり、E-Stop がラッチする。メロディのスレッドでも、例外で途中終了すると鳴りっぱなしに
        なりうる。音が出ないことは走行の安全に関係しないので、ログに一度だけ残して続ける。
        """
        try:
            fn(*args)
            return True
        except Exception as e:                        # noqa: BLE001
            msg = f"{what}: {type(e).__name__}: {e}"
            if msg not in self._reported:
                self._reported.add(msg)
                print(f"!! ブザーを鳴らせない（{msg}）。音を出さずに続ける", file=sys.stderr, flush=True)
            return False

    def _prime(self) -> None:
        if not self._primed:
            self._primed = True
            time.sleep(self.SETTLE_S)

    # ── StatusIndicator 互換（固定音の on/off） ──

    def write(self, value: bool) -> None:
        if value == self._beep_on:
            return
        self._beep_on = value
        self._gen += 1               # 鳴らす方を優先し、再生中のメロディを打ち切る
        if value:
            # **ここでは `_prime()` を呼ばない。** メインループのスレッドから
            # 同期で呼ばれるため、初回待ちで `write()` を塞ぐと COMMAND 送信が
            # 遅れる。通常は起動音（別スレッド）が先に済ませているので実害は無い
            self._safe(f"単発ビープ {self.BEEP_TONE}", self._dev.play, self.BEEP_TONE)
        else:
            self._safe("停止", self._dev.stop)

    # ── メロディ ──

    def play(self, melody) -> None:
        """メロディを非同期に鳴らす。再生中に別の要求が来たら、その場で乗り換える。"""
        self._gen += 1
        gen = self._gen
        threading.Thread(target=self._run, args=(melody, gen), daemon=True).start()

    def _run(self, melody, gen: int) -> None:
        self._prime()
        try:
            for name, dur_ms, gap_ms in melody:
                if gen != self._gen:
                    return
                if not self._safe(f"メロディの音 {name}", self._dev.play, name):
                    continue                   # 鳴らせない音は飛ばす（長さぶん待たない）
                time.sleep(dur_ms / 1000)
                if gen != self._gen:
                    return
                self._safe("停止", self._dev.stop)
                if gap_ms:
                    time.sleep(gap_ms / 1000)
        finally:
            # `self._dev.play()` が万一例外を送出した場合に鳴らしっぱなしに
            # しない。**世代が古くなっていれば触らない**（write()が単発ビープを
            # 再生中に、打ち切られたはずのこのスレッドが後から止めてしまうのを防ぐ）
            if gen == self._gen:
                self._safe("停止", self._dev.stop)

    def close(self) -> None:
        with quiet_close("gpiozero PWMOutputDevice（ブザー）"):
            self._dev.close()


# ── ハートビート ────────────────────────────────────────────────────────

@dataclass(slots=True)
class HeartbeatStats:
    """波形の実測。**Python でこれを回してよいかを判断する材料。**

    `observe_late()` は専属スレッド（`Heartbeat._step`、100Hz）から、`as_dict()` は
    `io_node._log_linkstats`（1Hz）から別スレッドで呼ばれる。`late_hist` への
    書き込みと `as_dict()` の反復が競合すると、新規バケットキー追加中に
    `dict(self.late_hist)` が走って `RuntimeError: dictionary changed size during
    iteration` で落ちうる。`raspi/core/cleanup.py` の ★C7 と同じロックパターンで守る。
    """

    edges: int = 0                 #: 実際に出したエッジ数
    skipped: int = 0               #: kick 途絶で止めた回数
    stalls: int = 0                #: 止め始めた回数（連続した停止は1と数える）
    max_late_ns: int = 0           #: 予定時刻からの最大遅れ
    late_hist: dict[str, int] = field(default_factory=dict)   #: 遅れの分布
    max_gap_ns: int = 0            #: 実際に書いたエッジ間の最大間隔（STM32 が見る量）
    gaps_over_warn: int = 0        #: エッジ間隔が `HB_GAP_WARN_MS` 以上だった回数
    gaps_over_estop: int = 0       #: エッジ間隔が `HB_GAP_ESTOP_MS` 以上だった回数（E-Stop になりうる）
    _lock: threading.Lock = field(default_factory=threading.Lock,
                                   repr=False, compare=False)

    def observe_gap(self, gap_ns: int) -> None:
        """エッジを書いた直後に、前のエッジからの間隔を数える（専属スレッドから）。

        int の代入・加算だけなので `as_dict()` との競合で壊れない（ロック不要）。"""
        if gap_ns > self.max_gap_ns:
            self.max_gap_ns = gap_ns
        if gap_ns >= HB_GAP_WARN_MS * 1_000_000:
            self.gaps_over_warn += 1
            if gap_ns >= HB_GAP_ESTOP_MS * 1_000_000:
                self.gaps_over_estop += 1

    def observe_late(self, late_ns: int) -> None:
        with self._lock:
            if late_ns > self.max_late_ns:
                self.max_late_ns = late_ns
            ms = late_ns / 1e6
            b = ("<1ms" if ms < 1 else "<2ms" if ms < 2 else "<5ms" if ms < 5
                 else "<10ms" if ms < 10 else "<50ms" if ms < 50 else ">=50ms")
            self.late_hist[b] = self.late_hist.get(b, 0) + 1

    def as_dict(self) -> dict:
        with self._lock:
            return {"edges": self.edges, "skipped": self.skipped, "stalls": self.stalls,
                    "max_late_ms": round(self.max_late_ns / 1e6, 2),
                    "late_hist": dict(self.late_hist),
                    "max_gap_ms": round(self.max_gap_ns / 1e6, 2),
                    f"gaps_over_{HB_GAP_WARN_MS}ms": self.gaps_over_warn,
                    f"gaps_over_{HB_GAP_ESTOP_MS}ms": self.gaps_over_estop}


class Heartbeat:
    """GPIO6 に矩形波を出し続ける。専用スレッド。

    :param pin: `write(bool)` / `close()` を持つ出力ピン
    :param hz: 矩形波の周波数（既定 100Hz = 5ms ごとにトグル）
    :param kick_timeout_s: `kick()` がこれだけ途切れたら波形を止める。
        `None` なら kick を要求しない（波形確認用）
    :param rt_priority: スレッドの SCHED_FIFO の優先度。`None` なら普通のスレッドのまま
        （モジュールの docstring「スレッドは実時間クラスで回す」）
    :param clock, sleep: テストから差し替えるため

    スレッドを使うのは、シリアル I/O でメインループが数十 ms 止まっても
    波形を絶やさないため。ただし止まったメインループを生きていると誤認しないよう、
    `kick()` を安否確認に使う。
    """

    def __init__(self, pin, *, hz: int = HEARTBEAT_HZ,
                 kick_timeout_s: float | None = KICK_TIMEOUT_S,
                 rt_priority: int | None = HB_RT_PRIORITY,
                 clock=time.monotonic, sleep=time.sleep) -> None:
        self._pin = pin
        self.hz = hz
        self.kick_timeout_s = kick_timeout_s
        self.rt_priority = rt_priority
        self._clock = clock
        self._sleep = sleep
        self._half = 1.0 / (2 * hz)          # トグル間隔 [s]
        self.stats = HeartbeatStats()
        #: スレッドを SCHED_FIFO にできたか（`None` = まだ試していない／`rt_priority=None`）
        self.rt: bool | None = None
        #: できなかった理由（GUI・ログへ）
        self.rt_error = ""
        #: スレッドが立ち上がって `rt` が決まったら立つ（ログに出す側が待つ）
        self.rt_ready = threading.Event()

        self._level = False
        self._running = False
        self._stalled = False
        self._last_kick = 0.0
        self._next_t = 0.0
        self._last_edge_t: float | None = None
        self._thread: threading.Thread | None = None

    # ── 安否確認 ──

    def kick(self) -> None:
        """メインループが生きていることを知らせる。**毎周呼ぶこと。**"""
        self._last_kick = self._clock()

    @property
    def alive(self) -> bool:
        """今この瞬間、波形が出ているか。スレッドが例外で死んでいれば出ていない。"""
        return (self._running and not self._stalled
                and (self._thread is None or self._thread.is_alive()))

    # ── 1回分の処理（テストから直接叩ける） ──

    def _step(self) -> None:
        now = self._clock()
        late = now - self._next_t
        if late > 0:
            self.stats.observe_late(int(late * 1e9))
        # 大きく遅れたら取り戻そうとせず基準を今に置き直す
        # （溜まった遅れを一気に吐き出しても STM32 から見て意味がない）
        self._next_t = now + self._half if late > self._half * 4 else self._next_t + self._half

        if self.kick_timeout_s is not None and now - self._last_kick > self.kick_timeout_s:
            # メインループが固まっている。**意図的に波形を止める**
            if not self._stalled:
                self._stalled = True
                self.stats.stalls += 1
            self.stats.skipped += 1
            return

        self._stalled = False
        self._level = not self._level
        self._pin.write(self._level)
        self.stats.edges += 1
        # 書いた直後の時刻で間隔を測る（書き込み自体の遅れも STM32 からは間隔に見える）
        t = self._clock()
        if self._last_edge_t is not None:
            self.stats.observe_gap(int((t - self._last_edge_t) * 1e9))
        self._last_edge_t = t

    def _set_realtime(self) -> None:
        """呼んだスレッド（ハートビートのスレッド）だけを SCHED_FIFO にする。失敗しても続ける。

        Linux では `sched_setscheduler` に**スレッド ID** を渡すとそのスレッドだけが変わる
        （プロセス全体ではない）。"""
        if self.rt_priority is None:
            return
        try:
            os.sched_setscheduler(threading.get_native_id(), os.SCHED_FIFO,
                                  os.sched_param(self.rt_priority))
        except AttributeError:
            self.rt, self.rt_error = False, "この OS には SCHED_FIFO が無い"
        except OSError as e:
            self.rt, self.rt_error = False, (
                f"SCHED_FIFO にできない（{e.strerror or e}）。surge-io の LimitRTPRIO を確認"
                "（install_services.sh）")
        else:
            self.rt, self.rt_error = True, ""

    def _loop(self) -> None:
        try:
            self._set_realtime()
        finally:
            self.rt_ready.set()
        while self._running:
            d = self._next_t - self._clock()
            if d > 0:
                self._sleep(d)
            if not self._running:
                break
            self._step()

    # ── 開始・停止 ──

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._stalled = False
        self._last_edge_t = None
        self.rt_ready.clear()
        self._last_kick = self._clock()
        self._next_t = self._clock() + self._half
        self._thread = threading.Thread(target=self._loop, name="heartbeat", daemon=True)
        self._thread.start()

    def stop(self, join_timeout: float = 1.0) -> None:
        """波形を止める。**これは E-Stop を発動させる操作**（正常終了時もそうする）。"""
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=join_timeout)
            self._thread = None
        # ここで失敗しても**車両は既に安全側**（波形が止まった時点で STM32 が
        # 50ms 後に E-Stop をラッチする）。閉じ損ねを理由に終了を止めない
        with quiet_close(f"ハートビートのピン GPIO{PIN_HEARTBEAT}"):
            self._pin.write(False)
            self._pin.close()

    def __enter__(self) -> "Heartbeat":
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.stop()


# ── 状態表示 ────────────────────────────────────────────────────────────

@dataclass(slots=True)
class Indication:
    """LED に出す状態。**何を優先して見せるかの判断をここに集約する。**"""

    health: str = "INIT"          #: INIT / OK / DEGRADED / FAULT
    armed: bool = False           #: 車輪が動きうるか
    estop: bool = False           #: E-Stop ラッチ中（車両のボタン2で解除）
    power_locked: bool = False    #: 駆動電源ラッチ中（電源を入れ直す）
    warning: bool = False         #: 低電圧など。走行は継続できる

    @property
    def latched(self) -> bool:
        """人間が車両を物理的に触らないと戻らない状態か。"""
        return self.estop or self.power_locked


class StatusIndicator:
    """LED 2個で「生存と可動性」「異常の重さ」を示す。

    **配線は実機で確認済み**: GPIO19=緑 / GPIO13=赤、アクティブ High。

    ## 緑 — 生存と可動性

    | 緑 | 意味 |
    |---|---|
    | 消灯 | **Pi が動いていない**（電源断・フリーズ・未起動） |
    | 速い点滅 4Hz | 起動中・通信待ち（INIT） |
    | 短い明滅 1Hz | 正常・**DISARM**（動かない） |
    | 点灯 | **ARMED — 車輪が動きうる** |

    **「点いている」ことより「変化し続けている」ことに意味がある。**
    明滅そのものがソフトウェアが生きている証拠で、固まれば LED も固まる。
    車両のそばに手を伸ばすとき最初に知りたいのは「動きうるか」なので、
    ARMED だけを点灯しっぱなしにして最も目立たせる。

    ## 赤 — 異常の重さ（＝人間が何をすべきか）

    | 赤 | 意味 | すべきこと |
    |---|---|---|
    | 消灯 | 異常なし | — |
    | ゆっくり点滅 1Hz | 警告（低電圧・DEGRADED） | 覚えておく。走行は継続可 |
    | 速い点滅 4Hz | FAULT（リンク断） | 見に行く。自動復帰しうる |
    | 点灯 | **ラッチ**（E-Stop / 駆動電源） | **車両を触りに行く** |

    「異常」で一括りにせず、**要求される行動**で段階を分けている。
    ラッチ系だけが「今すぐ車両まで歩く」必要があるので、点灯しっぱなしで最も強く出す。

    ピンが開けなかったものは黙って無視する（表示が出ないだけで走行に影響しない）。
    """

    BEEP_S = 0.2
    ESTOP_BEEP_S = 0.6
    ALIVE_FLASH_S = 0.12          #: DISARM 時に緑を光らせる長さ（1秒周期の中で）

    def __init__(self, green=None, red=None, buzzer=None,
                 *, clock=time.monotonic) -> None:
        self.green, self.red, self.buzzer = green, red, buzzer
        self._clock = clock
        self._prev: Indication | None = None
        self._beep_until = 0.0
        #: ピンごとの直前に書いた値。`update()` はメインループの毎周（毎秒数百回）呼ばれるので、
        #: 変わったときだけ書く（gpiozero の書き込みは1回ごとにシステムコールになる）
        self._written: dict[int, bool] = {}

    def update(self, ind: Indication) -> None:
        now = self._clock()
        self._maybe_beep(ind, now)
        self._prev = ind

        self._set(self.green, self._green_on(ind, now))
        self._set(self.red, self._red_on(ind, now))
        self._set(self.buzzer, now < self._beep_until)

    # ── 各色の判断 ──

    def _green_on(self, ind: Indication, now: float) -> bool:
        if ind.armed:
            return True                                  # 動きうる → 点灯
        if ind.health == "INIT":
            return int(now * 8) % 2 == 0                 # 4Hz 起動中
        return (now % 1.0) < self.ALIVE_FLASH_S          # 1Hz の短い明滅＝生存

    def _red_on(self, ind: Indication, now: float) -> bool:
        if ind.latched:
            return True                                  # 人間が触るまで戻らない
        if ind.health == "FAULT":
            return int(now * 8) % 2 == 0                 # 4Hz
        if ind.warning or ind.health == "DEGRADED":
            return int(now * 2) % 2 == 0                 # 1Hz
        return False

    def _maybe_beep(self, ind: Indication, now: float) -> None:
        """**状態が悪化した瞬間だけ**鳴らす。鳴りっぱなしにはしない。"""
        p = self._prev
        if p is None:
            return
        if ind.estop and not p.estop:
            self._beep_until = now + self.ESTOP_BEEP_S
        elif ind.power_locked and not p.power_locked:
            self._beep_until = now + self.ESTOP_BEEP_S
        elif ind.health == "FAULT" and p.health != "FAULT":
            self._beep_until = now + self.BEEP_S

    def _set(self, pin, value: bool) -> None:
        if pin is not None and self._written.get(id(pin)) != value:
            self._written[id(pin)] = value
            pin.write(value)

    def close(self) -> None:
        for pin in (self.green, self.red, self.buzzer):
            if pin is not None:
                # `Buzzer` は `name` を持たない（GPIO ピンの薄いラッパーではなく
                # トーンデバイスのラッパーのため）。`AttributeError` で以降の
                # 後始末（`.sfl` close・`link.close()` 等）が飛ぶのを防ぐ
                name = getattr(pin, "name", type(pin).__name__)
                with quiet_close(f"表示灯のピン {name}"):
                    pin.write(False)
                    pin.close()
