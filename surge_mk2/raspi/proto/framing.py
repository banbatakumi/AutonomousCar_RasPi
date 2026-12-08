"""UART フレームの組み立てと抽出。

フレーム構造（docs/uart_protocol.md §3）::

    0xAA 0x55 | TYPE | SEQ | LEN | PAYLOAD (LEN bytes) | CRC16 (LE)
     0    1      2      3     4     5                    5+LEN

CRC 計算範囲は TYPE から PAYLOAD 末尾まで（LEN + 3 バイト）。

パケットの中身の定義は generated/packets.py（protocol.toml から生成）にあり、
このモジュールは中身を知らずにフレーミングだけを担当する。
"""

from __future__ import annotations

import binascii
import struct
from collections.abc import Iterator
from dataclasses import dataclass, field
from typing import NamedTuple

from .generated.packets import (
    BY_TYPE,
    CRC_CHECK_VALUE,
    EXPECTED_LEN,
    FRAME_OVERHEAD,
    HEADER_SIZE,
    MAX_PAYLOAD,
    SYNC,
)

__all__ = [
    "Frame",
    "FrameParser",
    "FrameEncoder",
    "RxStats",
    "crc16_ccitt",
    "build_frame",
]


# ── CRC-16/CCITT-FALSE ──────────────────────────────────────────────────
#
# binascii.crc_hqx は poly=0x1021 反転なしの CRC-CCITT を C 実装で計算する。
# init を 0xFFFF にすれば CRC-16/CCITT-FALSE（xorout=0x0000）と一致する。
# 旧テーブル引きループの約23倍高速（実測、20KB データ）。

def crc16_ccitt(data: bytes | bytearray | memoryview) -> int:
    """CRC-16/CCITT-FALSE。poly=0x1021 init=0xFFFF 反転なし xorout=0x0000。

    検査値: ``crc16_ccitt(b"123456789") == 0x29B1``
    """
    return binascii.crc_hqx(bytes(data), 0xFFFF)


# 実装ミスに即座に気づけるよう import 時に検証する。
# ここを間違えると通信が一切成立しないので、遅延させる意味がない。
assert crc16_ccitt(b"123456789") == CRC_CHECK_VALUE, "CRC 実装が仕様と一致しません"


#: 可変長パケット（LOG）の TYPE → ペイロードの最小長（固定部分のバイト数）。これより短いと
#: `decode()` が固定部分を読めない
_MIN_VARIABLE_LEN = {c.TYPE: struct.calcsize(c.FMT) for c in BY_TYPE.values() if c.LEN is None}


# ── 組み立て ────────────────────────────────────────────────────────────

def build_frame(pkt_type: int, seq: int, payload: bytes = b"") -> bytes:
    """1フレームを組み立てる。"""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload が長すぎます: {len(payload)} > {MAX_PAYLOAD}")
    body = bytes((pkt_type, seq & 0xFF, len(payload))) + payload
    crc = crc16_ccitt(body)
    return SYNC + body + bytes((crc & 0xFF, crc >> 8))


class FrameEncoder:
    """送信側。SEQ のローリングカウンタを持つ。

    SEQ は送信方向ごとに1本の通し番号で、受信側はこれの欠番でロスを検出する。
    """

    __slots__ = ("_seq",)

    def __init__(self, start_seq: int = 0) -> None:
        self._seq = start_seq & 0xFF

    @property
    def seq(self) -> int:
        """次に送る SEQ。"""
        return self._seq

    def encode(self, packet) -> bytes:
        """パケットの dataclass をフレームにする。"""
        return self.encode_raw(packet.TYPE, packet.encode())

    def encode_raw(self, pkt_type: int, payload: bytes = b"") -> bytes:
        frame = build_frame(pkt_type, self._seq, payload)
        self._seq = (self._seq + 1) & 0xFF
        return frame


# ── 抽出 ────────────────────────────────────────────────────────────────

class Frame(NamedTuple):
    """CRC 検証を通ったフレーム1個。"""

    type: int
    seq: int
    payload: bytes

    def decode(self):
        """対応する dataclass に変換する。未知の TYPE なら None。"""
        cls = BY_TYPE.get(self.type)
        return cls.decode(self.payload) if cls is not None else None


@dataclass(slots=True)
class RxStats:
    """受信側の統計。STM32 側の STATS パケットと並べて GUI に出す。

    片方向だけ増えるのか両方向なのかで原因の切り分けが変わるため、
    上り下りの両方を見られるようにしておくことに意味がある。
    """

    frame_ok: int = 0
    crc_error: int = 0
    len_error: int = 0
    unknown_type: int = 0  #: ヘッダの TYPE が定義に無い（TYPE の化け・ペイロード中の偽の SYNC・未対応の新パケット）
    wrong_direction: int = 0
    packet_loss: int = 0
    reordered: int = 0     #: SEQ が逆行した回数（古いファームは優先度キューによる追い越しで正常でも増えた。現行は送信直前に SEQ を振るので 0）
    duplicate: int = 0     #: 同一 SEQ の重複
    resync_bytes: int = 0  #: SYNC を探して読み飛ばしたバイト数

    def as_dict(self) -> dict[str, int]:
        return {f.name: getattr(self, f.name) for f in self.__dataclass_fields__.values()}


@dataclass(slots=True)
class FrameParser:
    """バイトストリームからフレームを切り出す。

    1バイトずつ read すると syscall が支配的になるため、呼び出し側は
    ``ser.read(max(1, ser.in_waiting))`` のように塊で読んで feed すること。

    :param expect_types: 受信を許可する TYPE 集合（方向規約の検査用）。
        None なら検査しない。
    """

    expect_types: frozenset[int] | None = None
    stats: RxStats = field(default_factory=RxStats)
    _buf: bytearray = field(default_factory=bytearray, repr=False)
    _last_seq: int | None = field(default=None, repr=False)

    def feed(self, data: bytes) -> list[Frame]:
        """受信バイト列を投入し、取り出せたフレームを返す。"""
        self._buf.extend(data)
        return list(self._extract_all())

    def reset(self) -> None:
        """バッファと SEQ 追跡をクリアする（再接続時に呼ぶ）。"""
        self._buf.clear()
        self._last_seq = None

    def reset_seq(self) -> None:
        """SEQ 追跡だけをクリアする。相手が再起動して SEQ が 0 から始まり直したときに呼ぶ
        （呼ばないと、その1回の飛びを最大127個のロスとして数える）。"""
        self._last_seq = None

    # ── 内部 ──

    def _extract_all(self) -> Iterator[Frame]:
        while True:
            frame = self._extract_one()
            if frame is _NEED_MORE:
                return
            if frame is not None:
                yield frame

    def _extract_one(self):
        """1フレーム分の処理を進める。

        戻り値: Frame / None（破棄したので続行）/ _NEED_MORE（データ待ち）
        """
        buf = self._buf

        idx = buf.find(SYNC)
        if idx < 0:
            # SYNC の1バイト目だけ来ている可能性があるので末尾1バイトは残す
            drop = max(0, len(buf) - 1)
            if drop:
                del buf[:drop]
                self.stats.resync_bytes += drop
            return _NEED_MORE
        if idx > 0:
            del buf[:idx]
            self.stats.resync_bytes += idx

        if len(buf) < HEADER_SIZE:
            return _NEED_MORE

        pkt_type, seq, plen = buf[2], buf[3], buf[4]

        # 未知の TYPE は LEN を信用せず、その場で SYNC を探し直す（STM32 側のパーサと同じ）。
        # LEN ぶん溜まるまで待つと、化けたヘッダ1つで最大 262 バイト（上りの流量で十数ms）ぶん
        # 後続のフレームの受け取りと受信時刻が遅れる。定義に無い新しいパケットが本当に来た場合は
        # その SEQ を見ないので packet_loss に1個ずつ数える（版数が違えばそもそも ARM を通さない）
        if pkt_type not in EXPECTED_LEN:
            self.stats.unknown_type += 1
            return self._discard_sync()
        expected = EXPECTED_LEN[pkt_type]
        # expected が None なのは可変長（LOG）のみ。固定部分に足りない長さも弾く
        if (plen != expected if expected is not None
                else plen < _MIN_VARIABLE_LEN[pkt_type]):
            self.stats.len_error += 1
            return self._discard_sync()

        total = FRAME_OVERHEAD + plen
        if len(buf) < total:
            # 型と LEN がたまたま正しい偽の SYNC（壊れたフレームの残り・ペイロード中の 0xAA 0x55）だと、
            # LEN ぶん溜まるまで後ろの本物のフレームが出てこない（TELEMETRY の LEN なら 109 バイトぶん。
            # 上りの流量で数ms〜十数ms、受け取りと受信時刻が遅れる）。待っている間に、後ろに CRC まで
            # 揃った別のフレームが見えたら、こちらは偽物とみなして捨てる。本物のフレームのペイロードの中に
            # 「型・LEN・CRC が全部合うフレーム」が丸ごと埋まっている確率は 2^-16 未満（CRC）なので、
            # 本物を捨てる側の誤りは実質起きない。待つ間に CRC を取り直すのは、新しいバイトが届いた時だけ
            if self._complete_frame_after(buf):
                # 待っていれば CRC で落ちたはずのフレーム。数え方も CRC エラーに揃える
                self.stats.crc_error += 1
                return self._discard_sync()
            return _NEED_MORE

        if crc16_ccitt(buf[2:HEADER_SIZE + plen]) != (buf[5 + plen] | buf[6 + plen] << 8):
            self.stats.crc_error += 1
            return self._discard_sync()

        payload = bytes(buf[HEADER_SIZE:HEADER_SIZE + plen])
        del buf[:total]

        # CRC が通った時点で SEQ は信用できる。
        #
        # 注意: 古い STM32 ファームは SEQ をキューへ積むときに振り、優先度の高いキュー（PONG >
        # TELEMETRY > LIDAR > CONFIG_ACK 等 > LOG）から先に送るので、後から積んだ PONG・TELEMETRY が
        # 先に届いた。SEQ が数個ぶん前後する（逆行する）のは古いファームでは正常で、reordered はその
        # 回数（エラーではない）。現行は送信直前に SEQ を振るので逆行しない（互換のため残す）。単純な (seq-last-1)&0xFF だと
        # 1つの逆行を「254個ロスした」と誤計上して数字が爆発する。
        # 前方への飛びだけをロスとみなし、逆行は reordered として別に数える。
        if self._last_seq is not None:
            delta = (seq - self._last_seq) & 0xFF
            if delta == 0:
                self.stats.duplicate += 1
            elif delta < 128:                       # 前方（=進んだ）: 飛んだ分がロス
                self.stats.packet_loss += delta - 1
                self._last_seq = seq
            else:                                   # 後方（=逆行）: 並べ替え。基準は進めない
                # 直前に「飛んだ」と数えた分が遅れて届いたので、そのロス計上を相殺する。
                # ±数個の追い越しならこれで loss が実ロスだけを表す。
                self.stats.reordered += 1
                if self.stats.packet_loss > 0:
                    self.stats.packet_loss -= 1
        else:
            self._last_seq = seq

        if self.expect_types is not None and pkt_type not in self.expect_types:
            self.stats.wrong_direction += 1
            return None

        self.stats.frame_ok += 1
        return Frame(pkt_type, seq, payload)

    @staticmethod
    def _complete_frame_after(buf: bytearray) -> bool:
        """`buf` の先頭（SYNC）より後ろに、CRC まで揃った正しいフレームが始まっているか。"""
        j = buf.find(SYNC, len(SYNC))
        while j >= 0:
            if len(buf) - j < HEADER_SIZE:
                return False
            pkt_type, plen = buf[j + 2], buf[j + 4]
            end = j + FRAME_OVERHEAD + plen
            if pkt_type in EXPECTED_LEN and len(buf) >= end:
                expected = EXPECTED_LEN[pkt_type]
                ok_len = (plen == expected if expected is not None
                          else plen >= _MIN_VARIABLE_LEN[pkt_type])
            else:
                ok_len = False
            if ok_len:
                crc = buf[end - 2] | buf[end - 1] << 8
                if crc16_ccitt(buf[j + 2:j + HEADER_SIZE + plen]) == crc:
                    return True
            j = buf.find(SYNC, j + 1)
        return False

    def _discard_sync(self):
        """壊れたフレームの SYNC を捨てる。

        2バイトだけ捨てるのがポイント。フレーム全体を読み飛ばすと、
        壊れた LEN を信用したことになり、その中に埋もれた本物の SYNC を見逃す。
        """
        del self._buf[:len(SYNC)]
        return None


class _NeedMore:
    __slots__ = ()

    def __repr__(self) -> str:  # pragma: no cover
        return "<NEED_MORE>"


_NEED_MORE = _NeedMore()
