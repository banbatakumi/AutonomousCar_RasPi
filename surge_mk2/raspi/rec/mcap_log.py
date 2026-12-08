"""MCAP 書き出し（`docs/system_overview.md` §11）。

**`.sfl` が一次記録、MCAP は「読ませるための形」**という役割分担にしてある。

- `.sfl` … UART を流れた生バイトそのもの。CRC エラーや SEQ 逆行といった
  「異常の証拠」が残る。io_node の実時間ループが stdlib だけで書ける
- `.mcap` … 解釈済みのトピック。**Foxglove Studio でそのまま開ける。**
  外部ライブラリ（`mcap`）に依存するが、書くのは logger_node と
  オフラインのエクスポータだけなので、io_node の実時間パスは汚れない

## ワイヤ形式は JSON + jsonschema にする

内部バスは msgpack だが、**MCAP の中身は JSON にする。** Foxglove Studio が
MCAP で読めるのは protobuf / ros / flatbuffer / **json** であって、msgpack は
入っていない。せっかく MCAP にしても開けなければ意味がない。

スキーマは `msgspec.json.schema()` が msgspec 型から自動生成する。
**メッセージ型を足したときにスキーマを書き忘れる余地を無くす**ため、
手書きしない（Foxglove 用の可視化トピックだけは例外で、下に手書きしてある）。

## 書いたものは1秒ごとにファイルへ出す

`mcap.writer.Writer` は chunk（既定 1MiB・圧縮前）が溜まるまでメッセージをメモリに持つ。
画像を記録しない・流量の低い記録では1MiBに数十秒〜分かかり、その間に電源断や SIGKILL が
来ると丸ごと消えていた。`flush_interval_s`（既定 1秒）ごとに chunk を閉じて OS へ渡す
（chunk は小さくなるが、オフライン変換のように速く書く場合は先に 1MiB に達するので変わらない）。
OS へ渡すだけなのでプロセスが落ちても残るが、電源断に備えるには `fsync_interval_s` も要る
（SD では fsync が数十〜数百 ms 止まりうるので既定は切。呼び出し側が選ぶ）。

## 時刻は UNIX epoch に直して書く

バス上の時刻は `CLOCK_MONOTONIC`（Pi の起動からの経過）なので、そのまま
`log_time` に入れると Foxglove が「1970年1月4日」と表示する。記録開始時点で
`CLOCK_MONOTONIC` と `CLOCK_REALTIME` を1組取っておき、その差で epoch に直す。

**メッセージの中身（`t_capture` / `t_pub`）は単調時刻のまま触らない。**
換算するのは MCAP のヘッダ側の時刻だけ。こうしておけば `.sfl` と突き合わせられる。
変換に使った1組は MCAP のメタデータ `surge` に残してあるので、後から逆算できる。

`log_time` は観測の時刻（`t_capture`、無ければ `t_pub`）。`publish_time` は、ライブ記録
（`publish_at_write=True`・`logger_node`）では Pi がそのメッセージを受け取って書いた時刻で、
差が受信までの遅れになる。オフライン変換（`sfl2mcap` 等）は受信時刻を持たないので `log_time` と同じ。

## Foxglove 用の可視化トピック

生トピック（`/scan` など）は数値の記録としては完全だが、Foxglove の 3D パネルは
`foxglove.*` のスキーマ名しか解釈しない。そこで**同じデータを別トピックにも書く**。

- `/viz/scan` … `foxglove.PointCloud`。**無効点（`dist=0`）は落とす。**
  0 を残すと原点に壁があるように描かれる（`msgs.convert` の ScanAssembler と同じ理由）。
  点は **base_link（後輪車軸中心）の座標**で、LiDAR の取付位置（`config/vehicle.toml` の
  `[sensors.lidar]` x・y・yaw）を足してある。`Scan` は LiDAR を中心にした距離なので、足さないと
  地図・軌跡との重ね描きが取付位置ぶん（実機は前へ 7cm）ずれる
- `/viz/image/front` … `foxglove.CompressedImage`（JPEG）

ステレオ関連は、`logger_node` が `/image/front`・`/image/left` の参照と `/scan/stereo` の生データを記録する。
`stereo/depth` の深度JPEGは生トピックには書かず、`/viz/image/depth`（`foxglove.CompressedImage`）にだけ書く。
"""

from __future__ import annotations

import base64
import math
import os
import sys
import time
from pathlib import Path
from typing import Any

import msgspec
import numpy as np

__all__ = [
    "McapLog",
    "json_schema",
    "default_mcap_path",
    "HAS_MCAP",
    "VIZ_SCAN_TOPIC",
    "VIZ_IMAGE_PREFIX",
    "LIDAR_FRAME_ID",
]

try:
    from mcap.writer import CompressionType, Writer
except ImportError:                         # pragma: no cover - 環境依存
    HAS_MCAP = False
else:
    HAS_MCAP = True

#: 可視化トピック。生トピックと名前が衝突しないよう `/viz/` にまとめる
VIZ_SCAN_TOPIC = "/viz/scan"
VIZ_IMAGE_PREFIX = "/viz/image/"

#: 点群を置く座標系の名前。**車両座標**（base_link＝後輪車軸中心。x=前・y=左・反時計回りが正）。
#: LiDAR の中心とは取付位置ぶん違うので、`pointcloud_from_scan` が `mount` を足してから置く
#: （lidar フレームと静的 tf を出す形にしなかったのは、Foxglove が tf の届く前の時刻へ
#: シークしたときに点群が描けなくなるのと、`slam_replay` の `pose` を使う置き方と1つにするため）
LIDAR_FRAME_ID = "base_link"

_COMPRESSION = {"zstd": "ZSTD", "lz4": "LZ4", "none": "NONE"}

_encode = msgspec.json.encode


def default_mcap_path(directory: str | Path = "logs", prefix: str = "surge") -> Path:
    """`logs/surge_20260808_153012.mcap` を**空のファイルとして作って**返す（`.sfl` と同じ命名規則）。

    名前は秒単位なので、同じ秒に2回呼ぶと重なる（記録の停止→開始・2つのプロセス）。`McapLog` は
    `"wb"` で開く（変換の道具は同じ出力先を上書きしてよい）ので、重なると先の記録を切り詰める。
    ここで排他的に作って名前を予約し、重なれば `_1`・`_2`… を付ける（`framelog.open_exclusive`）。
    `McapLog` が開くと、予約した空のファイルを切り詰めるだけになる。
    """
    from .framelog import open_exclusive

    d = Path(directory)
    d.mkdir(parents=True, exist_ok=True)
    f, path = open_exclusive(d / f"{prefix}_{time.strftime('%Y%m%d_%H%M%S', time.localtime())}.mcap")
    f.close()
    return path


def json_schema(cls: type) -> dict[str, Any]:
    """msgspec 型 → JSON Schema（`$ref` を展開した自己完結形）。

    `msgspec.json.schema()` は `{"$ref": "#/$defs/X", "$defs": {...}}` を返すが、
    **Foxglove は入れ子の `$ref` を解決しない。** 先頭の1段だけ展開して、
    トップレベルが `"type": "object"` になるようにする。
    """
    s = msgspec.json.schema(cls)
    ref = s.pop("$ref", None)
    if ref is None:
        return s
    defs = s.pop("$defs", {})
    name = ref.rsplit("/", 1)[-1]
    top = dict(defs.pop(name))
    if defs:
        # 残りは `#/$defs/...` で引かれるのでルートに置いたまま持ち回る
        top["$defs"] = defs
    top.update(s)
    return top


# ── Foxglove のスキーマ（ここだけ手書き） ────────────────────────────────

_TIME = {"type": "object",
         "properties": {"sec": {"type": "integer"}, "nsec": {"type": "integer"}}}
_VEC3 = {"type": "object", "properties": {k: {"type": "number"} for k in "xyz"}}
_QUAT = {"type": "object", "properties": {k: {"type": "number"} for k in "xyzw"}}
_POSE = {"type": "object",
         "properties": {"position": _VEC3, "orientation": _QUAT}}

#: `foxglove.PackedElementField.type` の FLOAT32
_FLOAT32 = 7

FOXGLOVE_POINTCLOUD_SCHEMA: dict[str, Any] = {
    "type": "object",
    "properties": {
        "timestamp": _TIME,
        "frame_id": {"type": "string"},
        "pose": _POSE,
        "point_stride": {"type": "integer"},
        "fields": {"type": "array", "items": {
            "type": "object",
            "properties": {"name": {"type": "string"},
                           "offset": {"type": "integer"},
                           "type": {"type": "integer"}}}},
        "data": {"type": "string", "contentEncoding": "base64"},
    },
}

FOXGLOVE_COMPRESSED_IMAGE_SCHEMA: dict[str, Any] = {
    "type": "object",
    "properties": {
        "timestamp": _TIME,
        "frame_id": {"type": "string"},
        "data": {"type": "string", "contentEncoding": "base64"},
        "format": {"type": "string"},
    },
}

#: 単位行列の姿勢。**点群は既に車両座標に直してある**（取付位置も足してある）ので変換は要らない
_IDENTITY_POSE = {"position": {"x": 0.0, "y": 0.0, "z": 0.0},
                  "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}

_XYZ_FIELDS = [{"name": "x", "offset": 0, "type": _FLOAT32},
               {"name": "y", "offset": 4, "type": _FLOAT32},
               {"name": "z", "offset": 8, "type": _FLOAT32}]

#: 添字（車両角[deg]）→ 単位ベクトル。毎周 720回の三角関数を回す意味がない。
#: `math` で作る（`np.cos(np.radians(...))` と最後の1ビットが違いうる。1点ずつ作っていた頃とバイト一致させる）
_COS = np.array([math.cos(math.radians(d)) for d in range(360)])
_SIN = np.array([math.sin(math.radians(d)) for d in range(360)])


def _stamp(unix_ns: int) -> dict[str, int]:
    return {"sec": unix_ns // 1_000_000_000, "nsec": unix_ns % 1_000_000_000}


def pointcloud_from_scan(scan, unix_ns: int, frame_id: str = LIDAR_FRAME_ID,
                         pose: dict | None = None,
                         mount: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> dict:
    """`Scan` → `foxglove.PointCloud`。**無効点は落とす。**

    `dist=0` は「そこに何も無い」ではなく「測れなかった」なので、
    残すと原点を囲む円状の壁として描かれる（`msgs.convert` の ScanAssembler 参照）。
    見えなかったセクタも同様に落ちる（`dist` が 0 のままのため）。

    :param pose: `frame_id` の中での点群の原点（車両の姿勢）。省略時は単位姿勢。
        **tf を使わずに別の推定の姿勢で点群を置く**ときに使う（`raspi/tools/slam_replay.py`）
    :param mount: LiDAR の取付位置 `(x, y, yaw)`（base_link から。[m]・[rad]）。点をこのぶん
        回して足し、base_link の座標にする（`McapLog.write_viz_scan` は `config/vehicle.toml` の値を渡す）
    """
    dist = np.asarray(scan.dist[:360], dtype=np.float64)
    n = dist.size
    ok = dist > 0.0
    d = dist[ok]
    x = d * _COS[:n][ok]
    y = d * _SIN[:n][ok]
    mx, my, myaw = mount
    if myaw:
        c, s = math.cos(myaw), math.sin(myaw)
        x, y = c * x - s * y, s * x + c * y
    if mx or my:
        x, y = x + mx, y + my
    xyz = np.zeros((d.size, 3), dtype="<f4")
    xyz[:, 0] = x
    xyz[:, 1] = y
    return {
        "timestamp": _stamp(unix_ns),
        "frame_id": frame_id,
        "pose": pose if pose is not None else _IDENTITY_POSE,
        "point_stride": 12,
        "fields": _XYZ_FIELDS,
        "data": base64.b64encode(xyz.tobytes()).decode("ascii"),
    }


def _vehicle_lidar_mount() -> tuple[float, float, float]:
    """`config/vehicle.toml` の LiDAR の取付位置。読めなければ 0（取付位置を足さない）。"""
    try:
        from ..core.vehicle import Vehicle
        veh = Vehicle.load()
    except Exception as e:                  # noqa: BLE001  記録は止めない。理由は出す
        print(f"!! mcap_log: LiDAR の取付位置を読めない（点群は LiDAR 中心のまま）: {e}",
              file=sys.stderr)
        return (0.0, 0.0, 0.0)
    return (veh.lidar_x, veh.lidar_y, veh.lidar_yaw)


def compressed_image(jpeg: bytes, unix_ns: int, frame_id: str) -> dict:
    """JPEG バイト列 → `foxglove.CompressedImage`。"""
    return {
        "timestamp": _stamp(unix_ns),
        "frame_id": frame_id,
        "data": base64.b64encode(jpeg).decode("ascii"),
        "format": "jpeg",
    }


class _CountingWriter:
    """書いたバイト数を数えるラッパ。**パイプへ流すために要る。**

    2つの役割がある。

    1. **`tell()` を提供する。** `mcap.writer.Writer` は索引に入れるオフセットを
       `stream.tell()` で取るが、パイプは seek できず `OSError: Illegal seek` で落ちる。
       MCAP は追記専用なので**書いたバイト数がそのままオフセット**であり、
       自前で数えれば正しい値を返せる
    2. 進捗表示の大きさ。パイプでは `stat()` が使えない
    """

    def __init__(self, raw) -> None:
        self._raw = raw
        self.count = 0

    def write(self, b) -> int:
        # **全部書けるまで繰り返す**。`python -u` の `sys.stdout.buffer` は
        # バッファ無しの `FileIO` で、`write()` は1回のシステムコールしかしない。パイプが
        # 詰まって待っている間にシグナル（記録停止の SIGTERM）が来ると**途中までで戻る**。
        # 残りを捨てるとチャンクが途中で切れ、以降のオフセットも合わなくなる（実機で、
        # 停止の瞬間に書いていたチャンク 335KB のうち 164KB しか出ず、普通のリーダで開けなかった）
        view = memoryview(b).cast("B")
        done = 0
        while done < len(view):
            n = self._raw.write(view[done:])
            if n is None:                     # バッファ付きの書き込み先は全量を引き受ける
                n = len(view) - done
            done += n
            self.count += n
        return done

    def tell(self) -> int:
        return self.count

    # `mcap.writer.Writer` と `McapLog` が使うのは write・tell・flush・fileno・close だけ（明示的に委ねる）
    def flush(self) -> None:
        self._raw.flush()

    def fileno(self) -> int:
        return self._raw.fileno()

    def close(self) -> None:
        self._raw.close()


# ── 本体 ────────────────────────────────────────────────────────────────

class McapLog:
    """トピックを MCAP に書く。チャネルは**初出のトピックで自動登録**する。

        with McapLog("run.mcap") as log:
            log.write("/vehicle_state", state, t_mono_ns=state.t_capture)

    :param path: 出力先。**`"-"` を渡すと標準出力へ流す**（下記）
    :param t0_mono_ns: 単調時刻→epoch 換算の基準（省略時は現在時刻を1組取る）。
        **`.sfl` から変換するときは必ずログのヘッダの値を渡すこと。**
        現在時刻で換算すると、記録した日時ではなく変換した日時になる
    :param t0_unix_ns: 同上の epoch 側
    :param compression: `zstd` / `lz4` / `none`
    :param metadata: MCAP のメタデータ `surge` に載せる情報（記録元・引数など）
    :param lidar_mount: `/viz/scan` の点に足す LiDAR の取付位置 `(x, y, yaw)`。省略時は
        `config/vehicle.toml` から最初の点群で読む（`pointcloud_from_scan`）
    :param flush_interval_s: chunk を閉じてファイルへ出す間隔 [s]（モジュール docstring）。
        `None` なら chunk が `chunk_size` に達するまで出さない
    :param fsync_interval_s: 出した後に fsync する間隔 [s]。`None`（既定）ならしない。標準出力には効かない
    :param chunk_size: chunk の大きさ（圧縮前）[B]。`mcap` の既定と同じ 1MiB
    :raises RuntimeError: `mcap` が入っていない

    ## 標準出力に流せる（SD カードを削らないため）

    `path="-"` で `sys.stdout.buffer` に書く。**Pi 側で ssh 越しに実行すれば、
    記録は PC のディスクにだけ落ちて SD には1バイトも書かれない。**

        ssh surge-mk2 '~/surge_mk2/.venv/bin/python -m raspi.nodes.logger_node -o -' > run.mcap

    MCAP は追記型なのでパイプでもそのまま成立する。**途中で ssh が切れたら
    索引が書かれない**が、`raspi/tools/mcap_repair.py` で救える。

    ## SD が満杯になったとき（ENOSPC）

    `write`/`write_dict`（`write_viz_scan`/`write_viz_image` も内部で経由する）は
    **例外を投げない。** `mcap.writer.Writer` の内部書き込みが `OSError` で
    失敗したら `errors`/`last_error` に残し、以後そのファイルには一切書かない
    （`framelog.FrameLogWriter` の `broken` と同じ理由・同じ形）。
    **書けなくなったことは `broken` で分かる。** 黙って捨て続けないよう、呼び出し側が
    見て対処する（`logger_node` は空きが戻ったら新しいファイルで記録を再開し、
    標準出力へ流しているときは終了する）。
    """

    def __init__(self, path: str | Path, *, t0_mono_ns: int | None = None,
                 t0_unix_ns: int | None = None, compression: str = "zstd",
                 metadata: dict[str, Any] | None = None,
                 publish_at_write: bool = False,
                 lidar_mount: tuple[float, float, float] | None = None,
                 flush_interval_s: float | None = 1.0,
                 fsync_interval_s: float | None = None,
                 chunk_size: int = 1024 * 1024) -> None:
        if not HAS_MCAP:
            raise RuntimeError(
                "mcap が入っていません。`pip install mcap` してください "
                "（.sfl の記録・再生には不要で、MCAP 書き出しのときだけ要ります）")

        #: True（ライブ記録）なら `publish_time` に「Pi がこのメッセージを書いた（受け取った）時刻」を
        #: 入れる。`log_time`（観測の時刻）との差が受信までの遅れになる。False（オフライン変換）は
        #: 受信時刻を知らないので `log_time` と同じ値
        self.publish_at_write = publish_at_write
        self.t0_mono_ns = t0_mono_ns if t0_mono_ns is not None else time.monotonic_ns()
        self.t0_unix_ns = t0_unix_ns if t0_unix_ns is not None else time.time_ns()

        name = _COMPRESSION.get(compression)
        if name is None:
            raise ValueError(f"未知の圧縮方式: {compression!r}（zstd/lz4/none）")

        self.to_stdout = str(path) == "-"
        raw_f = None
        if self.to_stdout:
            self.path = None
            # **バイト列を書くので `sys.stdout` ではなく `.buffer`。**
            # テキスト層を通すと改行が変換されてファイルが壊れる
            self._f = _CountingWriter(sys.stdout.buffer)
        else:
            self.path = Path(path)
            self.path.parent.mkdir(parents=True, exist_ok=True)
            raw_f = open(self.path, "wb")
            self._f = _CountingWriter(raw_f)
        try:
            self._w = Writer(self._f, compression=getattr(CompressionType, name),
                             chunk_size=chunk_size)
            self._w.start(profile="", library="surge-mk2")
        except Exception:
            # ここで失敗すると呼び出し側は `self` を持てない（`close()` を
            # 呼べない）ので、開いた fd はここで自分で閉じる
            if raw_f is not None:
                raw_f.close()
            raise
        self.lidar_mount = lidar_mount
        self._mount_noted = False
        self._flush_interval_s = flush_interval_s
        self._fsync_interval_s = None if self.to_stdout else fsync_interval_s
        now = time.monotonic()
        self._next_flush = now + flush_interval_s if flush_interval_s is not None else math.inf
        self._next_fsync = (now + fsync_interval_s if self._fsync_interval_s is not None
                            else math.inf)
        #: chunk を閉じる口（`mcap` に公開の口が無いので名前修飾された非公開のもの。
        #: 無い版なら `chunk_size` に達したときだけ出る）
        self._finalize_chunk = getattr(self._w, "_Writer__finalize_chunk", None)
        self._schemas: dict[str, int] = {}
        self._channels: dict[str, int] = {}
        self._seq: dict[str, int] = {}
        self._closed = False

        #: トピックごとの書き込み数。終了時の要約に使う
        self.counts: dict[str, int] = {}
        self.written = 0

        #: `self._w`（`mcap.writer.Writer`）が OSError（ENOSPC 等）で失敗した回数。
        #: `raspi/core/jpeg.py` の `RingJpeg.errors` と同じ形
        self.errors = 0
        self.last_error: str = ""
        #: True なら以後このファイルには何も書かない（`framelog.FrameLogWriter`
        #: の `_broken` と同じ理由——壊れたレコードの後に正常な物を続けない）
        self._broken = False

        meta = {"t0_mono_ns": str(self.t0_mono_ns), "t0_unix_ns": str(self.t0_unix_ns),
                "t0_local": time.strftime("%Y-%m-%d %H:%M:%S",
                                          time.localtime(self.t0_unix_ns / 1e9))}
        for k, v in (metadata or {}).items():
            meta[k] = str(v)
        self._w.add_metadata("surge", meta)

    def add_metadata(self, name: str, meta: dict[str, Any]) -> None:
        """MCAP のメタデータレコードを1つ足す（値は文字列にする）。記録の途中でも書ける。"""
        self._check_open()
        self._w.add_metadata(name, {k: str(v) for k, v in meta.items()})

    # ── 時刻 ──

    def to_unix_ns(self, t_mono_ns: int) -> int:
        """`CLOCK_MONOTONIC` [ns] → UNIX epoch [ns]。"""
        return t_mono_ns - self.t0_mono_ns + self.t0_unix_ns

    # ── チャネル登録 ──

    def _schema_id(self, name: str, schema: dict) -> int:
        sid = self._schemas.get(name)
        if sid is None:
            sid = self._schemas[name] = self._w.register_schema(
                name=name, encoding="jsonschema", data=_encode(schema))
        return sid

    def channel(self, topic: str, schema_name: str, schema: dict) -> int:
        """トピックのチャネル ID を得る（未登録なら作る）。"""
        cid = self._channels.get(topic)
        if cid is None:
            cid = self._channels[topic] = self._w.register_channel(
                topic=topic, message_encoding="json",
                schema_id=self._schema_id(schema_name, schema))
        return cid

    # ── 書き込み ──

    def write(self, topic: str, msg, *, t_mono_ns: int | None = None,
              schema_name: str | None = None) -> None:
        """msgspec / dataclass のメッセージを1件書く。

        :param t_mono_ns: この観測の時刻（単調）。省略時は `t_capture` → `t_pub` の順に見る。
            **`t_capture` を優先するのは「センサが測った時刻」で並べたいため**
            （publish 時刻で並べると UART の往復ぶんずれる）
        :param schema_name: スキーマ名。省略時は型名
        """
        self._check_open()
        if self._broken:
            self.errors += 1
            return
        if t_mono_ns is None:
            t_mono_ns = getattr(msg, "t_capture", 0) or getattr(msg, "t_pub", 0) \
                or time.monotonic_ns()
        try:
            cid = self._channels.get(topic)
            if cid is None:
                # **スキーマを組むのは初出のトピックのときだけ。** 毎回作ると
                # 50Hz × トピック数ぶん `msgspec.json.schema()` を回すことになる
                cls = type(msg)
                cid = self.channel(topic, schema_name or cls.__name__, json_schema(cls))
            self._write(cid, topic, _encode(msg), t_mono_ns, getattr(msg, "seq", 0))
        except OSError as e:
            self._mark_broken(e)

    def write_dict(self, topic: str, obj: dict, schema_name: str, schema: dict,
                   t_mono_ns: int) -> None:
        """スキーマを明示して dict を1件書く（Foxglove 用トピック・イベント）。"""
        self._check_open()
        if self._broken:
            self.errors += 1
            return
        try:
            cid = self._channels.get(topic)
            if cid is None:
                cid = self.channel(topic, schema_name, schema)
            self._write(cid, topic, _encode(obj), t_mono_ns, 0)
        except OSError as e:
            self._mark_broken(e)

    def _check_open(self) -> None:
        """**チャネル登録より先に見る。** 閉じた Writer に触ると分かりにくく壊れる。"""
        if self._closed:
            raise ValueError("クローズ済みの McapLog に書き込もうとしました")

    @property
    def broken(self) -> bool:
        """`True` なら以後このファイルには何も書けない（ENOSPC・パイプの切断などで確定済み）。"""
        return self._broken

    def _mark_broken(self, e: OSError) -> None:
        self._broken = True
        self.errors += 1
        self.last_error = f"{type(e).__name__}: {e}"

    def _write(self, cid: int, topic: str, data: bytes,
               t_mono_ns: int, seq: int) -> None:
        """`OSError` はここでは捕まえない——`write`/`write_dict` が捕まえる。"""
        t = self.to_unix_ns(t_mono_ns)
        if not seq:
            seq = self._seq.get(topic, 0) + 1
        self._seq[topic] = seq
        pub = self.to_unix_ns(time.monotonic_ns()) if self.publish_at_write else t
        self._w.add_message(channel_id=cid, log_time=t, publish_time=max(pub, t),
                            data=data, sequence=seq)
        self.counts[topic] = self.counts.get(topic, 0) + 1
        self.written += 1
        self._maybe_flush()

    def _maybe_flush(self) -> None:
        """`flush_interval_s` が経っていれば chunk を閉じて出す。`OSError` は呼び出し側が捕まえる。"""
        now = time.monotonic()
        if now < self._next_flush:
            return
        self._flush_chunk()
        self._next_flush = now + (self._flush_interval_s or 0.0)
        if now >= self._next_fsync:
            os.fsync(self._f.fileno())
            self._next_fsync = now + (self._fsync_interval_s or 0.0)

    def _flush_chunk(self) -> None:
        if self._finalize_chunk is not None:
            self._finalize_chunk()          # 空の chunk なら何も書かない
        self._f.flush()

    def flush(self) -> None:
        """溜まっている chunk を閉じてファイル（OS）へ出す。**例外を投げない**（`write` と同じ）。"""
        if self._closed or self._broken:
            return
        try:
            self._flush_chunk()
        except OSError as e:
            self._mark_broken(e)

    def copy_message(self, schema, channel, message) -> None:
        """別の MCAP のメッセージを**中身を解釈せずに**写す（`mcap.reader` の3つ組）。

        既存の `.mcap` に解析結果を足した新しいファイルを作るため
        （`raspi/tools/slam_replay.py`）。`log_time` は元の値（epoch）をそのまま使う。
        スキーマとチャネルは元の名前・符号化のまま、初出で登録する。
        """
        self._check_open()
        if self._broken:
            self.errors += 1
            return
        try:
            cid = self._channels.get(channel.topic)
            if cid is None:
                sid = 0
                if schema is not None:
                    sid = self._schemas.get(schema.name)
                    if sid is None:
                        sid = self._schemas[schema.name] = self._w.register_schema(
                            name=schema.name, encoding=schema.encoding, data=schema.data)
                cid = self._channels[channel.topic] = self._w.register_channel(
                    topic=channel.topic, message_encoding=channel.message_encoding,
                    schema_id=sid, metadata=dict(channel.metadata or {}))
            self._w.add_message(channel_id=cid, log_time=message.log_time,
                                publish_time=message.publish_time, data=message.data,
                                sequence=message.sequence)
            self.counts[channel.topic] = self.counts.get(channel.topic, 0) + 1
            self.written += 1
            self._maybe_flush()
        except OSError as e:
            self._mark_broken(e)

    # ── Foxglove 用 ──

    def write_viz_scan(self, scan, *, t_mono_ns: int | None = None,
                       topic: str = VIZ_SCAN_TOPIC, frame_id: str = LIDAR_FRAME_ID,
                       pose: dict | None = None) -> None:
        """点群を `frame_id`（既定 base_link）に置いて書く。点には LiDAR の取付位置（`lidar_mount`）を足す。"""
        self._check_open()
        if not self._mount_noted:
            self._mount_noted = True
            source = "引数" if self.lidar_mount is not None else "config/vehicle.toml [sensors.lidar]"
            if self.lidar_mount is None:
                self.lidar_mount = _vehicle_lidar_mount()
            if not self._broken:
                try:
                    self._w.add_metadata("lidar_mount", {
                        "x": str(self.lidar_mount[0]), "y": str(self.lidar_mount[1]),
                        "yaw": str(self.lidar_mount[2]),
                        "source": source})
                except OSError as e:
                    self._mark_broken(e)
        t = t_mono_ns if t_mono_ns is not None else (scan.t_capture or scan.t_pub)
        self.write_dict(topic, pointcloud_from_scan(scan, self.to_unix_ns(t), frame_id, pose,
                                                    self.lidar_mount),
                        "foxglove.PointCloud", FOXGLOVE_POINTCLOUD_SCHEMA, t)

    def write_viz_image(self, jpeg: bytes, cam: str, t_mono_ns: int) -> None:
        self.write_dict(VIZ_IMAGE_PREFIX + cam,
                        compressed_image(jpeg, self.to_unix_ns(t_mono_ns), cam),
                        "foxglove.CompressedImage", FOXGLOVE_COMPRESSED_IMAGE_SCHEMA,
                        t_mono_ns)

    # ── 後始末 ──

    def close(self) -> None:
        """要約セクションを書いて閉じる。

        **`finish()` を呼ばないとインデックスが書かれず、Foxglove がシークできない。**
        （読めなくはないが、全部走査することになる）
        """
        if self._closed:
            return
        self._closed = True
        try:
            self._w.finish()
            self._f.flush()
        except OSError as e:
            # 索引が書けなくても致命傷にはしない。`raspi/tools/mcap_repair.py` が
            # 索引無しの MCAP を修復できる（クラス docstring 参照）
            self._mark_broken(e)
        finally:
            # 標準出力は**閉じない**（呼び出し側の道具が続けて使うことがある）
            if not self.to_stdout:
                self._f.close()

    @property
    def size_bytes(self) -> int:
        """書いたバイト数。パイプでも数えられるよう自前で数えている。"""
        return self._f.count

    @property
    def size_text(self) -> str:
        """人間に見せる大きさ。**短い記録で `0.0MB` と出ない**ようにする。"""
        n = self.size_bytes
        return f"{n / 1e6:.1f}MB" if n >= 1e6 else f"{n / 1e3:.0f}KB"

    def __enter__(self) -> "McapLog":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
