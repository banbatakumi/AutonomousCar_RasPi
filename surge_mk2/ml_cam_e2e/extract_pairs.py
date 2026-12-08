"""ml_cam_e2e/extract_pairs.py — `.mcap` から (前方ステレオの左右の画像, 人間の操舵・速度指令) のペアを取り出す。

    python3 ml_cam_e2e/extract_pairs.py logs/run1.mcap logs/run2.mcap \\
        --out ml_cam_e2e/runs/v1/frames

画像つきで録った `.mcap`（`tools/record.sh --image-hz 15` や実機 GUI の MCAP
ボタン）に入っている `/viz/image/front`・`/viz/image/left`（JPEG）を読む。
**それに加えて `/cmd`（`DriveCmd`。50Hzで流れる人間の指令）も読み、
画像フレームごとに時刻最近傍の指令をペアリングする。** Pi 側に新しい記録
コードは不要——`raspi/nodes/logger_node.py` が `cmd` を既に mcap へ記録している。
`/vehicle_state` の実速度も一緒に書く（学習時に「止まったままの待機」を
見分けるため。`samples.py` 参照）。

## 手作業のアノテーションが要らない

ラベルは人間がその瞬間に実際に出していた指令そのもの。**その代わり、
質の悪いペアを機械的に弾く責任がここに集まる**:

- **`arm=False` のフレームは除外。** ARM していない待機中のデータは
  「常に舵0」という無意味な信号を混ぜるだけで、学習を悪化させる
- **`mode=AUTO` のフレームは既定で除外。** 自動運転中の `cmd` は planning_node
  （何らかの既存 planner）の出力であって人間の操作ではない。黙って混ぜると
  「人を真似たつもりが別の planner を真似ていた」になる。
  **`--include-auto` を付けると手本にする**——LiDAR で走る `slam2d_route` などの
  走行をカメラだけで真似させたいときに使う（うまく走れている planner は、
  人より滑らかで量も稼げる手本になる）。`cam_e2e` 自身の走行は付けても除外する
  （自分の出力を手本にすると誤差を増幅するだけ）
- **`torque_mode` のフレームは除外。** トルク直接指令で運転している間は
  `target_speed` が 0 のまま（スロットルは `target_torque` に入る）。
  速度の手本にならないので、**学習用の走行は速度モードで録ること**
- **画像とペアリングした `cmd` の時刻差が `--max-gap-ms` を超えたら破棄。**
  録画が途切れていた区間などで、無関係な指令と画像が対応付けられるのを防ぐ

## 左右の組

右（`/viz/image/front`）と左（`/viz/image/left`）を、撮影時刻の差が `STEREO_PAIR_TOL_NS` 以内の組にして取り出す
（logger_node は同期中の左右を同じ瞬間の組として焼く）。右を manifest の行にし、左は同じ名前に `_left` を付けて隣に置く
（`samples.left_path`）。組にならなかった右の画像は「左のコマが無い」で落とす（同期していない間の記録）。

記録したときの校正値（`max_steer`・`steer_link`・fx。記録のメタデータ `provenance`）を、記録ごとに `calib.json` へ
書く（`samples.py`「記録したときの校正値」）。無い古い記録は `null` で、学習は `--assume-current-calib` が無ければ止まる。

何枚がどの理由で落ちたかは最後に表示する——トルクモードで録ってしまって
全滅、というのを黙って 0 枚にしない。

## `--label-shift-ms`（既定 200）

絵と「同じ瞬間の指令」を組にすると、モデルの舵は**実車の推論の遅れ**の分だけ手本より遅れて出る
（`cam_e2e_node` は撮影から指令まで約 170ms・7Hz。2026-10-30 実測）。手本の slam2d_route は自分の
遅れを見込んで先回りした指令を出しているので、その指令を同じ絵に組んでもまだ遅い。正の値を入れると
「絵の少し後の指令」を手本にする。0 の v6 は切り始めと戻しが約0.2s遅れて 1.1m/s で数mごとにぶつかり、
200 の v7 は同じ手本・同じ速度で約2周を接触なしで走った（2026-10-30）。人の手動運転の手本では
人の反応遅れも足される。推論の遅れが変わったら（`cam_e2e/cmd` の `t_pub − t_capture`）合わせて直す。
"""

from __future__ import annotations

import argparse
import base64
import bisect
import csv
import json
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # repo root

try:
    from mcap.reader import make_reader
except ImportError:
    print("mcap が入っていません。`pip install -r ml_cam_e2e/requirements.txt` してください",
          file=sys.stderr)
    raise

from ml_cam_e2e.samples import MANIFEST_COLUMNS, left_path, load_calib, save_calib  # noqa: E402

from raspi.core.cam_e2e_preproc import STEREO_PAIR_TOL_NS  # noqa: E402
from raspi.msgs.types import TOPIC_CMD, TOPIC_VEHICLE_STATE  # noqa: E402

__all__ = ["VIZ_IMAGE_PREFIX", "CMD_MCAP_TOPIC", "STATE_MCAP_TOPIC", "MODE_MANUAL", "MODE_AUTO",
           "REASON_AUTO",
           "load_series", "load_cmd_series", "nearest_cmd", "reject_reason",
           "iter_valid_pairs", "count_valid_pairs", "extract_one", "check_manifest_header", "record_calib",
           "DEFAULT_LABEL_SHIFT_MS"]

#: `raspi/rec/mcap_log.py` の `VIZ_IMAGE_PREFIX` と同じ値
VIZ_IMAGE_PREFIX = "/viz/image/"
#: `raspi/rec/mcap_log.py` の `_mcap_topic()`（バスのトピック名の先頭に `/` を付けるだけ）
#: と同じ変換を `TOPIC_CMD`（`raspi/msgs/types.py`）に適用したもの。
CMD_MCAP_TOPIC = "/" + TOPIC_CMD
STATE_MCAP_TOPIC = "/" + TOPIC_VEHICLE_STATE
#: `raspi/msgs/types.py` の `DriveCmd.mode` の値（`0=DISARM 1=MANUAL 2=AUTO`）
MODE_MANUAL = 1
MODE_AUTO = 2
#: `--label-shift-ms` の既定（実車の推論の遅れの補正。モジュールの docstring 参照）。
#: 操作パネルの①の初期値もこれ
DEFAULT_LABEL_SHIFT_MS = 200
#: 自動運転中の `cmd` に telemetry_node が付ける `source` の接頭辞（`auto:<planner id>`）
_AUTO_SOURCE_PREFIX = "auto:"
#: 自分自身（このモデルで走った記録）は手本にしない（`auto:cam_e2e` と、その派生
#: `auto:cam_e2e:stale` などの接頭辞一致）
_SELF_SOURCE = _AUTO_SOURCE_PREFIX + "cam_e2e"
#: どの planner でも、`:stale` で終わる source は「入力が途絶えてブレーキ・舵保持した指令」で
#: 人の手本にならない。自動運転を手本にする設定でも常に除外する
_STALE_SUFFIX = ":stale"
#: 自動運転中だから除外した、という理由の文字列。操作パネルが「自動運転も手本にする」を
#: 案内するのに使う
REASON_AUTO = "自動運転中"
#: 右の画像に同じ瞬間の左の画像が無かった
REASON_NO_LEFT = "左のコマが無い"


def load_series(mcap_path: Path, topic: str) -> tuple[list[int], list[dict]]:
    """`topic` を全部読み、時刻昇順の `(時刻の一覧, 中身の一覧)` に分けて返す。

    2本の並行リストにしておくと `bisect` で時刻探索できる（`nearest_cmd()` 参照）。
    録画は概ね時系列順に書かれるが、**保証はしないので明示的にソートする。**
    """
    times: list[int] = []
    items: list[dict] = []
    with open(mcap_path, "rb") as f:
        reader = make_reader(f)
        for _schema, _channel, message in reader.iter_messages(topics=[topic]):
            times.append(message.log_time)
            items.append(json.loads(message.data))
    order = sorted(range(len(times)), key=lambda i: times[i])
    return [times[i] for i in order], [items[i] for i in order]


def load_cmd_series(mcap_path: Path) -> tuple[list[int], list[dict]]:
    return load_series(mcap_path, CMD_MCAP_TOPIC)


def nearest_cmd(cmd_times: list[int], cmd_series: list[dict], t_ns: int,
                max_gap_ns: int) -> dict | None:
    """`t_ns` に最も近い要素を返す。`max_gap_ns` を超えて離れていたら `None`。"""
    if not cmd_times:
        return None
    i = bisect.bisect_left(cmd_times, t_ns)
    candidates = [j for j in (i - 1, i) if 0 <= j < len(cmd_times)]
    best = min(candidates, key=lambda j: abs(cmd_times[j] - t_ns))
    if abs(cmd_times[best] - t_ns) > max_gap_ns:
        return None
    return cmd_series[best]


def reject_reason(cmd: dict | None, *, include_auto: bool = False) -> str | None:
    """このフレームを教師データにしない理由。使ってよければ `None`
    （モジュールdocstring参照）。"""
    if cmd is None:
        return "近い指令が無い"
    if not cmd.get("arm"):
        return "DISARM中"
    mode = int(cmd.get("mode", 0))
    if mode == MODE_AUTO:
        source = str(cmd.get("source", ""))
        if source.startswith(_SELF_SOURCE):
            return "カメラE2E自身の走行"
        if source.endswith(_STALE_SUFFIX):
            return "入力途絶中の指令(stale)"
        if not include_auto:
            return REASON_AUTO
    elif mode != MODE_MANUAL:
        return "手動運転でない"
    if cmd.get("torque_mode"):
        return "トルクモード"
    return None


def iter_images(mcap_path: Path, *, rejects: Counter | None = None):
    """`(cam, t_ns, data, left_data)` を時系列に生成する。`data` は mcap のメッセージの中身（JSON。未デコード）。

    右（`front`）と左（`left`）を撮影時刻の差が `STEREO_PAIR_TOL_NS` 以内の組にし、`cam="front"`・
    `left_data` に左を入れて出す。組にならなかった右は `rejects` に数えて捨てる。
    記録は時刻順に読めるので、カメラごとに直前の1枚だけ持てば組は作れる（コマの間隔は 33ms 以上）。
    """
    topics = [VIZ_IMAGE_PREFIX + "front", VIZ_IMAGE_PREFIX + "left"]
    last: dict[str, tuple[int, bytes]] = {}

    def drop_front() -> None:
        if "front" in last and rejects is not None:
            rejects[REASON_NO_LEFT] += 1
        last.pop("front", None)

    with open(mcap_path, "rb") as f:
        for _schema, channel, message in make_reader(f).iter_messages(topics=topics, log_time_order=True):
            cam = channel.topic[len(VIZ_IMAGE_PREFIX):]
            other = "left" if cam == "front" else "front"
            t = message.log_time
            got = last.get(other)
            if got is not None and abs(got[0] - t) <= STEREO_PAIR_TOL_NS:
                last.pop(other)
                (t_f, d_f), (_t_l, d_l) = ((t, message.data), got) if cam == "front" else (got, (t, message.data))
                yield "front", t_f, d_f, d_l
                continue
            if cam == "front":
                drop_front()                    # 前の右は組にならなかった
            last[cam] = (t, message.data)
    drop_front()


def _jpeg(data: bytes) -> bytes:
    return base64.b64decode(json.loads(data)["data"])


def iter_valid_pairs(mcap_path: Path, cmd_times: list[int],
                     cmd_series: list[dict], *, max_gap_ns: int, label_shift_ns: int = 0,
                     rejects: Counter | None = None, include_auto: bool = False):
    """`(cam, t_ns, jpeg_bytes, cmd, left_jpeg_bytes)` を時系列に生成する。

    フィルタを通らないフレームは読み飛ばし、理由を `rejects` に数える（組は `iter_images` 参照）。
    """
    for cam, t_ns, data, left in iter_images(mcap_path, rejects=rejects):
        cmd = nearest_cmd(cmd_times, cmd_series, t_ns + label_shift_ns, max_gap_ns)
        reason = reject_reason(cmd, include_auto=include_auto)
        if reason is not None:
            if rejects is not None:
                rejects[reason] += 1
            continue
        yield cam, t_ns, _jpeg(data), cmd, _jpeg(left)


def count_valid_pairs(mcap_path: Path, cmd_times: list[int],
                      cmd_series: list[dict], *, max_gap_ns: int,
                      label_shift_ns: int = 0, include_auto: bool = False) -> int:
    """`--target-count` の間引き幅を決めるための下見（JPEGデコードはしない軽い走査）。"""
    n = 0
    for _cam, t_ns, _data, _left in iter_images(mcap_path):
        cmd = nearest_cmd(cmd_times, cmd_series, t_ns + label_shift_ns, max_gap_ns)
        if reject_reason(cmd, include_auto=include_auto) is None:
            n += 1
    return n


def extract_one(mcap_path: Path, out_dir: Path, writer: csv.writer, *,
                max_gap_ns: int, min_interval_ns: int = 0, keep_ratio: float = 1.0,
                acc_by_cam: dict[str, float] | None = None, label_shift_ns: int = 0,
                rejects: Counter | None = None,
                include_auto: bool = False) -> tuple[int, dict[str, float]]:
    """1つの `.mcap` からペアを書き出す。`(書いた枚数, 更新後の acc_by_cam)` を返す。

    間引きの2方式（誤差蓄積法 `keep_ratio` / 時間間隔 `min_interval_ns`）は
    同じ実装・同じ選び方
    （`keep_ratio < 1.0` の方が優先）。ここでは**フィルタ後の有効なペアだけ**を
    間引きの対象にする——除外されるフレームまで数えると、目標枚数
    （`--target-count`）からのズレが大きくなる。
    """
    n = 0
    acc_by_cam = dict(acc_by_cam) if acc_by_cam else {}
    last_t_by_cam: dict[str, int] = {}
    cmd_times, cmd_series = load_cmd_series(mcap_path)
    state_times, state_series = load_series(mcap_path, STATE_MCAP_TOPIC)
    for cam, t_ns, jpg, cmd, left_jpg in iter_valid_pairs(
            mcap_path, cmd_times, cmd_series, max_gap_ns=max_gap_ns,
            label_shift_ns=label_shift_ns, rejects=rejects, include_auto=include_auto):
        if keep_ratio < 1.0:
            acc = acc_by_cam.get(cam, 0.0) + keep_ratio
            take = acc >= 1.0
            acc_by_cam[cam] = acc - 1.0 if take else acc
        else:
            last_t = last_t_by_cam.get(cam)
            take = last_t is None or t_ns - last_t >= min_interval_ns
        if not take:
            continue
        # 実速度は絵と同じ瞬間のもの（ラベルではなく「止まっていたか」の判定用なので
        # `label_shift_ns` は掛けない）。記録に無ければ空欄
        state = nearest_cmd(state_times, state_series, t_ns, max_gap_ns)
        speed_actual = "" if state is None else float(state.get("speed", 0.0))
        name = f"{mcap_path.stem}_{cam}_{t_ns}.jpg"
        (out_dir / name).write_bytes(jpg)
        left_path(out_dir / name).write_bytes(left_jpg)
        writer.writerow([name, mcap_path.name, cam, t_ns,
                         float(cmd.get("target_steer", 0.0)),
                         float(cmd.get("target_speed", 0.0)),
                         speed_actual, int(bool(cmd.get("brake")))])
        last_t_by_cam[cam] = t_ns
        n += 1
    return n, acc_by_cam


def record_calib(mcap_path: Path, out_dir: Path) -> dict | None:
    """記録したときの校正値（`ml_common.calib.calib_for_recording`）。画像の幅は書き出した右の画像から。
    記録に校正値が無い・画像を書かなかったなら `None`。"""
    from PIL import Image

    from ml_common.calib import calib_for_recording

    first = next((p for p in sorted(out_dir.glob(f"{mcap_path.stem}_*.jpg"))
                  if not p.stem.endswith("_left") and p.stem.rsplit("_", 2)[0] == mcap_path.stem), None)
    if first is None:
        return None
    with Image.open(first) as img:
        width = img.size[0]
    return calib_for_recording(mcap_path, width)


def check_manifest_header(manifest_path: Path) -> bool:
    """既存の manifest が今の列構成か。違えば追記すると列がずれるので使わせない。"""
    with open(manifest_path, newline="") as f:
        header = next(csv.reader(f), None)
    return header == MANIFEST_COLUMNS


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mcap_files", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, default=Path("ml_cam_e2e/data/frames"))
    ap.add_argument("--max-gap-ms", type=int, default=100,
                    help="画像フレームと `cmd` の時刻差の許容上限[ms]。"
                         "これを超えて近い指令が無ければそのフレームは捨てる")
    ap.add_argument("--label-shift-ms", type=int, default=DEFAULT_LABEL_SHIFT_MS,
                    help="絵よりこの時間だけ後の指令を手本にする（実車の推論の遅れの補正。"
                         f"既定 {DEFAULT_LABEL_SHIFT_MS}）")
    ap.add_argument("--include-auto", action="store_true",
                    help="自動運転中（slam2d_route 等）の走行も手本にする。既定は人の手動運転だけ")
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--min-interval-ms", type=int, default=0,
                       help="この間隔未満のフレームは間引く（既定 0 = 全件出力）")
    group.add_argument("--target-count", type=int, default=0,
                       help="全 .mcap 合計でこの枚数に近づくよう均等に間引く")
    args = ap.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    manifest_path = args.out / "manifest.csv"
    is_new = not manifest_path.exists()
    if not is_new and not check_manifest_header(manifest_path):
        print(f"{manifest_path} の列構成が古い形式です。追記すると列がずれるので中止します。"
              f"新しいモデル名で抽出し直してください", file=sys.stderr)
        return 2

    existing = []
    for p in args.mcap_files:
        if not p.exists():
            print(f"# skip: {p}（見つからない）", file=sys.stderr)
            continue
        # **壊れた記録で全体を止めない。** 記録の停止が間に合わず末尾が切れた .mcap は
        # 読み出しの途中で例外になる。先に指令だけ読んで確かめ、だめなものは飛ばす
        try:
            load_cmd_series(p)
        except Exception as e:                              # noqa: BLE001
            print(f"# skip: {p.name}（読めない: {type(e).__name__}）。"
                  f"`python -m raspi.tools.mcap_repair {p} --inplace` で修復してから"
                  f"選び直してください", file=sys.stderr)
            continue
        existing.append(p)

    max_gap_ns = args.max_gap_ms * 1_000_000
    label_shift_ns = args.label_shift_ms * 1_000_000
    keep_ratio = 1.0
    if args.target_count > 0:
        total = 0
        for p in existing:
            cmd_times, cmd_series = load_cmd_series(p)
            total += count_valid_pairs(p, cmd_times, cmd_series, max_gap_ns=max_gap_ns,
                                       label_shift_ns=label_shift_ns,
                                       include_auto=args.include_auto)
        keep_ratio = min(1.0, args.target_count / total) if total else 1.0
        print(f"# 手本に使えるフレーム: 合計{total}枚 → keep_ratio={keep_ratio:.4f}")

    min_interval_ns = args.min_interval_ms * 1_000_000
    total_written = 0
    acc_by_cam: dict[str, float] = {}
    rejects: Counter = Counter()
    calib = load_calib(args.out)
    with open(manifest_path, "a", newline="") as mf:
        w = csv.writer(mf)
        if is_new:
            w.writerow(MANIFEST_COLUMNS)
        for p in existing:
            n, acc_by_cam = extract_one(p, args.out, w, max_gap_ns=max_gap_ns,
                                        min_interval_ns=min_interval_ns,
                                        keep_ratio=keep_ratio, acc_by_cam=acc_by_cam,
                                        label_shift_ns=label_shift_ns, rejects=rejects,
                                        include_auto=args.include_auto)
            if n:
                calib[p.name] = record_calib(p, args.out)
                save_calib(args.out, calib)
            print(f"# {p.name}: {n}枚" + ("" if not n or calib.get(p.name) else "（★記録に校正値が無い。学習は "
                                                                              "--assume-current-calib が要る）"))
            total_written += n

    print(f"# 合計 {total_written}枚 → {args.out}/manifest.csv に追記")
    if rejects:
        detail = "・".join(f"{reason} {n}枚" for reason, n in rejects.most_common())
        print(f"# 手本にしなかったフレーム: {detail}")
    if rejects.get(REASON_AUTO):
        print(f"# ★自動運転中の走行 {rejects[REASON_AUTO]}枚は手本にしていません。"
              f"手本にするなら --include-auto（操作パネルでは「自動運転中の走行も手本にする」）")
    if total_written == 0 and rejects.get("トルクモード"):
        print("# ★トルクモードで録った走行は速度の手本になりません。"
              "速度モードで録り直してください", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
