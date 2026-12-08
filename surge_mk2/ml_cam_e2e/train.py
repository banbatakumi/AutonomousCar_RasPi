"""ml_cam_e2e/train.py — カメラE2E（操舵と速度の直接回帰）の学習ループ。

    python3 ml_cam_e2e/train.py --frames ml_cam_e2e/runs/v1/frames --epochs 30 \\
        --out ml_cam_e2e/runs/v1

`samples.py` が決めた「学習に使うペア」を記録単位（1本だけなら時間のかたまり単位）で train/val に分け、
`DriveRegressionModel` を学習する。毎エポック、検証データでの操舵と速度の
平均絶対誤差を表示する。

## 直進過多への対処は「重み付きの抽選」

舵0付近が大半を占めるデータをそのまま回すと、常に直進と答えるのが誤差を
最小にする。`--balance`（0〜1）で舵の区間ごとに抽選の重みを変え、カーブを
多めに見せる（`samples.balance_weights`）。枚数を捨てる間引きはしない。

## ずれから戻る舵は「向きをずらした絵」で教える

`--yaw-aug-deg`（既定 6°）で絵を ±その角度だけ横にずらし、舵のラベルを
`δ − k·ψ`（`--yaw-aug-k`）に補正する。詳細と理由は `ml_common/yaw_aug.py`。0 で無効
は使えない（左右2台の前処理の版3は左右の切り落としが要る）。

## 左右2台

`extract_pairs.py` で取り出した組（右の行＋`_left` の左の画像）で学習する。左の画像が無い行は使わない。
前処理は版3（`cam_e2e_preproc.PREPROC_VERSION_STEREO`）。
車体マスクと fx はカメラごとに持つ（左は `body_mask_left.png`・`[sensors.cam_left]` の校正値）。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # repo root

import torch  # noqa: E402
from torch.utils.data import DataLoader, WeightedRandomSampler  # noqa: E402

from ml_cam_e2e import samples as S  # noqa: E402
from ml_common.calib import CalibError, add_assume_arg, resolve  # noqa: E402
from ml_cam_e2e.dataset import DriveDataset  # noqa: E402
from ml_common.train_utils import (BestTracker, ensure_best, make_optimizer, pick_device, reset_best, seed_all,  # noqa: E402
                                   train_epoch)
from ml_cam_e2e.model import DriveRegressionModel  # noqa: E402
from raspi.core.cam_e2e_preproc import (  # noqa: E402
    PREPROC_VERSION_STEREO,
    STEREO_CAMS,
)
from ml_cam_e2e.samples import load_rgb  # noqa: E402
from ml_common.yaw_aug import BODY_MASK_LEFT_NAME, ensure_body_mask, margin_for  # noqa: E402

__all__ = ["select_samples", "loss_fn", "train_one_epoch", "evaluate", "pick_device"]

#: SmoothL1 の切り替え点（正規化値）。これより大きい誤差は L1 として効くので、
#: 手本の中の外れた操作（一瞬の切りすぎ等）に引きずられにくい
_HUBER_BETA = 0.1


def select_samples(frames_dir: Path) -> tuple[list[S.Sample], Counter]:
    """学習に使うサンプルと、使わなかった理由の内訳を返す。左の画像が無い行も落とす。"""
    exclusions = S.load_exclusions(frames_dir)
    used: list[S.Sample] = []
    dropped: Counter = Counter()
    for s in S.load_manifest(frames_dir):
        if S.is_excluded(s, exclusions):
            dropped["除外区間"] += 1
        elif (reason := S.drop_reason(s)) is not None:
            dropped[reason] += 1
        elif not S.has_left(s):
            dropped["左の画像が無い"] += 1
        else:
            used.append(s)
    return used, dropped


def loss_fn(out: torch.Tensor, target: torch.Tensor, speed_weight: float) -> torch.Tensor:
    huber = torch.nn.functional.smooth_l1_loss
    return (huber(out[:, 0], target[:, 0], beta=_HUBER_BETA)
            + speed_weight * huber(out[:, 1], target[:, 1], beta=_HUBER_BETA))


def train_one_epoch(model, loader, optimizer, device, speed_weight: float) -> float:
    return train_epoch(model, loader, optimizer, device, lambda out, target: loss_fn(out, target, speed_weight))


@torch.no_grad()
def evaluate(model, loader, device) -> tuple[float, float]:
    """検証データでの `(操舵のMAE, 速度のMAE)`。どちらも正規化値。"""
    model.eval()
    err = torch.zeros(2)
    n = 0
    for img, target in loader:
        out = model(img.to(device)).cpu()
        err += (out - target).abs().sum(dim=0)
        n += img.size(0)
    if n == 0:
        return math.nan, math.nan
    return float(err[0] / n), float(err[1] / n)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--frames", type=Path, default=Path("ml_cam_e2e/data/frames"))
    ap.add_argument("--out", type=Path, default=Path("ml_cam_e2e/runs/latest"))
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--batch-size", type=int, default=16)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--size", default="224x128",
                    help="入力解像度 幅x高さ。前カメラ（640x360）と同じ 16:9 が既定")
    ap.add_argument("--val-ratio", type=float, default=0.15)
    ap.add_argument("--block-s", type=float, default=5.0,
                    help="検証データを切り出す時間のかたまり[s]（samples.py 参照）")
    ap.add_argument("--balance", type=float, default=0.5,
                    help="直進過多の補正 0〜1。0=補正なし、1=舵の全区間を同じ確率で選ぶ")
    ap.add_argument("--speed-weight", type=float, default=0.0,
                    help="損失での速度の重み（操舵=1 に対して）。既定の 0 は舵だけを学習する"
                         "——実車の planner は速度を舵から決め、モデルの速度出力を使わない")
    ap.add_argument("--speed-ref", type=float, default=0.0,
                    help="速度の正規化基準[m/s]。0 なら学習側のデータの最高速度×1.25（samples.train_speed_ref）")
    ap.add_argument("--no-flip", action="store_true",
                    help="左右反転の拡張を使わない（片側通行など左右対称でないコース向け）")
    ap.add_argument("--yaw-aug-deg", type=float, default=6.0,
                    help="向きをずらす拡張の最大角[deg]（ml_common/yaw_aug.py）。0 で無効。"
                         "左右をこの角度ぶん切り落とした窓で学習・推論する")
    ap.add_argument("--yaw-aug-k", type=float, default=0.8,
                    help="ずらした向き ψ から戻す舵の係数（δ − k·ψ）。"
                         "先読み距離 Ld の pure pursuit なら 2L/Ld（L=0.23m・Ld≈0.6m で約0.8）")
    ap.add_argument("--photo-aug", type=float, default=1.0,
                    help="ブレ・ノイズ・色味・JPEG の外乱の強さの倍率（ml_common/augment.py）。0 で無効")
    ap.add_argument("--no-pretrained", action="store_true",
                    help="ImageNet 事前学習重みを使わない（オフライン環境・動作確認向け）")
    ap.add_argument("--seed", type=int, default=0)
    add_assume_arg(ap)
    args = ap.parse_args()

    # torch だけでなく np.random・random も固定する。`dataset.py` の水増しは np.random から種を取り、
    # `yaw_aug.sample_psi` は random を使うので、torch だけでは seed を同じにしても再現しない
    seed_all(args.seed)

    w, h = (int(v) for v in args.size.lower().split("x"))
    if args.yaw_aug_deg <= 0:
        print("--yaw-aug-deg は正の値が要る（左右2台の前処理は左右の切り落としが要る）", file=sys.stderr)
        return 2
    used, dropped = select_samples(args.frames)
    if dropped:
        print("# 学習に使わないペア: "
              + "・".join(f"{k} {n}件" for k, n in dropped.most_common()))
    if len(used) < 4:
        print(f"学習に使えるペアが {len(used)} 件しかありません。"
              f"先に `ml_cam_e2e/extract_pairs.py` でデータを作ってください", file=sys.stderr)
        return 2

    # 校正値は記録したときのもの（今の vehicle.toml は見ない。`ml_common/calib.py`・レビュー B-12）
    src_w = load_rgb(used[0].path).shape[1]
    calib = S.load_calib(args.frames)
    try:
        cal = resolve({src: calib.get(src) for src in sorted({s.source_mcap for s in used})},
                      assume_current=args.assume_current_calib, image_w=src_w)
    except CalibError as e:
        print(str(e), file=sys.stderr)
        return 2
    for warn in cal.warnings:
        print(f"!! {warn}", file=sys.stderr)
    max_steer = cal.max_steer
    val_sources = S.val_sources(used, val_ratio=args.val_ratio, seed=args.seed)
    train_s, val_s = S.split(used, block_s=args.block_s, val_ratio=args.val_ratio,
                             seed=args.seed)
    # 速度の基準は学習側だけから、余裕を足して決める（`samples.train_speed_ref`。レビュー B-14）
    speed_ref = args.speed_ref if args.speed_ref > 0 else S.train_speed_ref(train_s)
    if not train_s:
        print("学習側に1件も振り分けられませんでした（データが短すぎます）", file=sys.stderr)
        return 2
    if not val_s:
        print("# 警告: 検証データが0件です（記録が短い）。val_mae は nan になり、"
              "最後のエポックを best.pt にします", file=sys.stderr)

    fx_px, fx_px_left = cal.fx_px, cal.fx_px_left
    crop_x = margin_for(args.yaw_aug_deg, max(fx_px, fx_px_left)) / src_w
    body_mask = ensure_body_mask(args.frames, [s.path for s in used])
    body_mask_left = ensure_body_mask(args.frames, [S.left_path(s.path) for s in used],
                                      BODY_MASK_LEFT_NAME)
    mask_note = (f"車体マスク 右 {body_mask.mean() * 100:.1f}%・左 {body_mask_left.mean() * 100:.1f}%"
                 f"  fx(左)={fx_px_left:.1f}px")
    print(f"# 向きの拡張: ±{args.yaw_aug_deg:g}°  k={args.yaw_aug_k:g}  fx={fx_px:.1f}px  "
          f"左右の切り落とし {crop_x * 100:.1f}%  {mask_note}")

    common = dict(size=(w, h), max_steer=max_steer, speed_ref=speed_ref, crop_x=crop_x)
    train_ds = DriveDataset(train_s, augment=True, flip=not args.no_flip,
                            yaw_max_deg=args.yaw_aug_deg, yaw_k=args.yaw_aug_k, fx_px=fx_px,
                            body_mask=body_mask, photo_strength=args.photo_aug,
                            fx_px_left=fx_px_left, body_mask_left=body_mask_left, **common)
    val_ds = DriveDataset(val_s, augment=False, **common)
    if args.balance > 0:
        weights = S.balance_weights([S.steer_norm(s, max_steer) for s in train_s],
                                    alpha=args.balance)
        sampler = WeightedRandomSampler(weights, num_samples=len(train_s), replacement=True)
        train_loader = DataLoader(train_ds, batch_size=args.batch_size, sampler=sampler)
    else:
        train_loader = DataLoader(train_ds, batch_size=args.batch_size, shuffle=True)
    val_loader = DataLoader(val_ds, batch_size=max(1, args.batch_size), shuffle=False)

    device = pick_device()
    print(f"# device: {device}  学習 {len(train_s)}件 / 検証 {len(val_s)}件  "
          f"max_steer={max_steer:.3f}rad  speed_ref={speed_ref:.2f}m/s")

    model = DriveRegressionModel(pretrained=not args.no_pretrained).to(device)
    # weight_decay=0 の AdamW は Adam と同じ更新（`make_optimizer`）。以前の Adam と学習結果は変わらない
    optimizer = make_optimizer(model.parameters(), lr=args.lr)

    args.out.mkdir(parents=True, exist_ok=True)
    config = {
        "input_size": [w, h],
        "preproc_version": PREPROC_VERSION_STEREO,
        "cams": list(STEREO_CAMS),
        "crop_x": crop_x, "yaw_aug_deg": args.yaw_aug_deg, "yaw_aug_k": args.yaw_aug_k,
        "fx_px": fx_px, "fx_px_left": fx_px_left, "photo_aug": args.photo_aug,
        "max_steer": max_steer, "speed_ref": speed_ref,
        "steer_link": list(cal.steer_link),
        "calib_assumed": cal.assumed,                   # 今の vehicle.toml で補った記録（--assume-current-calib）
        # 検証に回した記録（記録単位の分割。1本だけのときは None でかたまり単位。`eval_model.split_of`）
        "val_sources": val_sources,
        # 学習したときの除外区間（`eval_model.split_of` が今の除外と食い違っていないか確かめる）
        "exclusions_sha": S.exclusions_sha(S.load_exclusions(args.frames)),
        "block_s": args.block_s, "val_ratio": args.val_ratio, "seed": args.seed,
        "balance": args.balance, "speed_weight": args.speed_weight,
        "flip": not args.no_flip, "epochs": args.epochs,
        "n_train": len(train_s), "n_val": len(val_s),
        # 学習に使った記録。後から追加された記録を評価で「train」と誤表示しないための印
        # （`eval_model.split_of`）
        "train_sources": sorted({s.source_mcap for s in used}),
    }

    def write_config(**extra) -> None:
        (args.out / "train_config.json").write_text(json.dumps({**config, **extra}, indent=2))

    # **学習の前に書く。** 途中で止めても best.pt は残るので、そのとき
    # エクスポート（解像度と正規化基準をここから読む）ができるようにしておく
    write_config()

    tracker = BestTracker("min")
    reset_best(args.out)          # 前の run の best.pt を残さない（全エポック NaN のとき取り違える）
    t0 = time.time()
    for epoch in range(1, args.epochs + 1):
        loss = train_one_epoch(model, train_loader, optimizer, device, args.speed_weight)
        mae, speed_mae = evaluate(model, val_loader, device)
        # `ml_common/epoch_log.py` は `loss=` の直後の `val_mae=` を読む。
        # 項目を足すときは後ろに足す
        print(f"epoch {epoch:3d}/{args.epochs}  loss={loss:.4f}  val_mae={mae:.4f}"
              f"  val_speed_mae={speed_mae:.4f}"
              f"  ({math.degrees(mae * max_steer):.1f}deg, {speed_mae * speed_ref:.2f}m/s,"
              f" {time.time() - t0:.0f}s)", flush=True)
        score = mae + args.speed_weight * speed_mae
        if val_s and tracker.update(score, (mae, speed_mae)):
            torch.save(model.state_dict(), args.out / "best.pt")

    if not val_s:
        torch.save(model.state_dict(), args.out / "best.pt")
    torch.save(model.state_dict(), args.out / "last.pt")
    if ensure_best(args.out):
        print("!! 検証の値が全エポックで NaN だった。最後のエポックを best.pt にする", file=sys.stderr)
    best = tracker.info or (math.nan, math.nan)
    write_config(best_val_mae=best[0], best_val_speed_mae=best[1])
    print(f"# 完了。最良 val_mae={best[0]:.4f}  val_speed_mae={best[1]:.4f} → {args.out}/best.pt")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
