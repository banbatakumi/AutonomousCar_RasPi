"""ml_lidar/export_onnx_rl.py — 学習済みPPO方策をONNX化する。

    .venv/bin/python -m ml_lidar.export_onnx_rl --model ml_lidar/runs/v1/eval/best_model.zip --name v1

`models/e2e_lidar/<name>.onnx` ＋ 同名`.json`（`fov_deg`/`max_range`/`max_steer`/
`max_speed`/`steer_rate_max_rad_s`。`raspi/auto/e2e_lidar.py`が読む契約）を書き出す。`in_dim`はJSONに
書かない——`e2e_lidar.py`はONNXグラフ自身のshapeから読む契約になっている
（同ファイルの`_load_from_path()`コメント参照）。

`max_steer`・`steer_link`（舵角の数値の意味）は、**run の `env_config.json` に `train_rl.py` が記録した学習時の値**を
そのまま使う（今の `config/vehicle.toml` は見ない。2026-12-08 のレビュー B-12）。`--max-steer`・`--steer-link` で
上書きしたとき・記録の無い古い run で今の `vehicle.toml` を使うときだけ警告する。

書き出しは `ml_common.onnx_export.export`（opset 18・`external_data=False`。他の系統と同じ設定）。

## 入出力パリティ検証（保存前に必ず通す）

書き出したONNXモデルを`onnxruntime`でロードし直し、ランダムな観測をいくつも通して
PyTorch側（SB3のpolicy → 決定論的action、`[-1,1]`クリップ込み）の出力と最大絶対誤差を
比較する。**一致しなければ保存を中止する**——過去の落とし穴チェックリスト
「アクションの符号・単位・クリップ位置の不一致」「ONNX変換後の入出力不一致」を
ここで機械的に潰す。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ML_LIDAR_DIR = Path(__file__).resolve().parent
REPO_ROOT = ML_LIDAR_DIR.parent
sys.path.insert(0, str(REPO_ROOT))

import numpy as np  # noqa: E402
import torch as th  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402
from torch import nn  # noqa: E402

from ml_common import onnx_export  # noqa: E402
from raspi.core.vehicle import Vehicle  # noqa: E402
from sim.vehicle import VehicleSpec  # noqa: E402

from ml_lidar.env import EnvConfig  # noqa: E402
from ml_lidar.eval_stats import find_env_config, find_env_config_path  # noqa: E402

__all__ = ["PolicyONNXWrapper", "export_model", "check_parity", "steer_contract", "parse_args", "main"]

DEFAULT_MODELS_DIR = REPO_ROOT / "models" / "e2e_lidar"
_PARITY_TOL = 1e-4
_PARITY_SAMPLES = 200


class PolicyONNXWrapper(nn.Module):
    """SB3の`ActorCriticPolicy`から、決定論的行動（`[-1,1]`クリップ込み）だけを出す薄いラッパー。

    `model.predict(deterministic=True)`は内部で`distribution.mode()`（未クリップの
    ガウス平均——`squash_output=False`が既定のためtanhは掛からない）→`np.clip`という
    経路を通る（`stable_baselines3.common.policies.BasePolicy.predict`のソース確認済み）。
    ここではその経路をそのままONNXへトレースする。
    """

    def __init__(self, policy) -> None:
        super().__init__()
        if not policy.share_features_extractor:
            raise NotImplementedError(
                "share_features_extractor=False のpolicyは未対応（train_rl.pyは既定のTrueのまま使う）")
        self.features_extractor = policy.features_extractor
        self.mlp_extractor = policy.mlp_extractor
        self.action_net = policy.action_net

    def forward(self, obs: th.Tensor) -> th.Tensor:
        features = self.features_extractor(obs)
        latent_pi = self.mlp_extractor.forward_actor(features)
        mean_actions = self.action_net(latent_pi)
        return th.clamp(mean_actions, -1.0, 1.0)


def export_model(model: PPO, out_path: Path) -> None:
    policy = model.policy
    policy.set_training_mode(False)
    wrapper = PolicyONNXWrapper(policy).eval()

    obs_dim = int(model.observation_space.shape[0])
    dummy = np.zeros((1, obs_dim), dtype=np.float32)
    # opset・external_data=False（既定だと重みが `.<name>.tmp.onnx.data` という別ファイルに出て、rename した
    # <name>.onnx がそれに依存して壊れる）は共通部品にまとめてある
    onnx_export.export(wrapper, dummy, out_path, input_names=("obs",), output_names=("action",))


def check_parity(model: PPO, onnx_path: Path, *, n_samples: int = _PARITY_SAMPLES,
                 tol: float = _PARITY_TOL, seed: int = 0) -> float:
    import onnxruntime as ort

    wrapper = PolicyONNXWrapper(model.policy).eval()
    obs_space = model.observation_space
    rng = np.random.default_rng(seed)

    session = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    input_name = session.get_inputs()[0].name

    max_diff = 0.0
    for _ in range(n_samples):
        obs = rng.uniform(obs_space.low, obs_space.high).astype(np.float32)
        with th.no_grad():
            torch_out = wrapper(th.from_numpy(obs[None, :])).numpy()
        onnx_out = session.run(None, {input_name: obs[None, :]})[0]
        max_diff = max(max_diff, float(np.max(np.abs(torch_out - onnx_out))))
    if max_diff > tol:
        raise RuntimeError(f"ONNX入出力パリティ検証に失敗: 最大誤差 {max_diff:.2e} > 許容 {tol:.2e}")
    return max_diff


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ml_lidar PPOモデルをONNX化する")
    p.add_argument("--model", required=True, type=Path)
    p.add_argument("--name", required=True, help="`models/e2e_lidar/<name>.onnx`の<name>")
    p.add_argument("--models-dir", type=Path, default=DEFAULT_MODELS_DIR)
    # env_config.jsonが見つからないときのフォールバック既定値（train_rl.pyと同じ）
    p.add_argument("--fov-deg", type=float, default=270.0)
    p.add_argument("--max-range", type=float, default=10.0)
    p.add_argument("--max-speed", type=float, default=2.0)
    p.add_argument("--steer-rate-max-rad-s", type=float, default=1.0,
                   help="[rad/s] train_rl.pyの--steer-rate-max-rad-sと同じ(v13、"
                        "env_config.jsonが見つからない場合のフォールバック)")
    p.add_argument("--max-steer", type=float, default=None,
                   help="契約 JSON の max_steer [rad] を上書きする（警告を出す）。省略は run の env_config.json に "
                        "記録した学習時の値（記録の無い古い run だけ今の config/vehicle.toml）")
    p.add_argument("--steer-link", type=float, nargs=2, default=None, metavar=("GAIN", "CUBIC"),
                   help="契約 JSON の steer_link（STM32 のステアのリンクの換算）を上書きする（警告を出す）。省略は "
                        "run の env_config.json に記録した学習時の値（記録の無い古い run だけ今の config/vehicle.toml）。"
                        "★2026-10-08 より前の vehicle.toml（max_steer 0.524）で学習した記録の無い run は "
                        "`--steer-link 1 0` を付けること★")
    return p.parse_args(argv)


def steer_contract(env_config_json: Path | None, max_steer_cli: float | None,
                   steer_link_cli: list[float] | None) -> tuple[float, list[float], list[str]]:
    """契約に書く `(max_steer, steer_link, 警告)`。run の `env_config.json` の学習時の値が正で、CLI で上書きしたとき・
    記録の無い古い run で今の `vehicle.toml` を使うときだけ警告する（モジュール docstring）。"""
    data: dict = {}
    if env_config_json is not None and env_config_json.exists():
        try:
            data = json.loads(env_config_json.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            data = {}
    warns: list[str] = []
    if max_steer_cli:
        max_steer = float(max_steer_cli)
        rec = data.get("max_steer")
        warns.append(f"max_steer を --max-steer {max_steer:g} で上書きする（学習時の記録: "
                     f"{'無し' if rec is None else f'{float(rec):g}'}）。学習時と違えば舵角の意味がずれる")
    elif "max_steer" in data:
        max_steer = float(data["max_steer"])
    else:
        max_steer = float(VehicleSpec.load().max_steer)
        warns.append(f"この run は max_steer を記録していない。今の vehicle.toml の {max_steer:g} を契約に書く")
    if steer_link_cli:
        steer_link = [float(v) for v in steer_link_cli]
        rec = data.get("steer_link")
        warns.append(f"steer_link を --steer-link {steer_link} で上書きする（学習時の記録: {rec if rec else '無し'}）。"
                     "学習時と違えば舵角の意味がずれる")
    elif data.get("steer_link") is not None and len(data["steer_link"]) == 2:
        steer_link = [float(v) for v in data["steer_link"]]
    else:
        steer_link = [float(v) for v in Vehicle.load().steer_link]
        warns.append(f"この run は steer_link を記録していない。今の vehicle.toml の {steer_link} を契約に書く")
    return max_steer, steer_link, warns


def main(argv: list[str] | None = None) -> None:
    args = parse_args(argv)
    cfg = find_env_config(args.model)
    if cfg is None:
        print(f"!! {args.model} の近くにenv_config.jsonが見つからない。CLI既定値にフォールバックする",
             file=sys.stderr)
        cfg = EnvConfig(fov_deg=args.fov_deg, max_range=args.max_range,
                        max_speed=args.max_speed,
                        steer_rate_max_rad_s=args.steer_rate_max_rad_s)
    # 最大舵角・舵角の数値の意味（`raspi/auto/e2e_lidar.py` が今の車の路面舵角へ直すのに使う）は
    # EnvConfig の外で、train_rl.py が env_config.json に学習時の値を記録している。それをそのまま契約に書く
    max_steer, steer_link, warns = steer_contract(find_env_config_path(args.model), args.max_steer, args.steer_link)
    for w in warns:
        print(f"!! {w}", file=sys.stderr)

    model = PPO.load(str(args.model), device="cpu")

    args.models_dir.mkdir(parents=True, exist_ok=True)
    tmp_path = args.models_dir / f".{args.name}.tmp.onnx"
    final_path = args.models_dir / f"{args.name}.onnx"
    json_path = args.models_dir / f"{args.name}.json"

    export_model(model, tmp_path)
    try:
        max_diff = check_parity(model, tmp_path)
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise
    print(f"入出力パリティ OK（最大誤差 {max_diff:.2e}）")

    tmp_path.replace(final_path)
    json_path.write_text(json.dumps({
        "fov_deg": cfg.fov_deg,
        "max_range": cfg.max_range,
        "max_steer": max_steer,
        "max_speed": cfg.max_speed,
        "steer_rate_max_rad_s": cfg.steer_rate_max_rad_s,
        "steer_link": steer_link,
        "dt": cfg.dt,                    # [s] 学習時の決定周期（推論側は0.10±0.02外を拒否）
        "steer_tau": cfg.steer_tau,      # [s] 学習時の舵の一次遅れ時定数
    }, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"→ {final_path}\n→ {json_path}")


if __name__ == "__main__":
    main()
