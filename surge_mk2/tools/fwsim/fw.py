"""ファーム（`MainF446RE_V3`）の `src/control` をホストでコンパイルして呼び出す。

ファームのリポジトリは既定でこのリポジトリの隣（`../AutonomousCar/Program/MainF446RE_V3`）。
違う場所なら環境変数 `SURGE_FW_DIR` で指す。`host/host_sim.c`（車両モデルと閉ループの本体）と
`host/shim/`（HAL に触る部分の差し替え）は常に作業ツリーのものを使い、`src/control` と
`lib/` だけを作業ツリーか指定のコミット（`git_ref`）から取る——コミット済みのロジックと
書きかけのロジックを同じ車両モデルで比べるため。
"""

from __future__ import annotations

import ctypes
import hashlib
import os
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from raspi.core.control_params import DEFAULT_TOML, load_control_params  # noqa: E402

__all__ = ["FW_DIR", "HAVE_CC", "REQUIRE_FW", "fw_has", "skip_unless_fw", "build_shared", "c_sizeof", "ParamSpec", "param_table", "Firmware", "Session", "HostPlant", "HostConfig",
           "IN", "OUT", "ABI"]

REPO_ROOT = Path(__file__).resolve().parents[2]
FW_DIR = Path(os.environ.get("SURGE_FW_DIR",
                             REPO_ROOT.parent.parent / "AutonomousCar" / "Program" / "MainF446RE_V3"))

#: C コンパイラ（ファームの C を共有ライブラリにするのに要る）
HAVE_CC = shutil.which("cc") is not None

#: `SURGE_REQUIRE_FW=1` なら、ファームが無いときに**飛ばさず失敗させる**（CI 用）。
#: 飛ばすと緑のまま「ファームの写しの照合」が一度も走らない（2026-12-08 のレビュー C-5）
REQUIRE_FW = os.environ.get("SURGE_REQUIRE_FW", "") == "1"


def fw_has(*rel: str) -> bool:
    """ファームの作業ツリーに `rel`（FW_DIR からの相対パス）が全部あり、cc もあるか。"""
    return HAVE_CC and all((FW_DIR / r).exists() for r in rel)


def skip_unless_fw(*rel: str):
    """ファームが無ければテストを飛ばす `unittest.skipUnless`。`SURGE_REQUIRE_FW=1` なら収集の時点で失敗させる。"""
    import unittest
    ok = fw_has(*rel)
    if not ok and REQUIRE_FW:
        raise RuntimeError(f"SURGE_REQUIRE_FW=1 なのにファームか cc が無い（{FW_DIR}: {', '.join(rel)}）")
    return unittest.skipUnless(ok, f"ファーム（{FW_DIR}）か cc が無い: {', '.join(rel)}")


_BUILD_DIR: Path | None = None


def _build_dir() -> Path:
    """テスト用の共有ライブラリを置く一時ディレクトリ（プロセス終了時に消す）。"""
    global _BUILD_DIR
    if _BUILD_DIR is None:
        import atexit
        _BUILD_DIR = Path(tempfile.mkdtemp(prefix="surge_fwlib."))
        atexit.register(shutil.rmtree, _BUILD_DIR, True)
    return _BUILD_DIR


def build_shared(name: str, sources: list[str], include: str = "src/control", *,
                 includes: tuple[str, ...] = (), host_sources: tuple[Path, ...] = (),
                 host_includes: tuple[Path, ...] = ()) -> ctypes.CDLL:
    """ファームの C（FW_DIR からの相対パス）を共有ライブラリにして読む。

    :param includes: `include` に足すファームのヘッダの場所（FW_DIR からの相対）
    :param host_sources: このリポジトリ側の C（差し替えの関数。`tools/fwsim/vehicle_host`）
    :param host_includes: このリポジトリ側のヘッダの場所。**ファームのものより先に探す**（HAL の差し替え）
    """
    out = _build_dir() / f"lib{name}.so"
    subprocess.run(["cc", "-O2", "-shared", "-fPIC", *[f"-I{d}" for d in host_includes],
                    f"-I{FW_DIR / include}", *[f"-I{FW_DIR / d}" for d in includes],
                    *map(str, host_sources), *[str(FW_DIR / s) for s in sources], "-o", str(out), "-lm"],
                   check=True)
    return ctypes.CDLL(str(out))


def c_sizeof(header: str, *types: str, include: str = "src/control") -> dict[str, int]:
    """ファームのヘッダの型の `sizeof`。手書きの ctypes 構造体の並びが C とずれていないかの照合に使う。"""
    src = _build_dir() / f"sizeof_{abs(hash((header, types)))}.c"
    lines = [f'#include "{header}"', "#include <stdio.h>", "int main(void) {"]
    lines += [f'  printf("{t} %zu\\n", sizeof({t}));' for t in types]
    lines += ["  return 0;", "}"]
    src.write_text("\n".join(lines) + "\n", encoding="utf-8")
    exe = src.with_suffix("")
    subprocess.run(["cc", f"-I{FW_DIR / include}", str(src), "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    return {k: int(v) for k, v in (ln.split() for ln in out.splitlines())}


#: `host/host_sim.c` の HOST_SIM_ABI
ABI = 9

#: 入力の列（`host_sim.c` の enum と同じ並び）
IN = {name: i for i, name in enumerate(
    ("mode", "value", "accel_limit", "steer", "mu_left", "mu_right", "test_moment", "front_scale"))}
#: 出力の列
OUT = {name: i for i, name in enumerate(
    ("t", "speed", "wheel_left", "wheel_right", "yaw_rate", "cmd_left", "cmd_right",
     "force_left", "force_right", "kappa_left", "kappa_right", "tc_limit_left", "tc_limit_right",
     "abs_limit", "yaw_target", "fw_speed", "fw_slip_left", "fw_slip_right", "flags", "distance",
     "torque_left", "torque_right", "accel", "fw_rear_left", "fw_rear_right", "fw_yaw_rate",
     "front_odom", "fw_accel_bias", "fw_kf_gated",
     "fw_nis_dist", "fw_nis_accel", "fw_ac_dist", "fw_ac_accel",
     "front_raw_left", "front_raw_right", "front_odom_left", "front_odom_right"))}

MODE_SPEED, MODE_TORQUE, MODE_BRAKE, MODE_DISARM = 0, 1, 2, 3
#: 車速指令＋ローンチコントロールの要求（`COMMAND.flags2` の LAUNCH）。持たない古いファームでは
#: ただの車速指令
MODE_SPEED_LAUNCH = 4
FLAG_TC, FLAG_ABS, FLAG_TV, FLAG_LIFT, FLAG_LAUNCH = 1, 2, 4, 8, 16


class HostPlant(ctypes.Structure):
    """`host_sim.c` の HostPlant（車両モデルのパラメータ）。並びを変えたら ABI を上げる。"""

    _fields_ = [(n, ctypes.c_double) for n in (
        "mass_kg", "wheel_inertia_kgm2", "wheel_friction_nm", "wheel_damping_nms",
        "rolling_decel_m_s2",
        "mu", "fz_static_n", "load_transfer", "lateral_transfer", "rear_lateral_share",
        "tyre_b", "tyre_c", "slip_speed_floor_m_s",
        "md_delay_s", "md_tau_s", "md_brake_fade_rad_s", "md_speed_tau_s",
        "yaw_inertia_kgm2", "yaw_damping", "steer_gain", "steer_gain_cubic",
        "lateral_accel_max_m_s2",
        "front_noise_rad_s", "rear_noise_rad_s", "gyro_noise_rad_s", "gyro_tau_s",
        "gyro_bias_rad_s", "front_scale_error", "front_ripple")] + [("seed", ctypes.c_uint32), ("reserved", ctypes.c_uint32),
        # reserved bit3: 前輪エンコーダの真の特性 [左 lo, hi, h1s, h1c, h2s, h2c, 右 …] と出力のノイズ
        ("enc_true", ctypes.c_double * 12), ("front_adc_noise", ctypes.c_double)]


class HostConfig(ctypes.Structure):
    _fields_ = [("dt_s", ctypes.c_double), ("substeps", ctypes.c_int32),
                ("tc_enabled", ctypes.c_int32), ("abs_enabled", ctypes.c_int32),
                ("wheel_lift_guard_enabled", ctypes.c_int32), ("tv_enabled", ctypes.c_int32),
                ("imu_ready", ctypes.c_int32), ("initial_speed_m_s", ctypes.c_double)]


class _HostParam(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint16), ("value", ctypes.c_float)]


@dataclass(frozen=True)
class ParamSpec:
    """`control_params.h` の表の1行。"""

    name: str
    id: int
    default: float
    lo: float
    hi: float


_ROW = re.compile(r"X\(\s*(\w+)\s*,\s*(0x[0-9A-Fa-f]+)\s*,\s*([-\d.eE]+)f?\s*,\s*([-\d.eE]+)f?\s*,"
                  r"\s*([-\d.eE]+)f?\s*\)")


def param_table(fw_dir: Path | None = None) -> dict[str, ParamSpec]:
    """`src/control/control_params.h` の表（名前 → 仕様）。ファームが唯一の定義。"""
    text = ((fw_dir or FW_DIR) / "src" / "control" / "control_params.h").read_text(encoding="utf-8")
    body = text[text.index("#define CONTROL_PARAM_TABLE(X)"):text.index("typedef struct")]
    out = {}
    for m in _ROW.finditer(body):
        out[m.group(1)] = ParamSpec(m.group(1), int(m.group(2), 16), float(m.group(3)),
                                    float(m.group(4)), float(m.group(5)))
    if not out:
        raise RuntimeError("control_params.h の表が読めません")
    return out


_SOURCES = ("src/control/drive.c", "src/control/torque_vectoring.c", "src/control/control_params.c",
            "src/control/speed_kf.c", "src/control/encoder_direction.c")
_INCLUDES = ("lib/pid", "lib/filter", "lib/mymath", "src/control")
#: `host/shim` と同じく**常に作業ツリーから**取るヘッダ（車両モデル `host_sim.c` とシムが使う。比べる相手の
#: 古いコミットには無いことがある）
_HOST_INCLUDES = ("lib/encoder_cal",)


def _cache_dir() -> Path:
    d = Path(tempfile.gettempdir()) / "surge_ctrl_tune"
    d.mkdir(exist_ok=True)
    return d


def _export_ref(git_ref: str) -> Path:
    """`git_ref` の `src/control` と `lib/` を一時ディレクトリへ取り出す。"""
    sha = subprocess.run(["git", "-C", str(FW_DIR), "rev-parse", git_ref], check=True,
                         capture_output=True, text=True).stdout.strip()
    dst = _cache_dir() / f"tree_{sha[:16]}"
    if not dst.exists():
        # 取り出しが途中で落ちると壊れたツリーが残り、次から黙って使われるので、別名で作ってから置く
        work = Path(tempfile.mkdtemp(dir=_cache_dir(), prefix=f"tree_{sha[:16]}."))
        prefix = subprocess.run(["git", "-C", str(FW_DIR), "rev-parse", "--show-prefix"], check=True,
                                capture_output=True, text=True).stdout.strip()
        tar = subprocess.run(["git", "-C", str(FW_DIR), "archive", sha, "src/control", *_INCLUDES[:3]],
                             check=True, capture_output=True).stdout
        subprocess.run(["tar", "-x", "-C", str(work)], input=tar, check=True)
        if prefix and (work / prefix).exists():     # archive がリポジトリ根からのパスで出した場合
            for child in (work / prefix).iterdir():
                child.rename(work / child.name)
        try:
            work.rename(dst)
        except OSError:                             # 別のプロセスが先に置いた
            shutil.rmtree(work, ignore_errors=True)
    return dst


def _build(tree: Path, extra_defines: tuple[str, ...] = ()) -> Path:
    host = FW_DIR / "host"
    srcs = [host / "host_sim.c"] + [tree / s for s in _SOURCES if (tree / s).exists()]
    has_params = (tree / "src/control/control_params.c").exists()
    has_launch = "Drive_SetLaunch" in (tree / "src/control/drive.h").read_text(encoding="utf-8")
    # キャッシュの鍵は、コンパイルに入るものすべて（ソース・取り込むヘッダ——`lib/` の PID・フィルタは
    # ヘッダだけの実装——と、コンパイルの引数）。どれか1つでも漏らすと、直したのに古いライブラリを使う
    headers = [f for d in ((host / "shim"), *(FW_DIR / inc for inc in _HOST_INCLUDES), *(tree / inc for inc in _INCLUDES))
               for f in sorted(d.glob("*.h"))]
    has_speed_kf = "Drive_GetAccelBiasKf" in (tree / "src/control/drive.h").read_text(encoding="utf-8")
    defines = [*(["-DHOST_FW_HAS_CONTROL_PARAMS"] if has_params else []),
               *(["-DHOST_FW_HAS_LAUNCH"] if has_launch else []),
               *(["-DHOST_FW_HAS_SPEED_KF"] if has_speed_kf else []),
               *extra_defines]
    flags = ["-O2", "-shared", "-fPIC"]
    digest = hashlib.sha256(" ".join(flags + defines).encode())
    for f in srcs + headers:
        digest.update(str(f.relative_to(tree) if f.is_relative_to(tree) else f.name).encode())
        digest.update(f.read_bytes())
    ext = "dylib" if sys.platform == "darwin" else "so"
    lib = _cache_dir() / f"host_sim_{digest.hexdigest()[:16]}.{ext}"
    if not lib.exists():
        tmp = lib.with_suffix(f".{os.getpid()}.tmp")
        cmd = ["cc", *flags, f"-I{host / 'shim'}", *[f"-I{FW_DIR / inc}" for inc in _HOST_INCLUDES],
               *[f"-I{tree / inc}" for inc in _INCLUDES], *defines,
               *map(str, srcs), "-lm", "-o", str(tmp)]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            tmp.unlink(missing_ok=True)
            raise RuntimeError(f"ファームのホスト向けコンパイルに失敗:\n{r.stderr}")
        os.replace(tmp, lib)          # 書きかけのライブラリを別のプロセス（最適化の並列）に読ませない
    return lib


class Firmware:
    """ホストでコンパイルしたファームの制御。`git_ref` を渡すとそのコミットの `src/control`。"""

    def __init__(self, git_ref: str | None = None, extra_defines: tuple[str, ...] = ()) -> None:
        if not (FW_DIR / "host" / "host_sim.c").exists():
            raise FileNotFoundError(
                f"ファームのリポジトリが見つかりません: {FW_DIR}（環境変数 SURGE_FW_DIR で指定）")
        self.git_ref = git_ref
        tree = _export_ref(git_ref) if git_ref else FW_DIR
        # extra_defines: コンパイル時の定数の上書き（例 "-DSPEED_KF_SIGMA_S_M=0.0001f"）。調整値の掃引用
        self._lib = ctypes.CDLL(str(_build(tree, tuple(extra_defines))))
        self._lib.host_sim_run.restype = ctypes.c_int
        self._lib.host_sim_create.restype = ctypes.c_void_p
        self._lib.host_sim_free.argtypes = [ctypes.c_void_p]
        self._lib.host_sim_step.argtypes = [ctypes.c_void_p, ctypes.c_int,
                                            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double)]
        self._lib.host_sim_set_enables.argtypes = [ctypes.c_void_p] + [ctypes.c_int] * 4
        self._lib.host_sim_set_param.argtypes = [ctypes.c_void_p, ctypes.c_uint16, ctypes.c_float]
        if self._lib.host_sim_abi() != ABI or self._lib.host_sim_in_count() != len(IN) \
                or self._lib.host_sim_out_count() != len(OUT) \
                or self._lib.host_sim_plant_size() != ctypes.sizeof(HostPlant):
            raise RuntimeError("host_sim.c と tools/fwsim/fw.py の構造体・列の並びが合いません")
        #: このファームが調整パラメータ（`control_params.h`）を持つか（持たない古いコミットは定数）
        self.has_params = bool(self._lib.host_sim_has_params())
        self.params = param_table(tree) if self.has_params else {}

    def base_params(self) -> dict[str, float]:
        """`vehicle.toml` の値（Pi が STM32 へ送るのと同じもの）。ファームは既定値を持たず、これが唯一の出どころ。

        ファームの表にあって toml に無い項目はエラー。古いコミットのファームに無い項目は捨てる。
        """
        wanted = load_control_params(DEFAULT_TOML, strict=False)
        base = {k: v for k, v in wanted.items() if k in self.params}
        missing = [k for k in self.params if k not in base and k != "tv_test_moment_nm"]
        if missing:
            raise ValueError(f"vehicle.toml に調整パラメータが足りません: {', '.join(missing)}")
        return base

    def _kv(self, params: dict[str, float] | None):
        """`params`（省略可）を toml の値の上に重ねて、ファームへ渡す列にする。"""
        if not self.has_params:
            return (_HostParam * 0)()
        merged = {**self.base_params(), **(params or {})}
        unknown = set(merged) - set(self.params)
        if unknown:
            raise KeyError(f"ファームに無いパラメータ: {sorted(unknown)}")
        return (_HostParam * len(merged))(*[_HostParam(self.params[k].id, float(v))
                                            for k, v in merged.items()])

    def session(self, plant: HostPlant, config: HostConfig,
                params: dict[str, float] | None = None) -> "Session":
        """続きから進められるシミュレーション（planner を閉ループで回すとき）。"""
        return Session(self, plant, config, self._kv(params))

    def run(self, plant: HostPlant, config: HostConfig, inputs: np.ndarray,
            params: dict[str, float] | None = None) -> np.ndarray:
        """`inputs`（n×len(IN)）を入れて n×len(OUT) を返す。`params` は名前 → 値（`vehicle.toml` の値の上に重ねる。省略は toml のまま）。"""
        u = np.ascontiguousarray(inputs, dtype=np.float64)
        if u.ndim != 2 or u.shape[1] != len(IN):
            raise ValueError("inputs の形が違います")
        out = np.zeros((u.shape[0], len(OUT)))
        kv = self._kv(params)
        rc = self._lib.host_sim_run(
            ctypes.byref(plant), ctypes.byref(config), ctypes.c_int(u.shape[0]),
            u.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), kv, ctypes.c_int(len(kv)))
        if rc != 0:
            raise RuntimeError(f"host_sim_run が失敗しました（{rc}）")
        return out


class Session:
    """`Firmware.session()` が返す、続きから進められるシミュレーション1本。"""

    def __init__(self, fw: Firmware, plant: HostPlant, config: HostConfig, kv) -> None:
        self._fw = fw
        self._lib = fw._lib
        self._h = self._lib.host_sim_create(ctypes.byref(plant), ctypes.byref(config), kv,
                                            ctypes.c_int(len(kv)))
        if not self._h:
            raise RuntimeError("host_sim_create が失敗しました")
        self._enables = [config.tc_enabled, config.abs_enabled, config.wheel_lift_guard_enabled,
                         config.tv_enabled]

    def step(self, inputs: np.ndarray) -> np.ndarray:
        u = np.ascontiguousarray(inputs, dtype=np.float64)
        out = np.zeros((u.shape[0], len(OUT)))
        self._lib.host_sim_step(self._h, u.shape[0], u.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                                out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)))
        return out

    def set_enables(self, tc: bool | None = None, abs_: bool | None = None, lift: bool | None = None,
                    tv: bool | None = None) -> None:
        for i, v in enumerate((tc, abs_, lift, tv)):
            if v is not None:
                self._enables[i] = int(v)
        self._lib.host_sim_set_enables(self._h, *self._enables)

    def set_param(self, name: str, value: float) -> None:
        if self._lib.host_sim_set_param(self._h, self._fw.params[name].id, float(value)) != 0:
            raise KeyError(name)

    def close(self) -> None:
        if self._h:
            self._lib.host_sim_free(self._h)
            self._h = None

    def __del__(self) -> None:
        self.close()


@lru_cache(maxsize=4)
def firmware(git_ref: str | None = None) -> Firmware:
    return Firmware(git_ref)
