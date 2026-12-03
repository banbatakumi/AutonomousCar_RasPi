# CLAUDE.md（surge_mk2）

自律走行ミニカー **SURGE Mark.2** の Raspberry Pi 5 側プログラム。
リポジトリ全体の位置づけは [`../CLAUDE.md`](../CLAUDE.md) を参照（V1 の `robotcar/` とは独立）。

## 車体ハードウェア（一言）

- **駆動**: 後輪左右独立ダイレクトドライブ BLDC（トルクモード、TC・トルクベクタリングは STM32 内で完結）
- **バッテリー**: 駆動系と制御系でそれぞれNi-MH(8C, 1600mAh)のバッテリを使用している
- **ステアリング**: BLDC 1個、**位置モード**（サーボではない）。モータ角→路面舵角は線形ではない（中立付近の比 0.5＋同定した3次の換算を STM32 が掛ける。`[control]` の `steer_link_*`）
- **車速計測**: 前輪左右のアナログ絶対角エンコーダ（分解能粗く、加速度の微分には使えない）
- **IMU**: MPU6050（6軸、地磁気無し → 絶対方位は出ない）
- **LiDAR**: LD06（10Hz回転・裏向き実装で点群は鏡像、`ScanAssembler` が戻す）
- **カメラ**: CSI×2（`picamera2`）。前方に左右2台のステレオ（右が主カメラ・基線 75mm。`docs/stereo_plan.md`）。前後配置は 2026-11-13 にやめ、コードからも消した
- **超音波**: 前後×2（実質20Hz上限）
- **制御ボード**: STM32F446RE（制御ループ 2kHz・テレメトリ 100Hz のリアルタイム制御）
- **上位計算機**: Raspberry Pi 5（RP1 チップのため `RPi.GPIO` 不可 → `gpiozero` + `lgpio`）

詳細な仕様・制約（据え切り過熱、電源2系統、GPIO6ハートビート等）は
**必ず** [`docs/system_overview.md` §2 ハードウェア](docs/system_overview.md#2-ハードウェア) を参照する。
ここに数値を複製しない（複製すると片方が古くなる）。

## ドキュメントの索引（どれが何の正か）

| 知りたいこと | 見るファイル |
|---|---|
| システム全体・なぜその設計にしたか | [`docs/system_overview.md`](docs/system_overview.md)（構成・プロセスとトピック・安全・自動運転・GUI・記録・シム。数値は持たずリンクする） |
| 今どこまで進んだか・実測値 | [`PROGRESS.md`](PROGRESS.md)（冒頭の「現在の状態」が正） |
| どう直して実機/シムに反映するか | [`docs/development.md`](docs/development.md) |
| UART プロトコルの数値仕様 | [`docs/uart_protocol.md`](docs/uart_protocol.md)（唯一の定義は `raspi/proto/protocol.toml`） |
| STM32 側の実装仕様 | [`docs/stm32_interface.md`](docs/stm32_interface.md) |
| 補助 GUI（シム・校正・SLAM 再処理・走行サマリ・ml 系）を起動したい | `launcher.command`（`tools/launcher.py`） |
| シミュレータの使い方・ベンチ（`sim.bench`・`sim.slam_bench`） | [`sim/README.md`](sim/README.md) |
| GUI のコード地図 | [`gui/README.md`](gui/README.md) |
| 車両パラメータ（幾何・質量・動特性） | `config/vehicle.toml`（全ノードがここだけを見る） |
| 制御の定数がどこから来た数字か（物理・同定・式・方針・経験則） | [`docs/control_constants.md`](docs/control_constants.md)（ファームへの写しは `tools/fwsim/tests/test_fw_constants.py` が突き合わせる） |
| 車両を校正したい（エンコーダ・ステア・遅延・車速制御・TC/ABS・カメラ・車速 KF）・その値の意味 | [`docs/calibration.md`](docs/calibration.md)（試験 `raspi/auto/calib_*`、解析 `tools/calib`、GUI は launcher の「車両の校正」）。値は `config/vehicle.toml`（io_node が `[control]` を STM32 へ送る） |
| STM32 の制御をホストで回して比べたい | `tools/fwsim`（ファームをそのままコンパイルして車のモデルと閉ループ。`python -m tools.fwsim.bench`） |
| 矢印信号の YOLO を作りたい（記録からの画像抽出・ラベル付け・学習・ONNX 書き出し） | `ml_arrow_yolo/app.py`（launcher の「学習」→「ml_arrow_yolo」）。車での使い方は `raspi/nodes/arrow_signal_node.py` のモジュール docstring |
| 前方ステレオ視（同期・校正・照合・残りの段階） | [`docs/stereo_plan.md`](docs/stereo_plan.md)（取付・校正値は `config/vehicle.toml` の `[sensors.cam_front]`・`[sensors.cam_left]`・`[sensors.stereo]`） |
| 大会出場に向けて何をすべきか | [`docs/competition_plan.md`](docs/competition_plan.md) |
| 他車の追い抜き（追跡・予測・計画）と、toyota2 で何倍の相手まで抜けるか | [`docs/overtake.md`](docs/overtake.md) |
| 未対処のバグ・STM32⇔Pi の認識差・改善候補（2026-11-17 の横断レビュー） | [`docs/review_2026_11_17.md`](docs/review_2026_11_17.md)（時点の記録。対策を入れたら項目を消す） |
| コードの技術的負債（重複・巨大ファイル・書き方の不一致。2026-11-18 の棚卸し） | [`docs/techdebt_2026_11_18.md`](docs/techdebt_2026_11_18.md)（時点の記録。対策を入れたら項目を消す） |
| slam2d 系の複雑化（二重の仕組み・使われない設定・場当たりの状態）と、障害物を静的に扱う案の A/B（2026-12-01） | [`docs/review_2026_12_01_slam2d.md`](docs/review_2026_12_01_slam2d.md)（時点の記録。対策を入れたら項目を消す） |
| 公開用の技術解説サイト（GitHub Pages） | 別リポジトリ [`surge-mk2`](https://github.com/banbatakumi/surge-mk2)（`~/GitHub/surge-mk2`、Zensical。公開先 https://banbatakumi.github.io/surge-mk2/）。**数値の正は持たない**ので、コードを変えたら「このサイトについて」の見直し表に従って該当ページを見直す |
| 過去の経緯（旧 PROGRESS・監査報告・コードレビュー） | `docs/archive/`（**陳腐化。ユーザーが求めない限り読まない・根拠にしない**） |

## 新規開発方針

- **設計から新規に作り直す方針。** 旧シミュレータ（`surge_sim/` `surge_sim_v2/`）は削除済み。
  タグ `v1-sim-archive` に残っているが、**ユーザーの明示的な指示がない限り参照・復元・流用しない**
  （設計をやり直すのが目的のため）。
