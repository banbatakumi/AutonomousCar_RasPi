# SURGE Mark.2

Raspberry Pi 5 を上位計算機に使う、自律走行ミニカー **SURGE Mark.2** のソフトウェアリポジトリです。

センサの取得、自己位置推定、経路計画、自動運転、遠隔操縦用 GUI、走行ログの記録・再生、Mac 上のシミュレーションまでを一体で開発しています。リアルタイム性と安全性が必要な低レベル制御は STM32 側で実行し、Raspberry Pi は認知と判断を担当します。

> **開発中のプロジェクトです。** 実車を動かす前に、必ず [システム全体像](docs/system_overview.md) と [開発ガイド](docs/development.md) を確認してください。現在の実装状況は [docs/PROGRESS.md](docs/PROGRESS.md) を参照してください。

## システム概要

```mermaid
flowchart LR
    PC[Mac / ブラウザ GUI]
    PI[Raspberry Pi 5\n認知・判断・通信]
    STM[STM32F446RE\nリアルタイム制御]
    HW[モータ・LiDAR・カメラ\nIMU・超音波・エンコーダ]

    PC <-->|WebSocket| PI
    PI <-->|UART + GPIO ハートビート| STM
    STM <--> HW
```

| 層 | 主な役割 |
| --- | --- |
| **STM32** | モータ制御、速度・舵角制御、トラクション制御、保護、安全停止 |
| **Raspberry Pi 5** | センサ統合、自己位置推定、経路計画、自動運転、UART/GPIO 通信、ログ記録 |
| **Mac / ブラウザ** | GUI、遠隔操縦、可視化、シミュレーション、解析・学習 |

実車とシミュレータでは、Raspberry Pi 側のコードをできるだけ共通化しています。シミュレータは STM32 との接続部分を仮想化するため、UART プロトコルや安全ゲートを含む上流の処理を Mac 上で検証できます。

## 主な機能

- 前方ステレオカメラ（左右2台）、LiDAR、IMU、超音波、車速センサの統合
- ラジコン操縦と自動運転の切り替え
- LiDAR ベースの自己位置推定・地図・経路走行
- WebSocket 経由の React + TypeScript GUI
- UART プロトコル、GPIO ハートビート、デッドマンによる安全停止
- `.sfl` / MCAP の走行ログ記録、再生、オフライン解析
- Mac 専用 2D シミュレータ
- カメラ・LiDAR 系の機械学習モデルの学習と評価

## リポジトリ構成

| パス | 内容 |
| --- | --- |
| [`raspi/`](raspi/) | Raspberry Pi 側のノード、通信、メッセージ、I/O、ナビゲーション、テスト |
| [`gui/`](gui/) | React + TypeScript + Vite の Web GUI |
| [`sim/`](sim/) | Mac 上で実車相当の上流コードを動かす 2D シミュレータ |
| [`slam2d/`](slam2d/) | 2D SLAM、地図生成、自己位置推定 |
| [`config/`](config/) | 車両パラメータ（`vehicle.toml`）、自動運転・走行設定の保存値、生成スクリプト |
| [`ml_cam_e2e/`](ml_cam_e2e/)、[`ml_e2e/`](ml_e2e/)、[`ml_stereo_e2e/`](ml_stereo_e2e/)、[`ml_lidar/`](ml_lidar/) | 学習・評価・モデル出力のパイプライン |
| [`ml_common/`](ml_common/) | 機械学習用 GUI と共通部品 |
| [`tools/`](tools/) | デプロイ、検査、校正の解析、ファームのホストシム、補助 GUI のランチャーなどの開発ツール |
| [`models/`](models/) | 推論用モデル |
| [`saved_maps/`](saved_maps/) | 保存済みの地図と走行経路 |
| [`docs/`](docs/) | 設計、仕様、開発手順、運用計画 |

## クイックスタート（Mac）

### 1. 開発環境を用意する

Python 仮想環境を作成し、Raspberry Pi 側の依存関係とシミュレータの依存関係をインストールします。GUI を開発する場合は Node.js 依存関係も用意します。

```bash
cd surge_mk2
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -r raspi/requirements.txt
.venv/bin/pip install -r sim/requirements.txt
cd gui && npm ci && cd ..
```

カメラ・GPIO など実機向けの依存関係は Mac には要りません。Pi 側のサービス登録は `raspi/setup/install_services.sh`、反映の手順は [開発ガイド](docs/development.md) を参照してください。

### 2. シミュレータを起動する

```bash
.venv/bin/python -m sim.run
```

シミュレータ、通信ノード、計画ノード、シミュレータ GUI がまとめて起動します。コースを指定する場合は次のようにします。

```bash
.venv/bin/python -m sim.run --course toyota2
```

終了するには `Ctrl-C` を押すか、シミュレータのウィンドウを閉じます。詳細は [sim/README.md](sim/README.md) を参照してください。

### 3. GUI だけを開発する

シミュレータを使わず、モックデータで GUI を確認する場合は、以下を別々のターミナルで実行します。

```bash
.venv/bin/python -m raspi.nodes.telemetry_node
.venv/bin/python -m raspi.tools.bus_demo --allow-arm --faults
cd gui && npm run dev
```

GUI は通常 `http://localhost:5173` で開きます。GUI の構成と操作方法は [gui/README.md](gui/README.md) にまとまっています。

補助ツールを一覧から起動する場合は、リポジトリ直下の `launcher.command` をダブルクリックしてください。

## 開発・検証

生成コードの整合性、Python テスト、補助ツールのテスト、利用可能な場合は TypeScript の型検査をまとめて実行できます。

```bash
./tools/check.sh
```

短時間で生成物だけを確認する場合は次のコマンドを使います。

```bash
./tools/check.sh --fast
```

プロトコル定義や車両パラメータを変更した場合は、生成元と生成物の関係を理解してから更新してください。数値・バイト配置の正は [`raspi/proto/protocol.toml`](raspi/proto/protocol.toml)、車両パラメータの正は [`config/vehicle.toml`](config/vehicle.toml) です。

## 実機への反映

実機は Raspberry Pi 5 と STM32 が接続された走行用車両です。実機への配備、サービスの再起動、ログ取得、E-Stop に関わる操作には安全上の注意があります。手順は [docs/development.md](docs/development.md) の「実機へ反映する」と「触る前の安全ルール」を必ず確認してください。

通常の GUI・Python の配備例は次のとおりです。

```bash
tools/deploy.sh              # GUI をビルドして Raspberry Pi へ配備
tools/deploy.sh --no-gui     # GUI をビルドせず Python 側だけ配備
tools/deploy.sh --test       # 配備後に Raspberry Pi 側のテストを実行
```

`io_node` やプロトコルを変更する操作は車両を停止できる状態で行ってください。実機での検証前に、Mac のシミュレータとログ再生で確認することを推奨します。

## ドキュメント

| 文書 | 内容 |
| --- | --- |
| [docs/system_overview.md](docs/system_overview.md) | システム概要（構成・プロセスとトピック・安全・自動運転・GUI・記録・シム）と設計理由。**まずこれ** |
| [docs/development.md](docs/development.md) | 開発ガイド。何を直したら何を再起動するか、コマンド集、安全ルール、トラブルシューティング、ログ、学習系の動かし方 |
| [docs/PROGRESS.md](docs/PROGRESS.md) | 現在の状態・実測値 |
| [docs/uart_protocol.md](docs/uart_protocol.md) | **UART プロトコル仕様**（**v0.31**）の説明 |
| [docs/stm32_interface.md](docs/stm32_interface.md) | STM32 側が満たすべき実装要件（送受信・安全・再立ち上げ時の確認） |
| [docs/calibration.md](docs/calibration.md) | 車両の校正（試験 `raspi/auto/calib_*`・解析 `tools/calib`）、カメラの校正、車速 KF の調整の設計と手順 |
| [docs/overtake.md](docs/overtake.md) | 他車の追い抜き（静的な部分経路＋車間の変化率）と toyota2 で抜ける相手の上限 |
| [sim/README.md](sim/README.md) | シミュレータ（Mac 専用）・コースの作り方・ベンチ |
| [gui/README.md](gui/README.md) | GUI のコード地図 |
| [slam2d/README.md](slam2d/README.md) | 車体非依存の 2D LiDAR SLAM ライブラリ |
| [docs/setup_credentials.md](docs/setup_credentials.md) | Pi の SSH・Wi-Fi 等の設定値（`.gitignore` 対象・機密） |
| [docs/archive/](docs/archive/README.md) | **過去の記録（旧 PROGRESS・計画・監査・コードレビュー）。陳腐化しており、指示がない限り読まない** |

**プロトコルは v0.31**（`protocol.toml` の `protocol_version` が正）。

### 正の優先順位

1. **数値・バイト配置の正は `raspi/proto/protocol.toml`**（Python パーサと C ヘッダを生成: `python3 raspi/proto/generate.py`）。文書と食い違ったら toml が正しい
2. 車両パラメータの正は `config/vehicle.toml`
3. `uart_protocol.md` と `stm32_interface.md` が食い違ったら `uart_protocol.md` を優先
4. `system_overview.md` は概要と設計理由の文書で数値を持たない。コードと食い違ったらコードを正とする

## 設計上の重要な方針

- 速い制御と安全機能は STM32、遅い認知・判断は Raspberry Pi に分離する。
- 実車 GUI にシミュレータ専用の操作を混ぜず、シミュレータであることは明示的な SIM 表示で区別する。
- 通信途絶、E-Stop、電源異常などの異常時は、上位プロセスだけに依存せず下位層でも停止する。
- プロトコルや車両パラメータは生成元を正とし、生成物を直接編集しない。

## ライセンス

このリポジトリのライセンス情報は、リポジトリ内の設定および配布方針に従います。
