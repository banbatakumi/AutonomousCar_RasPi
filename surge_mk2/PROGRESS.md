# SURGE Mark.2 開発進捗（現在の状態だけ）

**新しいセッションではまずこれを読む。** 設計の中身は `docs/` が正。ここには「今どこまで進んだか」と「まだ確かめていないこと」だけを書く。
作業ごとの経緯は書き足さない（コミットメッセージと git 履歴に残す）。2026-12-02 までの経緯つきの版は
`git show 21f6447:surge_mk2/PROGRESS.md`、2026-11-09 までは `git show 4921671:surge_mk2/PROGRESS.md`、それより前は `docs/archive/`
（**陳腐化しているので、指示がない限り読まない・根拠にしない**）。

## 現在の状態（2026-12-03 に整理。各項目の日付はその項目の時点）

### コード・Pi・ファーム

- **Pi（2026-12-02 に確かめた）**: Pi のコード（`raspi`・`slam2d`・`config`）は 22d8682 と一致（`rsync -nc` で差分 0。io は 12-01 23:34 に再起動）。
  その後の 12-02 の修正（追い抜きの `lead` を経路に沿って近い順・MPC の外乱オブザーバと横偏差の減速のキャッシュを配列で照合・
  矢印信号の古典CVの高速化）も反映し、io 以外を再起動済み。**12-01 以前の変更は Pi に入っているが、走行・実機での確認は下の「実機で確かめること」のとおり未**。
  11-06 までの変更は Pi で走らせた（記録 `surge_20261106_135218` まで）
- ★駆動電源なしでは STM32 が ARM を受け付けない（`MD did not start` で `armed=False`）ので、ARM 中の CPU・電流は 12-02 に測れていない
- planning のログに 11-20 の `plan() が例外: 'minlength' must not be negative`（3 回）が残っている。その後は出ておらず原因は未特定
- `config/vehicle.toml` の `[limits]` は校正の値（会場で手で書き換えた値 4921671 は戻した）
- **STM32 ファーム**（`~/GitHub/AutonomousCar`、ブランチ `FW/MainBoard_V3`、HEAD 99f7c94。origin より 3 コミット先で未 push）:
  書き込みの記録があるのは `fb65b6f`（2026-11-01、控え `~/stm32_backup_20261101/`）まで。それより後の自動停止の予想進路（11-02）、
  TC の作り直し（`TractionLimiter`、止めない PI）と過速度ガードの分離（11-09）、11-17 のレビューの対処（ステレオの間隔 1/15s・設定を毎周期 Drive へ・
  受信の再同期 192B。ビルドとホスト試験まで）は**書き込みの記録がない**（ST-Link 未接続）
- **MD ファーム**（`~/GitHub/BLDC/ProgramV4`、ブランチ `FW/Program_V4`）: 仕様は `ProgramV4/docs/SERIAL_PROTOCOL.md`。
  ステアの位置制御の修正（デッドバンドで積分を消さず保持、ki は 50 のまま）は 12c2471 でコミット（ホストの試験とビルドは通過）・**未書き込み**。
  ki を上げると速く効くが、慣性の大きい機械系で収まらなくなるので、実機のステアの慣性を測ってから決める
- **プロトコル v0.31**（`raspi/proto/protocol.toml` の `protocol_version` = 0x001F が正。ファームの `RAS_PROTOCOL_VERSION` も 0x001F）。
  Pi とファームは一緒に入れ替える（io_node は版が一致するまで ARM を通さない）
- **前輪エンコーダの鏡像はハード**: AS5600 の基板（`OtherBoard_V1`）で **DIR（8 番ピン）が未接続**（SDA/SCL も）。
  左へ 0.35rad 以上切ると 40% の時間で鏡像・右いっぱいは 0%。DIR を GND につなぐのは未（バンビの作業）。確かめは `python3 -m raspi.tools.encoder_mirror <mcap>`

### 大会

- toyota の予選は 5 位で通過（2026-11-08）。本番コースはシムの `toyota2` と同じ形。次の大会 magp はシムの `magp2`。
  残りの作業は [`docs/competition_plan.md`](docs/competition_plan.md)

### 自動運転

- 主力は `slam2d_route`（`slam2d_raceline` を土台に経路選択・経由点）。追従の既定は MPC。GUI の自動運転モードに「レーシングライン(slam2d)」は無い
- **障害物・他車**は `nav/overtake.py`（その瞬間の地図と位置から引く静的な部分経路＋車間の変化率。2026-12-01 に予測つきの計画から置き換えた）、
  抜けない静止物は Hybrid A*。設計と toyota2 で抜ける相手の上限（自分の線上の相手には約 0.65 倍が形の上限）は [`docs/overtake.md`](docs/overtake.md)。
  経路への合流は走り出し・乗り直し・Hybrid A* の後のどれも `_join_back`（作れなければ `join_speed`）の 1 本。**実機・他車では未確認**
- **slam2d 系の整理（2026-12-01）**: レビューは [`docs/review_2026_12_01_slam2d.md`](docs/review_2026_12_01_slam2d.md)。
  常に同じ値の hidden 設定を削除した。Pi の `config/auto.json` に消した設定のキーが残っても読み飛ばす（害は無い）
- **走行中の学習**: `raspi/nav/grip.py`（`GripLearner`＝横の上限をタイムで、`LongLearner`＝前後の包絡）と `raspi/nav/understeer.py`（アンダーステア勾配 K）
- **全域の再特定**は分枝限定法（`slam2d/core/globalmatch.py`＋`_native.c` の `bb_match`、2026-11-20）。
  `sim.slam_bench --course toyota2 --locate 20 --errors real` で 20/20 正解・63ms（旧来の総当たりは 15/20・315ms）。
  Pi（1.5GHz）で一括 140ms なので LOCATE は 8 周期に分ける（1 塊 中央 35〜45ms・最大 約 80ms）。他車 3 台に囲まれた条件（`--locate-cars 3 --errors harsh`）は半分以下。
  見失ったら 1 秒で LOCATE、`sim.bench --kidnap/--place` で置き直し・0.8m／2m の移動の全場面が 0.8〜0.9 秒で復帰（逆向きに置いた場面だけ 1 回壁に当たる）
- **駐車・任務**: 時計は「走行を開始」（engage）から数え、迂回中・見失い中も止めない（`Slam2dRoute._race_clock`）。
  `sim/routes/toyota2_park.json`（40 秒で駐車）で通しを確認（枠との誤差 2.9cm）。停止経路で進めない時間が `stuck_s` を超えたら `ParkToPoint` へ移り、
  停止経路が曲がり切れない枠へは周回の上で枠に最も近い点の先で止まってから任せる（`plan_to` の `goal_edges`。実機 `surge_20261124_075042` の衝突の対処）。
  **未修正**: `sim.bench` は `--map` のときも `--routes` を走り出し位置基準で変換する（地図の原点が走り出し位置でない地図では停止点がずれる）
- **自動経路**: 地図作成の軌跡（`explore_traj`）が無い地図でも、保存したレーシングラインの始点から戻ってくる全周回を比べて最速を選ぶ
  （`sim.bench --course toyota2 --map mpc_toyota2` で 29.1m・15.1s → 近道を通る 21.4m・11.2s、衝突 0）
- **11-28 の試走 `surge_20261128_072613` の衝突**: ヘアピン入口の衝突（78.2s）は Pi の CPU の取り合いで指令が 340ms 止まったのが主因
  （詳細は `sim/README.md`）。対処として planning・telemetry を Nice −5、知覚系・logger を +5（`install_services.sh` の drop-in）。
  plan() の作業スレッド化は、tick と状態を共有していて競合の危険が大きいので見送り。再現は `sim.bench --stall`
- **カーブで外に膨らむ（同じ記録）**: 全カーブで外へ中央 7.5cm・最大 25cm。**主因は後輪の横すべり**（後輪軸の進む向きが車体より外へ
  0.0155rad/(m/s²)、横 G 4m/s² で 3.6°）、従因はステア MD の位置制御が負荷を保持できないこと（実舵角が横 G 1m/s² あたり約 0.003rad 中立側で止まる。
  MD の修正は上記・未書き込み）。シムの車に両方を入れた（`[sim]` の `rear_slip_rad_per_m_s2`・`steer_load_droop_rad_per_m_s2`。★これより前のベンチの数字とは比べられない）。
  対策は **MPC の外乱オブザーバ**（`nav/mpc.py` の `dist_tau_s` 0.3s。学習・タイヤの定数・SLAM を使わない）: シム toyota2（横すべり入り、種 3 本）で
  外側への横偏差 中央 4.4→1.6〜1.8cm、真の横偏差 平均 7.2→4.6〜4.7cm、ラップ 9.9→8.0〜8.2s。滑らない車でも悪化しない。推定値は reason の「横すべり」に出る。
  推測航法で経路をずらす e2e 系では横すべりが見えないので効かない

### 学習系・カメラ

- **カメラ模倣学習**: `cam_e2e` は障害物では止まらない。`ml_lidar/` はシムでの新しい学習を止めている。
  カメラのセグメンテーション走行（`ml_cam/`・`cam_perception_node` ほか）は 2026-11-20 に削除した（`TOPIC_OWNER` の `cam_perception`、ポート 5574 は欠番）
- **E2E 融合（`e2e_fusion`、Pi で `surge-e2e-fusion` 稼働・実走していない）**: 点群＋前方カメラ＋車両状態 → 前方の経路点（舵・速度の直接出力は 11-11 に外した）。
  学習 `ml_e2e/`、推論 `raspi/nodes/e2e_fusion_node.py`、走行 `raspi/auto/e2e_fusion.py`（経路点を推測航法でずらして追う）、手順は [`docs/development.md` §12.4](docs/development.md)。
  **前方の学習系（`cam_e2e`・`e2e_fusion`）は左右2台の組が入力**（2026-11-13 に右1台のモデルは消した）。手元（Mac の `models/`、git 管理外）には
  左右の組のモデル `cam_e2e` v1・v3、`e2e_fusion` v1〜v5 がある。各モデルの評価値と実走の結果はこのファイルに記録していない
  （参考: 右1台の時代の e2e_fusion v1 は Pi（DISARM・1.5GHz）で前処理 10ms＋推論 8.6ms、10Hz で制御系 +20mA）
- **前方ステレオ視**: 左右対称・基線 75mm（右 = 主 = libcamera 0 番）。校正・SGBM・ARM 中の自動停止（`STEREO_AUTO_STOP`、v0.31）まで実装し Pi で稼働。
  段階ごとの測定値と残りは [`docs/stereo_plan.md`](docs/stereo_plan.md)。ステレオと LiDAR の向きが約 4° ずれている件は vehicle.toml に未反映（止めた場面で確かめてから）
- **ステレオ E2E（`stereo_e2e`）**: 左右の画像＋視差の帯（`stereo/disp`）＋車両状態 → 前方の経路点 → MPC。**LiDAR を使わずに走る**。
  学習 `ml_stereo_e2e/`、推論 `raspi/nodes/stereo_e2e_node.py`（`surge-stereo-e2e`）、手順は [`docs/development.md` §12.5](docs/development.md)。
  将来の主力の候補（決勝の主力は `slam2d_route` のまま）。v1 で 11-24 に初めて実走し、学習した周回は再現したが、外れた姿勢からの修正が弱く衝突した。
  ml_stereo_e2e は前処理の版 2（視差の窓）になったので標本を抽出し直す。詳細は stereo_plan.md 段階7
- **カメラは YUV420（sYCC）**（`raspi/core/pixfmt.py`、2026-11-17）。**走行と学習データの色（新しい記録の JPEG と過去の記録）の比較は未確認**

### 記録・その他

- **MCAP の記録対象（2026-11-18）**: `ImageRef` に露光・ゲイン・AWB、`AutoState` に追い抜きの判定と `grip.us_*` を足した（`MSGS_SCHEMA` が変わるので GUI と Pi を一緒に入れ替える）。
  **実機の記録で中身を確かめていない**
- **ブザー**: `raspi/io/gpio.Buzzer` は例外を握って一度だけログに出す。実機の `tone is out of the device's range` は手元の gpiozero 2.0.1 では再現せず原因は未特定
- **省電力（2026-11-17、制御系電流 `batt_current[1]` の A-B-A、各 40s）**: DISARM 待機 429mA（ファンの固着修正後）・ARM（mode なし・止めた車）約 820mA。
  ARM の内訳（1.5GHz 固定）はステレオ照合 57・カメラ2台の撮影 111・カメラ無しでも DISARM より +130（STM32/LiDAR 側）。
  未採用の候補: ARM 上限 1.8GHz（−25mA、ステレオ遅れ p50 +2ms）・1.5GHz（−95mA、p90 49.5ms で合格線ぎりぎり）・ARM 中カメラ 15fps（−31mA、GUI 設定だけで可）
- **未対処のレビュー指摘**: [`docs/review_2026_11_17.md`](docs/review_2026_11_17.md)・[`docs/techdebt_2026_11_18.md`](docs/techdebt_2026_11_18.md)・
  [`docs/review_2026_12_01_slam2d.md`](docs/review_2026_12_01_slam2d.md)

## 実機で確かめること

- **12-01 の slam2d 系の整理・追い抜きの置き換え・MPC の外乱オブザーバ**: 周回で外へ膨らむ量が減るか（reason の「横すべり」）、他車・静止物での挙動
- **11-28 の Nice の割り当て**: 走行中に指令が止まらないか（plan_ms・点群の古さ・telemetry の `:stale`）
- **11-09 の変更**: 走行中に GUI で解除して経路に沿って止まるか、解除後の再特定にかかる時間、発進の速さと壁との余裕、
  ヘアピンで止まらないか（車体のすぐ外の点を障害物にしない）、LiDAR の強度の分布（窓際・ヘアピン）と捨てた点の数、遮られたときに見失わないか
- **TC・ABS の目標スリップ率を 0.15 に固定（2026-11-18）**: 校正 8 は廃止（ゲインは校正 6 の J から式）。`--restart-io` で入れて校正 9 で確かめる。コーナー立ち上がりでリアが出ないかも見る
- **トルク定数の誤差 k ≈ 0.78（2026-11-18）**: 校正 5・6・体重計の質量から式で出す（書き込まない）。`[control.plant] mu` を 1.3227 → 1.029（実際の μ）に換算、fwsim の車は質量・荷重を 1/k 倍（指令あたりの加速度が実機の G と一致、全開の加速の上限 3.8 → 約 2.96m/s²。校正 9 の実測 2.925）。次に校正 7 を録ったら、新しい解析の μ で上書きする
- **10-31〜11-01 の修正**: ARM・駆動・走行での確認（舵の見張り・PI 減速の ABS・odom の手押し・解除後の再特定・車体内の点のマスク）
- **駐車**: Hybrid A* と毎周期の局所地図を C に書き直してから、実機ではまだ走らせていない。11-24 の修正（行き止まりの枠へは周回の上で止まってから切り返す・停止経路の立ち往生で駐車へ移る）も実機未確認
- **2026-11-20 の自己位置の変更**: LOCATE の時間（分枝限定法、8 周期）と plan() の周期が延びないか、走行中に手で車を置き直して自動で戻るか、
  持ち上げたときの `pitch`・`roll`（閾値 20°）と坂道ショートカットでの値、見張りが走行中に誤って乗り換えないか（`wd_switches` が増えないか）
- **舵が追従しない**（`surge_20261031_062217`・`surge_20261102_094700`）: しばらく置いた後の最初の操舵で、ステア MD が 4.8A で押しても舵が動かないか逆へ動く。
  `steer_guard` で止めて待つようにしたが、原因（ステア MD のファーム・エンコーダ）は調べていない
- **ステレオ E2E（`stereo_e2e`）**: Pi で `install_services.sh`（`surge-stereo-e2e`）→ `stereo/disp` が出ているか
  （`bus_echo -t stereo/disp`）→ `ml_stereo_e2e.eval --check-disp` で Pi と Mac の視差の差 → 学習したモデルで遅れ（撮影から `stereo_e2e/plan`）と
  電流 → 低速で engage
- **E2E 融合（`e2e_fusion`）**: 低速で engage して周回できるか、自動運転タブのモデル欄で選んだモデルに切り替わるか（`reason` と Pi のログ `# モデル切替`）、
  ARM 中の制御系電流の基準値と推論中の増分、`e2e_fusion/plan` の遅れ（`reason` に出る）

## 原因が分かっていないこと

- シムで学習した K が真値 2e-3 に対して 3.4e-3 になる（11-06 の朝は 2.09e-3 だった）
- 実機の K が 1 本の走行の中で時間とともに下がる（`surge_20261106_024246`: 2.37 → 1.09e-3。加減速の標本を外す修正の後は収まった）
- シム toyota2 の速いコーナー（舵 0.1〜0.15・外へ 8cm）で 1 件当たる
- 実車のカメラ推論が撮影から配信まで 191ms・6.4Hz（設定は 10Hz）
- planning の `'minlength' must not be negative`（11-20 に 3 回。上記）

Pi への接続・反映・トラブルシューティングは [`docs/development.md`](docs/development.md)、接続情報の機密は `docs/setup_credentials.md`（gitignore 済み）。
