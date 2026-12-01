# slam2d 系のレビュー（2026-12-01）

対象: `raspi/auto/slam2d_raceline.py`・`slam2d_route.py`・`raceline_parts.py`・`route_config.py`・`mapstore.py`、
`raspi/nav/` の `overtake.py`・`avoid.py`・`obstacles.py`・`raceline.py`・`speedctl.py`・`grip.py`・`understeer.py`・`route*.py`（HEAD d900154）。

コードを読んで確かめたことだけを書く。推測は「推測」と明記する。行番号はこの時点のもの。
**この文書は時点の記録で、正ではない。** 対策を入れたら、該当項目に「済」と書き足すか、項目ごと消す。

## 0. 全体の見立て

- 約 1.9 万行。★コメントで個別の事故・ベンチ結果に合わせた特例、hidden の `ParamSpec`、既定で無効の実験機能、
  同じ目的の仕組みの二重持ちが積み重なっている。
- 一番重いのは障害物まわりで、**4 つの仕組みが重なっていた**（1・2 は §5.1 で消した）（`slam2d_raceline._track` 2514〜2583）:
  1. 横ずらし `avoid.plan_offset`＋別プロセスの `plan_elastic`（`overtake=0` の旧経路。運用の設定 `overtake=1` では通らない）
  2. Frenet 格子の追い抜き `overtake.plan`（EKF・相手の線と速さの学習・予測の広がりの実測・残像・軌跡・時刻つき当たり判定）
  3. 付いていく制御（`_acc`・`_moving_ahead`・`_follow_lead`・`_lead_speed`。相手の速さを使う）
  4. 止まる → Hybrid A*（`_slow_or_stop`・`_after_stopped`）＋最後の砦 `_near_hit`・`_brake_hold`
- 2 の予測の精緻化は、ベンチで種のばらつきの範囲の改善に留まった（`docs/overtake.md` §7.1）。抜ける上限は計画器ではなく
  toyota2 の形（片側が空く区間 ≤ 6.8m）と安全の車間で決まる（同 §1）。
- 方針（2026-12-01、バンビ）: **相手の速度は一切使わず、その瞬間の地図と障害物の位置から部分経路を毎周期引く**
  （`overtake.plan_static`）。A/B の結果で勝った方だけ残す。

## 1. 実バグ（済: ce065c6）

- **済** `slam2d_route._race` が親の `_race` の写しで、`_low_batt`（駆動電池の電圧低下で止まる）と 10Hz の `_cross_cap`
  （経路から壁の側へ外れたときの減速）を呼んでいなかった。GUI で使う planner で `batt_low_s` が効いていなかった。
- **済** `slam2d_route._LINE_KEYS` に `kappa_track` が無く、変えても経路を作り直さなかった。
- **済** `test_route.TestObstacleResponse.test_open_path_slows_for_an_obstacle` が HEAD で落ちていた。校正で制動の上限が
  2.94m/s² になり、1.3m 先から 1.5m/s のまま止まれるようになった（挙動は正しく、テストの前提が古かった）。
- 根本原因は `_race` の重複（§3-1）。

## 2. 運用と既定がずれている・使われていない設定（`slam2d_raceline.params`）

運用の設定は `config/auto.json`（`params_by_mode.slam2d_route`）。

| キー | 状態 | 案 |
|---|---|---|
| `ctrl_mode` | 既定 0（Pure Pursuit）、運用 1（MPC） | **済**（既定を MPC に） |
| `speed_ff`・`speed_fb` | hidden・常に 1。0 はテストだけ | **済**（§3-2） |
| `speed_preview` | note は「前倒し 0 のときだけ」だが、開いた経路（停止点へ向かう）と `e2e_fusion` でも効く | **済**（定数 `_SPEED_PREVIEW_S`） |
| `tick` | hidden・常に 1 | **済**（削除） |
| `us_learn` | hidden・常に 1 | **済**（削除、常に有効） |
| `grip_reline` | hidden・既定 0、note 自身が「遅くなる」 | **済**（一式を削除。`_cache_key` の項は写しを無効にしないため `False` で残した） |
| `launch` | 既定 0、「手動操作でだけ使う方針（2026-10-10）」 | **済**（自動運転側を削除。手動の `launch` は残る） |
| `steer_ff`・`delay_trim`・`mpc_*`・`look_*` | hidden・既定のまま | **済**（MPC は `MPCConfig` の既定、Pure Pursuit は定数） |
| `obstacle_predict`・`overtake`・`avoid_speed`・`avoid_len_min` | 障害物の旧方式 | **済**（§5.1） |

## 3. 同じ目的の仕組みが 2 つ以上

1. **済** **`_race` が 2 本**（共通の本体 `_race_drive` と `_race_*` のフックにした）（raceline 2376〜2434、route 1017〜1146）。合流→追従→経路外れ→上限→推測航法→電池→MD→障害物→学習→
   reason の流れの丸写しで、§1 のずれを生んだ。共通部分を 1 メソッドに抜き、route は停止経路・切替・時計のフックだけにする。
2. **済**（`ref_command` だけにした。`SpeedFF`・`LEAD_RATIO`・`Vehicle.speed_ff_firmware` も消した）**速度指令が 3 世代**: 現行 `speedctl.ref_command`（`vehicle.toml` の `speed_ff_nm_per_m_s2 > 0` でファームの FF 前提）、
   残骸 `speedctl.SpeedFF`・`LEAD_RATIO`（★経験則）・`_sff`・`speed_fb`、さらに古い `speed_ff = 0` の経路。
3. **済**（Hybrid A* の後の `_blend_back`＋`blend_in`＋`cap_speed` を消し、どこからでも `_join_back`、作れなければ `join_speed` の 1 本に）**経路への合流が 3 段**（`_join_back` → `_blend_back`＋`join_speed` → `_join_cap`）＋`_off_route` の 2 系統
   （Hybrid A* で戻る／止まって `join_speed` で乗り直す）。`_launch_ok`・`_join_cap` の docstring は 2026-11-09 以降の事実と違う。
4. **線の設定キーが 2 本**（§1 で `LINE_KEYS` から作るように直した。済）。
5. **判断: 直さない**（用途が別: `_check_lap` は地図作成の周、`_count_lap` は走行の周、`GripLearner._time_lap` は学習用の周の時間を補間で出す独立した部品、route の退避/復元は経路の作り直しで数えかけを持ち越すため。ゲートの違いも意図どおり — raceline は経路の先頭、route は走り出した位置＝スタートライン）**周回の数え方が 4 つ**（`_check_lap`・`_count_lap`・`GripLearner._time_lap`・route の退避/復元）。ゲートの位置も raceline と route で違う。
6. **判断: 残す**（Python 版は C の共有ライブラリを作れなかったときの退避。`gm_mod.available()` で切り替える。消すと C のビルドに失敗した Pi で自己位置を特定できなくなる）**自己位置の全域探索が 2 実装**（C の `globalmatch` と Python の `GlobalLocalizer`）。Pi で C 版が必ずビルドされるなら Python 版は落とせる（推測）。
7. **済**（`_tight` の 1 つの写しに。`raceline.tight_sections` が点ごとの印も返す）`_tight_note` と `_grip_tight` が同じ鍵で同じ「曲がり切れない区間」を別々にキャッシュ。`_join_back`・`_blend_back`・`_heading_err` で横ずれと向き差の計算が重複（`_blend_back` を消して 2 か所。符号つき/絶対値で用途が違うので残す）。
8. **判断: 直さない**（性能のため）`nav/raceline.py` のスカラー版/配列版/C 版の速度プロファイル、密/帯行列の最小曲率は性能のための二重実装（整理の優先度は低い）。

## 4. 場当たりの状態・定数

- **済**（`WatchState` に移した。`_grip_save` の 2 つは初期化前に呼ばれうるので残す）`getattr(self, "...", 既定)` で持つ状態が部品（`raceline_parts`）の外にある: `_wd_since`・`_wd_job`・`_kidnap_suspect`・`_tilt_n`・
  `wd_switches`・`_wd_scorer_seq`・`_reloc_race`・`_crawl_left`・`_loc_fine`・`_grip_name`。`reset` 漏れの温床。
- **済** `_WORKER_IS_PROCESS` は書くだけで読まれていない。
- **判断: 残す**（どれも名前と根拠の記録がある。消すと事象の対策が消える）。`_SAT_CROSS_FRAC`（壁からの余裕に対する割合）と `cross_thr`（0.12m の絶対値）は別の量で二重定義ではなかった（注記を足し、離れていた注記と定数を並べ直した）。1 か所でしか使わない特定事象合わせの定数: `_GRIP_SAT_HOLD_S`/`_CLEAR_M`/`_GROW_M`（`surge_20261031_053025`）、
  `LOCATE_MIN_SCORE_HINTED`/`_ROBUST_HINTED`（`surge_20261114_043625`）、`_SAT_CROSS_FRAC` は `GripConfig.cross_thr` と二重定義。
- 定数化されていない数値: ~~`_join_cap` の 0.08m/15°~~（済 `_JOINED_*`）、~~`_off_route` の 1.5 倍/1.0s/3 回~~（済 `_REJOIN_*`）、~~`_blend_back` の `max(0.8, 6.0·d0)`~~（消した）、
  ~~`_watch_pose` の 0.3m/10°/1.0m/60°~~（済 `_WD_SAME_*`・`_WD_OTHER_*`）、~~route 396 行の吸着半径 0.6~~（済 `_STOP_SNAP_M`。スタートの吸着 `_START_SNAP_M` とは用途が別なので別の名前にした）。
- **判断: 一括では消さない**（今回の削除後も 146 本。行き先の欄が無い・どこからも使われない Alias は無いことを確かめた。tests・sim・`slam2d_route` の呼び出し側の書き換えが大きく、得るものは名前の整理だけ）。`Alias` が 148 本（部品へ分ける前の名前を tests・sim・route のために残したもの）。

## 5. 障害物の作り替え（静的な部分経路）の A/B

`overtake.plan_static`（hidden の `ot_static` で切り替え）: 障害物を全部「今の位置に止まっている」箱にし
（速度・予測・学習・残像なし。前の物は見えない奥行き `opp_length` を足す）、既存の格子（`eval_cand`）で道幅・曲率・重なりだけを見る。
塞がれたら `_slow_or_stop`（手前で止まれる速度）、付いていく制御 `_acc` は使わない。

`sim.bench`: toyota2・経路 A だけ・120 秒・`obstacle_avoid=1`・`v_max=3.5`、他車は `--mover 3,0,0,0.09,0,0.37,K`、
静止物は経路 A の上に半径 9cm を 3 つ（(5.90,8.23)・(2.05,5.30)・(5.90,2.90)）。種 1〜3、2 本ずつ並列。

| 場面 | 今の `plan`（予測つき） | `plan_static` |
|---|---|---|
| 相手 K=0.4 | 抜いた 6・6・6、2 周目以降 10.1〜10.2s、接触 0 | 4・4・4、11.2〜12.2s、衝突 0・0・1 |
| 相手 K=0.55 | 5・4・4、10.2〜10.4s、接触 0 | 0・2・0、14.7〜14.8s、**当てた 1〜2・当てられた 0〜1・衝突 2〜4** |
| 相手 K=0.65 | 0・0・0、12.5s | 0・0・0、12.2〜12.4s |
| 静止物 3 つ | 衝突 4・5・7、Hybrid A* 8・8・8、20.7〜28.8s | 衝突 2・1・3、6・7・8 回、18.6〜28.2s（★2 本は指令の間隔 100ms 超） |
| 計画の計算（Mac） | 平均 12〜18ms、p99 24〜28ms | 平均 4.6〜5.4ms、p99 8〜10ms |

- **計算は約 3 倍速い**（候補は約 400〜1000 本、時刻つきの予測と付いていく計算が無い）。Pi（Mac の 3〜5 倍）でも p99 50ms 以内の見込み。
- **他車では劣り、接触が出た。** 原因（K=0.55・種 2 の判断の記録）: 右から並んで抜く途中、右の道幅が尽きる所（s≈15、toyota2 の窓の
  終わり）で候補が全部「道幅」で落ち、並んだ相手を `lead` にして急制動 → 相手の線（コーナーの出口で右へ寄る）の上で止まり、
  避けない相手に当てられた。**抜き切れるか（窓の中で相手の前に出られるか）は相手の速さが無いと出る前に確かめられない**ので、
  静的な扱いそのものの限界。今の `plan` はこの確かめ（`eval_cand` の `unver`）で窓が足りない試みを始めない。
- 静止物の場面は置き場所が狭く両方とも Hybrid A* 頼みで、差は種のばらつきの範囲。

### 5.1 静的＋車間の変化率（方針 1、2026-12-01 バンビ了承）

速度を使うのは **相手が経路に沿って進む速さ u の 1 つだけ**（EKF・相手の線と速さの学習・予測の広がり・残像・時刻つきの当たり判定は通さない）。
`plan_static` の変更:

1. **抜き切れるかの確かめ**: 前を進む相手の箱を `[s_lo, s_hi]/(1−r)` へ伸ばす（r = u ÷ 相手の居る所の経路の速度。自車は経路の速度で
   走るとしたときに重なる区間）。窓の中で戻る候補だけを作る（戻らない候補 `S2=inf` は確かめを素通りした）。r ≥ 0.9 は窓の外まで塞ぐ（付いていく）。
2. **追いつけない相手も消さない**（消すと "clear" になり、カーブで減速した相手に追突した）。
3. **横へ出る候補には曲率の上乗せ（`_KAPPA_SLACK`）を許さない**（ヘアピンの出口で横へ出て、舵が足りず壁へ）。
4. 動く車の箱を横に `w_grow_max`（6cm）太らせる（相手は自分の線を走り横へ寄ってくる。予測はしない）。
5. 付いていく制御（`_acc`/`_follow_lead`、相手の速さで車間を保つ）は今と同じものを使う。並んでいる相手では止まらない（`_overtake_hit`）。

| 場面 | 今の `plan` | 静的（5 の表） | 静的＋変化率 |
|---|---|---|---|
| 相手 K=0.4 | 抜いた 6・6・6、10.1〜10.2s、接触 0 | 4・4・4、11.2〜12.2s | 6・5・5、9.9〜11.1s、当てられた 1（種 1） |
| 相手 K=0.55 | 5・4・4、10.2〜10.4s、接触 0 | 0・2・0、衝突 2〜4 | 7・4・3、11.0〜11.4s、接触 0 |
| 相手 K=0.65 | 0・0・0、12.5s | 0・0・0 | 0・0・0、12.4〜12.5s、接触 0 |
| 静止物 3 つ | 衝突 4・5・7、Hybrid A* 8・8・8 | 衝突 2・1・3 | 衝突 1・0・1、Hybrid A* 6・6・7 |
| 計画の計算（Mac） | 平均 12〜18ms、p99 24〜28ms | 平均 5ms、p99 8〜10ms | 平均 3.8〜4.5ms、p99 9〜11.5ms |

- 抜ける回数は今の `plan` と種のばらつきの範囲で同じ。静止物の衝突は減り、計算は約 3 倍速い。
- **残る差**: K=0.55 の 2 周目以降が約 1s 遅い（付いていく時間 39〜48s、今は 33〜37s）。相手を横に 6cm 太らせ、窓の中で抜き切れる
  ものしか出ないぶん仕掛けが遅い。K=0.4 種 1 で、抜いた後に線へ戻る途中、(4.2, 2.9) の右カーブで相手の線が自車の線を斜めに横切って
  当てられた（相手の線を覚えないことの代償。この場所だけ）。
- **済（2026-12-01、バンビ了承）**: 置き換えた。予測つきの `plan`・EKF の予測の部品（`line_profile`・`pred_spread`・`calibrate_spread`・
  `line_shift`・`opp_motion`・`_follow_times`・`_catch_point`・`advance_along`）、残像・軌跡（`_ot_opponents`・`_ot_calibrate`・`_opp_ref`・
  `_lead_speed`）、旧横ずらし（`avoid.plan_offset`・`plan_elastic`・`speed_cap`・`_plan_avoid`・`_poll_elastic`）、`obstacles.swept`、
  params `overtake`・`ot_static`・`obstacle_predict`・`avoid_speed`・`avoid_len_min` を消した。追跡の EKF（`VelocityTracker`）は u の出どころとして残す
