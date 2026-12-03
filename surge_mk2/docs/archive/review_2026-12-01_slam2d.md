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
- 2 の予測の精緻化は、ベンチで種のばらつきの範囲の改善に留まった（`docs/overtake.md` §7）。抜ける上限は計画器ではなく
  toyota2 の形（片側が空く区間 ≤ 6.8m）と安全の車間で決まる（同 §1）。
- 方針（2026-12-01、バンビ）: **相手の速度は一切使わず、その瞬間の地図と障害物の位置から部分経路を毎周期引く**
  （`overtake.plan_static`、置き換え後の `overtake.plan`）。A/B の結果で勝った方だけ残す。

## 3. 同じ目的の仕組みが 2 つ以上（残り）

番号は元の §3 の番号。

- **3-5.** **判断: 直さない**（用途が別: `_check_lap` は地図作成の周、`_count_lap` は走行の周、`GripLearner._time_lap` は学習用の周の時間を補間で出す独立した部品、route の退避/復元は経路の作り直しで数えかけを持ち越すため。ゲートの違いも意図どおり — raceline は経路の先頭、route は走り出した位置＝スタートライン）**周回の数え方が 4 つ**（`_check_lap`・`_count_lap`・`GripLearner._time_lap`・route の退避/復元）。ゲートの位置も raceline と route で違う。
- **3-6.** **判断: 残す**（Python 版は C の共有ライブラリを作れなかったときの退避。`gm_mod.available()` で切り替える。消すと C のビルドに失敗した Pi で自己位置を特定できなくなる）**自己位置の全域探索が 2 実装**（C の `globalmatch` と Python の `GlobalLocalizer`）。Pi で C 版が必ずビルドされるなら Python 版は落とせる（推測）。
- **3-8.** **判断: 直さない**（性能のため）`nav/raceline.py` のスカラー版/配列版/C 版の速度プロファイル、密/帯行列の最小曲率は性能のための二重実装（整理の優先度は低い）。

## 4. 場当たりの状態・定数（残り）

番号は元の §4 の項目の順。

- **4-3.** **判断: 残す**（どれも名前と根拠の記録がある。消すと事象の対策が消える）。`_SAT_CROSS_FRAC`（壁からの余裕に対する割合）と `cross_thr`（0.12m の絶対値）は別の量で二重定義ではなかった（注記を足し、離れていた注記と定数を並べ直した）。1 か所でしか使わない特定事象合わせの定数: `_GRIP_SAT_HOLD_S`/`_CLEAR_M`/`_GROW_M`（`surge_20261031_053025`）、
  `LOCATE_MIN_SCORE_HINTED`/`_ROBUST_HINTED`（`surge_20261114_043625`）、`_SAT_CROSS_FRAC` は `GripConfig.cross_thr` と二重定義。
- **4-5.** **判断: 一括では消さない**（今回の削除後も 146 本。行き先の欄が無い・どこからも使われない Alias は無いことを確かめた。tests・sim・`slam2d_route` の呼び出し側の書き換えが大きく、得るものは名前の整理だけ）。`Alias` が 148 本（部品へ分ける前の名前を tests・sim・route のために残したもの）。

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

仕組み（車間の変化率 u だけを使う 5 つの変更）・結果の表・残る差は [`overtake.md`](../overtake.md) の §3・§4・§6・§7 にある（`plan_static` は置き換え後の `overtake.plan`）。

## 対処済み（消した項目）

2026-12-03 にコードと照合して消した。根拠はコミットまたはファイル:関数。

- 1-1 `slam2d_route._race` が `_low_batt`・`_cross_cap` を呼んでいなかった → ce065c6
- 1-2 `_LINE_KEYS` に `kappa_track` が無かった → ce065c6（`slam2d_raceline.LINE_KEYS` から作る）
- 1-3 `test_open_path_slows_for_an_obstacle` が落ちていた（テストの前提が古い）→ ce065c6
- 2 `ctrl_mode` の既定を MPC に → ef499de（`slam2d_raceline.params` の `default=1`）
- 2 `speed_ff`・`speed_fb` → 0fd5f33
- 2 `speed_preview` → 定数 `_SPEED_PREVIEW_S`（ef499de）
- 2 `tick`・`us_learn`・`steer_ff`・`delay_trim`・`mpc_*`・`look_*` → ef499de
- 2 `grip_reline`・自動運転の `launch` → f54fc79
- 2 `obstacle_predict`・`overtake`・`avoid_speed`・`avoid_len_min` → 0ecae00
- 3-1 `_race` が 2 本 → 9af7b91（`_race_drive` と `_race_*` のフック）
- 3-2 速度指令が 3 世代 → 0fd5f33（`speedctl.ref_command` だけ）
- 3-3 経路への合流が 3 段 → 826a9c1（`_join_back`／`join_speed` の 1 本）
- 3-4 線の設定キーが 2 本 → ce065c6
- 3-7 曲がり切れない区間の二重キャッシュ → d35cb7a（`slam2d_raceline._tight`）
- 4-1 `getattr` の既定値で持つ状態 → 9e5ce04（`WatchState`。`_grip_save` の `_grip`・`_grip_name` は初期化前に呼ばれうるので残す）
- 4-2 `_WORKER_IS_PROCESS` → 9e5ce04
- 4-4 定数化されていない数値 → ffef113（`_JOINED_*`・`_REJOIN_*`・`_WD_SAME_*`・`_WD_OTHER_*`・`_STOP_SNAP_M`。`_blend_back` は 826a9c1 で削除）
- 5.1 予測つきの `plan` と予測・残像・旧横ずらし・`obstacles.swept`・params `overtake`・`ot_static` などの削除 → 0ecae00（追跡の EKF `VelocityTracker` は u の出どころとして残す）
