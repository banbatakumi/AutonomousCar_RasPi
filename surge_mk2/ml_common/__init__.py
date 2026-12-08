"""ml_common — 学習の5系統（`ml_lidar`・`ml_cam_e2e`・`ml_e2e`・`ml_stereo_e2e`・`ml_arrow_yolo`）が共有する部品群。

各系統の学習 GUI（`<系統>/app.py`）は同じ設計思想（Tkinter/ttk 標準ライブラリのみ、subprocess で学習スクリプトを
呼ぶだけの操作パネル。`ml_stereo_e2e/app.py` は `ml_e2e/app.py` を設定違いで使う）で作られており、ログ表示・
run 名管理・note.txt・学習曲線グラフ等がほぼ同一実装でコピペされていた。ここに切り出し、各 GUI はコンポジションで組み立てる。

巨大な基底クラス／mixin にはしない——各 `App` クラスはウィジェットレイアウトが大きく異なるため、多重継承より
明示的な部品の組み合わせの方が既存の薄い設計に合う。例外は `job_panel.JobPanelBase` で、ジョブの実行・停止・ログ・
備考という、各 `App` でほぼ同じ文だった部分だけを持つ小さな基底クラス（ウィジェットの配置は各 `App` が持つ）。

学習・書き出しのスクリプト側の共通部品:

- `train_utils`: 装置の選択・乱数の固定・最適化器・best の選び方・かたまり単位の train/val 分割
- `onnx_export`: `torch.onnx.export` の設定・PyTorch と ONNXRuntime の突き合わせ・契約 JSON・版の一致の検査
- `augment`・`yaw_aug`: 画像の拡張（外乱・明るさの揺らぎ・左右2台の反転、向きをずらした絵）。カメラを使う3系統で共通
- `calib`: 記録したときの校正値（`max_steer`・`steer_link`・fx）を記録から読み、学習で揃っているかを確かめる
"""
