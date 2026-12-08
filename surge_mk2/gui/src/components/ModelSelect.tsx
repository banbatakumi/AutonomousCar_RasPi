/**
 * 推論モデルの選択欄（自動運転パネルで、そのモデルを使うモードを選んだときだけ出る）。
 *
 * 種類（`MODEL_SLOTS`）ごとに同じ形の欄を4つ書き写していたのを、文言の表（`MODEL_UI`）と
 * 1つの部品にした（レビュー VC-4）。違うのは表の値だけ:
 *
 * - **空の選択の意味**: 「未選択」（e2e_lidar・cam_e2e）か「自動」（e2e_fusion・stereo_e2e。いちばん新しい、
 *   契約ファイルつきのモデルを推論ノードが使う。`e2e_fusion_node.pick_model_name`）
 * - **契約ファイル（`<name>.json`）の無いモデルを選ばせるか**: 読み込まない推論ノードの種類では選ばせない
 *   （cam_e2e・e2e_fusion・stereo_e2e）。e2e_lidar は前処理の既定で動くので、印を付けるだけ
 */
import { useUi } from '../store/ui'
import { MODEL_SLOTS, type ModelFile, type ModelSlot } from '../types'
import type { ControlChannel } from '../ws/control'

type ModelUi = {
  /** このモデルを使う planner の id（`catalog[].id`。サーバの `ModelSlot.auto_mode`） */
  mode: string
  label: string
  /** 置き場（一覧が空のときの案内） */
  dir: string
  emptyMeans: 'none' | 'auto'
  /** 契約ファイルの無いモデルを選ばせない */
  needsConfig: boolean
  /** 契約ファイルが無いモデルに添える文言 */
  noConfigNote: string
}

const MODEL_UI: Record<ModelSlot, ModelUi> = {
  e2e_model: {
    mode: 'e2e_lidar', label: 'E2E LiDARモデル', dir: 'models/e2e_lidar/',
    emptyMeans: 'none', needsConfig: false, noConfigNote: '（前処理設定なし）',
  },
  cam_e2e_model: {
    mode: 'cam_e2e', label: 'カメラE2Eモデル', dir: 'models/cam_e2e/',
    emptyMeans: 'none', needsConfig: true, noConfigNote: '（契約ファイルなし・使用不可）',
  },
  e2e_fusion_model: {
    mode: 'e2e_fusion', label: 'E2E 融合モデル', dir: 'models/e2e_fusion/',
    emptyMeans: 'auto', needsConfig: true, noConfigNote: '（契約ファイルなし・使用不可）',
  },
  stereo_e2e_model: {
    mode: 'stereo_e2e', label: 'ステレオ E2E モデル', dir: 'models/stereo_e2e/',
    emptyMeans: 'auto', needsConfig: true, noConfigNote: '（契約ファイルなし・使用不可）',
  },
}

/** そのモード（planner の id）が使うモデルの種類。使わないモードなら空 */
export function modelSlotsOfMode(mode: string): ModelSlot[] {
  return MODEL_SLOTS.filter((k) => MODEL_UI[k].mode === mode)
}

/** 「自動」のときに推論ノードが使うモデル（いちばん新しい、契約ファイルつきのもの） */
function newestUsable(files: ModelFile[]): ModelFile | null {
  return files.filter((f) => f.has_config).reduce<ModelFile | null>((a, f) => (a === null || f.mtime > a.mtime ? f : a), null)
}

export function ModelSelect({ ch, slot }: { ch: ControlChannel | null; slot: ModelSlot }) {
  const ui = MODEL_UI[slot]
  const current = useUi((s) => s.models[slot])
  const files = useUi((s) => s.modelFiles[slot])
  // 選択中のモデルの備考（学習アプリの備考欄→エクスポート時に `<name>.json` へ同梱されたもの）
  const note = files.find((f) => f.name === current?.name)?.note
  const newest = ui.emptyMeans === 'auto' ? newestUsable(files) : null

  return (
    <div className="auto-model-row">
      <span className="auto-model-label">{ui.label}</span>
      <select
        value={current?.name ?? ''}
        disabled={current === null}
        onChange={(e) => ch?.modelSelect(slot, e.target.value)}
      >
        <option value="">
          {ui.emptyMeans === 'auto' ? `自動（いちばん新しいもの${newest ? `: ${newest.name}` : ''}）` : '（未選択）'}
        </option>
        {files.map((f) => (
          <option key={f.name} value={f.name} disabled={ui.needsConfig && !f.has_config}>
            {f.name}
            {!f.has_config && ui.noConfigNote}
          </option>
        ))}
      </select>
      <button onClick={() => ch?.modelList(slot)}>更新</button>
      {files.length === 0 && <span className="dim">{ui.dir} に .onnx がありません</span>}
      {note && <div className="auto-model-note">{note}</div>}
    </div>
  )
}
