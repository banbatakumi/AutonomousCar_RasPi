/**
 * 自動運転ビューの地図パネル — 地図を持つ planner（`slam2d_raceline`/`slam2d_route`、
 * `catalog[].map_ui`）選択時だけ、車体図
 * （`AutoView.tsx`の`.auto-car`）の左に挟む正方形パネル。
 *
 * **地図とグリッドだけ**を見せる。段（EXPLORE/BUILD/LOCATE/RACE）のラベルだけは
 * 「今どこに居るか」を一目で分かるよう残すが、一致度・自己位置・格子サイズ
 * 等の数値パネルは持たない——要求により一旦すべて非表示にした（数値を
 * 見たければ診断タブ、または将来復活させる場合はここに足す）。
 *
 * ## クリックで自己位置探索のヒントを送る
 *
 * `LOCATE`段（保存済み地図から自己位置を復元中）でパネルをクリックすると、
 * その近傍だけに探索を絞り込める（`slam2d.core.localize.GlobalLocalizer`の
 * `hint`）。**他の段（地図作成中・走行中）のクリックは送らない**——planner は
 * 受けたヒントを次の`LOCATE`まで持つので、古いクリックが後の探索を誤った場所へ絞る。
 *
 * **「レーシングライン走行」を押す前（`SlamRaceButtons`でドロップダウンから
 * 地図を選んだだけの状態）でもクリックできる。** この場合`ch.setLocateHint()`
 * が今のplannerインスタンスに意思を記録しつつ、`setPreviewHint()`
 * （`bus/mapPreview.ts`）が地図パネル上に十字マーカーを描く——押す前から
 * 「ここに置いたつもり」が見えないと、地図内の任意の場所からレーシング
 * ライン走行を始められる意味が無い。
 *
 * ## 「地図を削除」は隅のアイコンボタンに畳む
 *
 * 数値パネルが無くなったので、旧`MapPanel`の`.map-actions`のような専用の
 * ボタン列を置く場所が無い。地図に対する操作なので地図パネル自身の上に
 * 置くのが自然、という判断（ユーザー指示により配置は設計者判断）。
 *
 * その左隣に「軌跡のみ削除」（地図・経路・自己位置はそのまま、GUI が描いている
 * 走行軌跡だけを消す。planner には何も送らない）。
 */
import { useShallow } from 'zustand/react/shallow'
import { useNumbers } from '../bus/live'
import { askConfirm } from './ConfirmDialog'
import { mapPreview, setPreviewHint } from '../bus/mapPreview'
import { AVOID, editClick, editDrag, useRouteEdit } from '../bus/routeEdit'
import { clearTrail, MapCanvas } from '../render/MapCanvas'
import type { ControlChannel } from '../ws/control'

const PHASE_LABEL: Record<string, string> = {
  EXPLORE: '地図作成中',
  BUILD: '経路生成中',
  //: 地図・経路ができて自動保存済み。「レーシングライン走行」ボタンが
  //: 押されるまでここで待つ
  DONE: '保存済み・待機中',
  LOCATE: '自己位置を復元中',
  LOCATED: '自己位置を特定済み（走行開始待ち）',
  RACE: '走行中',
  //: `slam2d_route`のミッションの終わり（停止点で止まった／駐車に引き継いだ）
  STOPPED: '停止点で停止',
  PARK: '駐車中',
}

export function AutoMapPanel({ ch }: { ch: ControlChannel | null }) {
  // 8Hz の描き直しで、React の外にある下見の開始・終了（`mapPreview`）も拾う（バッジ・プレビュー名の更新用）
  const phase = useNumbers().auto?.phase || ''
  const { editing, target } = useRouteEdit(useShallow((s) => ({ editing: s.active, target: s.target })))
  const previewing = mapPreview.data !== null
  const label = editing
    ? `経由点を編集中: ${target}`
    : previewing
      ? `下見中: ${mapPreview.name}`
      : (PHASE_LABEL[phase] ?? '待機')

  // 経由点を編集している間（`RoutePanel.tsx`）はクリックを経由点・停止点の配置に使う。
  // それ以外は今までどおり自己位置探索のヒント
  const onWorldClick = (x: number, y: number, pxPerM: number) => {
    // 下見中は経由点の編集に使わない（下見の地図の座標を、planner が読んでいる地図へ保存してしまう）
    if (editing && !previewing) {
      editClick(x, y, pxPerM)
      return
    }
    // **ヒントを送るのは、下見中か自己位置を復元中（LOCATE）のときだけ。** planner は受けた
    // ヒントを次の LOCATE まで持つので、走行中の何気ないクリックまで送ると、後で別の場所から
    // 走り始めたときに探索がそのクリックの周りへ絞られる
    if (!previewing && phase !== 'LOCATE') return
    ch?.setLocateHint(x, y)
    setPreviewHint(x, y)
  }

  return (
    <div className="auto-map">
      <MapCanvas
        onWorldClick={onWorldClick}
        // 「避ける」の編集中だけ、ドラッグで通ってはいけない範囲を囲める
        onWorldDrag={editing && target === AVOID && !previewing ? editDrag : undefined}
      />
      <div className="auto-map-badge">
        <span className={!previewing && phase === 'RACE' ? 'lv-ok' : 'dim'}>{label}</span>
      </div>
      <button className="auto-map-trail" title="軌跡のみ削除（地図は消さない）" onClick={clearTrail}>
        〰
      </button>
      <button
        className="auto-map-clear"
        title="地図を削除"
        disabled={!ch}
        onClick={() => {
          const msg =
            phase === 'RACE'
              ? '走行中です。本当に地図を削除しますか？（次の周期で制動がかかります）'
              : '地図を削除しますか？'
          void askConfirm(msg).then((ok) => {
            if (!ok) return
            ch?.clearMap()
            clearTrail()
          })
        }}
      >
        🗑
      </button>
    </div>
  )
}
