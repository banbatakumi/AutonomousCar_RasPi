/**
 * 地図ビュー — **世界座標（map フレーム）**の俯瞰。
 *
 * `LidarView` が車両基準なのに対し、こちらは地図が固定で車が動く。座標は
 * `system_overview.md` §7 のまま（x = 前/右、y = 左/上）で、画面では x を右・
 * y を上に取る（数学の教科書と同じ向き。点群ビューのように「上が進行方向」に
 * すると、地図が周回のたびに回って形が読めなくなる）。
 *
 * ## これは「地図生成中だけ見る画面」ではない
 *
 * EXPLORE で地図が育つのを見る画面であると同時に、**RACE 中に自車が
 * レーシングラインのどこに居るか・動的障害物がどこに出たか**を見る画面でもある。
 * どちらも世界座標の情報で、車両基準のビューには置きようがない。
 *
 * ## 描く順序に意味がある
 *
 *   占有格子 → 道路グラフ → 中心線 → 他のグループの経路 → レーシングライン
 *   → 経由点・停止点 → 軌跡 → 障害物 → 自車
 *
 * **後に描いたものほど手前**。判断の材料（格子）より判断の結果（経路）を、
 * それより今の状態（自車・障害物）を上に置く。
 *
 * ## 拡大率は「観測できた範囲」に合わせる
 *
 * 地図の枠は 24m 四方あるが、コースはその一部しか占めない。枠に合わせると
 * 豆粒になるので、`MapData.known`（未知でないセルの外接矩形）に合わせる。
 *
 * ## プレビュー中は地図だけ描き、自車・軌跡・障害物は出さない
 *
 * `bus/mapPreview.ts`の`mapPreview.data`が非nullの間はそちらを描く
 * （「レーシングライン走行」を押す前の下見、`AutoMapPanel.tsx`参照）。
 * プレビュー中の地図に対応する実測の自己位置は無いので、`live.auto`は
 * 読まない——`auto`をnullのままにしておけば、下の`if (auto) {...}`群が
 * 自然に何も描かなくなる。
 *
 * ## 材料が変わったときだけ描く
 *
 * rAF は 60Hz だが、地図は変わったときだけ、planner の判断（自車・障害物）は 10〜20Hz でしか届かない。
 * 地図・判断・経由点の編集・下見・ヒント・ドラッグ中の矩形・画素数が前のフレームと同じなら描かない
 * （`makeRedrawGate`。P-10）。どれも差し替えで更新されるので参照を並べれば足りる。
 */
import { useEffect, useRef } from 'react'
import { live } from '../bus/live'
import { mapPreview } from '../bus/mapPreview'
import { GROUP_COLOR, parseCfg, useRouteEdit, type RouteCfg } from '../bus/routeEdit'
import { VEHICLE as VEHICLE_GEOM } from '../generated/vehicle'
import { rafLoop } from '../hooks/useRaf'
import { makeRedrawGate } from './redrawGate'

/** 車体の描画用寸法 [m]。`LidarView.tsx` と同じ算出方法（`config/vehicle.toml` の
 * `footprint` から生成）。手で数値を書かない。 */
const VEHICLE = {
  wheelbase: VEHICLE_GEOM.wheelbase,
  front: Math.max(...VEHICLE_GEOM.footprint.map(([x]) => x)),
  back: -Math.min(...VEHICLE_GEOM.footprint.map(([x]) => x)),
  width: 2 * Math.max(...VEHICLE_GEOM.footprint.map(([, y]) => Math.abs(y))),
}

const C = {
  bg: '#0b0e11',
  grid: '#161d24',
  gridText: '#3d4852',
  center: '#4a5560',
  trail: '#2f4a5c',
  body: '#2f3d4a',
  bodyLine: '#8fb6d1',
  target: '#5ef0a8',
  obstacle: '#e0574d',
  text: '#8a99a8',
  //: 自己位置ヒント（`bus/mapPreview.ts`の`mapPreview.hint`）。自車（`bodyLine`の
  //: 青系）・障害物（赤）・経路（速度で色分け）のどれとも被らない色にする
  hint: '#ffc63f',
}

/** 速度 [m/s] → 色。**遅い＝赤、速い＝緑**。アウトインアウトが効いているかは
 *  「コーナーで赤く、立ち上がりで緑に戻る」で読む。 */
function speedColor(v: number, lo: number, hi: number): string {
  const t = hi > lo ? Math.max(0, Math.min(1, (v - lo) / (hi - lo))) : 0.5
  const h = 0 + t * 120 // 0=赤 120=緑
  return `hsl(${h}, 75%, 55%)`
}

/** 走った跡（世界座標）。**コンポーネントの外に置く。** タブを切り替えて
 *  戻ってきたときに軌跡が消えていると、走行中の経過を見返せない。 */
const trail: [number, number][] = []
/** 軌跡を消した回数（描き直しの材料。消しても `live.auto` は変わらないので別に数える） */
let trailRev = 0

/** 地図に載っている経路の設定。**文字列が変わったときだけ**解析し直す（毎フレーム
 *  `JSON.parse` しない） */
let cfgText = ''
let cfgParsed: RouteCfg | null = null
function cachedCfg(text: string): RouteCfg | null {
  if (!text) return null
  if (text !== cfgText) {
    cfgText = text
    cfgParsed = parseCfg(text)
  }
  return cfgParsed
}

/** ドラッグ中の矩形（map フレームの2隅 `[x0, y0, x1, y1]`）。指を離すまで描く */
let rubber: number[] | null = null
/** これ以上動いたらクリックではなくドラッグ [画面px] */
const DRAG_PX = 6

/** 軌跡を捨てる。engage し直したとき（＝地図を作り直すとき）に押す。 */
export function clearTrail() {
  trail.length = 0
  trailRev++
}

export function MapCanvas({
  onWorldClick,
  onWorldDrag,
}: {
  /** `pxPerM` は今の拡大率（画面ピクセル/m）。経由点の削除判定を画面の距離で揃えるのに使う */
  onWorldClick?: (x: number, y: number, pxPerM: number) => void
  /** 与えるとドラッグで矩形を選べる（2隅の map フレーム座標）。ドラッグした後のクリックは送らない */
  onWorldDrag?: (x0: number, y0: number, x1: number, y1: number) => void
}) {
  const ref = useRef<HTMLCanvasElement>(null)
  //: 直近フレームの世界→画面変換。`onClick`は描画ループの外（Reactのイベント
  //: ハンドラ）から呼ばれるので、`sx`/`sy`のクロージャではなく`ref`で最新値を渡す
  const xform = useRef({ ox: 0, oy: 0, px: 1 })
  const drag = useRef<{ cx: number; cy: number; moved: boolean } | null>(null)
  const dragged = useRef(false)

  useEffect(() => {
    const cv = ref.current
    if (!cv) return
    const ctx = cv.getContext('2d')
    if (!ctx) return
    // 地図まわりの線のオフスクリーン（何で焼いたかを覚えて、変わったときだけ焼き直す）
    const layer: {
      cv: HTMLCanvasElement | null
      map: object | null
      pw: number; ph: number; ox: number; oy: number; px: number; dpr: number
      pending: string
    } = { cv: null, map: null, pw: 0, ph: 0, ox: 0, oy: 0, px: 0, dpr: 0, pending: '' }
    const gate = makeRedrawGate()

    const draw = () => {
      const dpr = window.devicePixelRatio || 1
      const w = cv.clientWidth
      const h = cv.clientHeight
      // 画素数は整数に丸めて比べる（拡大率が整数でないと `w * dpr` が小数になり、
      // 毎フレーム「違う」と判定してバッキングストアを作り直してしまう）
      const pw = Math.round(w * dpr)
      const ph = Math.round(h * dpr)
      const edit = useRouteEdit.getState()
      // 描く材料。軌跡は `live.auto` が差し替わったときだけ伸びるので、それで足りる
      if (!gate([
        pw, ph, dpr, mapPreview.data, live.map, live.auto, mapPreview.hint, rubber,
        edit.cfg, edit.active, edit.target, trailRev,
      ])) return
      if (cv.width !== pw || cv.height !== ph) {
        cv.width = pw
        cv.height = ph
      }
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
      ctx.fillStyle = C.bg
      ctx.fillRect(0, 0, w, h)

      const previewing = mapPreview.data !== null
      const map = previewing ? mapPreview.data : live.map
      const auto = previewing ? null : live.auto

      // ── 表示範囲を決める。地図が無い間は自車の周り 8m ──
      let box = map?.known
      if (!box) {
        const cx = auto?.pose_x ?? 0
        const cy = auto?.pose_y ?? 0
        box = { x0: cx - 4, y0: cy - 4, x1: cx + 4, y1: cy + 4 }
      }
      const pad = 0.4
      const bw = Math.max(0.5, box.x1 - box.x0 + pad * 2)
      const bh = Math.max(0.5, box.y1 - box.y0 + pad * 2)
      const px = Math.min(w / bw, h / bh)
      const ox = (box.x0 + box.x1) / 2
      const oy = (box.y0 + box.y1) / 2
      // 世界 → 画面。**y を反転**（世界は上が +y、画面は下が +y）
      const sx = (x: number) => w / 2 + (x - ox) * px
      const sy = (y: number) => h / 2 - (y - oy) * px
      xform.current = { ox, oy, px }

      drawGrid(ctx, w, h, sx, sy, px, box)

      // ── 占有格子 ──
      if (map?.bitmap) {
        ctx.imageSmoothingEnabled = false
        ctx.drawImage(
          map.bitmap,
          sx(map.originX),
          sy(map.originY + map.height * map.res),
          map.width * map.res * px,
          map.height * map.res * px,
        )
        ctx.imageSmoothingEnabled = true
      }

      if (map) {
        // 道路グラフ・中心線・各経路・レーシングライン（速度色は区間ごとに引き直すので重い）は、
        // 地図・表示範囲・拡大率・切替待ちの経路が変わったときだけオフスクリーンへ焼き直し、
        // 毎フレームは貼るだけにする。車と軌跡は動くので下で毎フレーム描く
        const pending = auto?.route_pending ?? ''
        const L = layer
        if (!L.cv || L.map !== map || L.pw !== pw || L.ph !== ph || L.ox !== ox || L.oy !== oy
          || L.px !== px || L.dpr !== dpr || L.pending !== pending) {
          const off = L.cv ?? document.createElement('canvas')
          if (off.width !== pw || off.height !== ph) {
            off.width = pw
            off.height = ph
          }
          const oc = off.getContext('2d')
          if (oc) {
            oc.setTransform(1, 0, 0, 1, 0, 0)
            oc.clearRect(0, 0, off.width, off.height)
            oc.setTransform(dpr, 0, 0, dpr, 0, 0)
            drawGraph(oc, map.graph, map.graphBreaks, sx, sy)
            drawPolyline(oc, map.centerline, sx, sy, C.center, 1, [4, 4])
            // 走っていないグループの経路（細く）。今の経路は下の速度色の線が重なる
            for (const [k, pts] of Object.entries(map.routes)) {
              if (k === map.routeActive) continue
              const isPending = pending === k
              drawPolyline(oc, pts, sx, sy, GROUP_COLOR[k] ?? '#888', isPending ? 2 : 1,
                isPending ? [8, 5] : [2, 4], k !== 'stop')
            }
            drawRaceline(oc, map, sx, sy, map.routeActive !== 'stop')
          }
          Object.assign(L, { cv: off, map, pw, ph, ox, oy, px, dpr, pending })
        }
        if (L.cv) ctx.drawImage(L.cv, 0, 0, w, h)
        // 経由点・停止点。**編集中は手元の写し**を、それ以外は地図に載っている設定を描く
        const cfg = edit.cfg ?? cachedCfg(map.routesJson)
        if (cfg) drawRouteCfg(ctx, cfg, sx, sy, edit.active ? edit.target : '')
      }
      if (rubber) {
        const [x0, y0, x1, y1] = rubber as [number, number, number, number]
        ctx.fillStyle = 'rgba(224, 87, 77, 0.2)'
        ctx.fillRect(sx(Math.min(x0, x1)), sy(Math.max(y0, y1)), Math.abs(x1 - x0) * px,
          Math.abs(y1 - y0) * px)
        ctx.setLineDash([5, 4])
        ctx.strokeStyle = '#e0574d'
        ctx.lineWidth = 1.5
        ctx.strokeRect(sx(Math.min(x0, x1)), sy(Math.max(y0, y1)), Math.abs(x1 - x0) * px,
          Math.abs(y1 - y0) * px)
        ctx.setLineDash([])
      }

      // ── 軌跡。**地図が無い段でも自分がどう走ったかは見たい** ──
      if (auto && (auto.pose_x || auto.pose_y)) {
        const t = trail
        const last = t[t.length - 1]
        if (!last || Math.hypot(auto.pose_x - last[0], auto.pose_y - last[1]) > 0.05) {
          t.push([auto.pose_x, auto.pose_y])
          if (t.length > 4000) t.shift()
        }
        ctx.beginPath()
        for (let i = 0; i < t.length; i++) {
          const p = t[i]!            // 添字は length 未満なので必ず在る
          if (i === 0) ctx.moveTo(sx(p[0]), sy(p[1]))
          else ctx.lineTo(sx(p[0]), sy(p[1]))
        }
        ctx.strokeStyle = C.trail
        ctx.lineWidth = 1.5
        ctx.stroke()
      }

      if (auto) {
        drawObstacles(ctx, auto.obstacles ?? [], sx, sy, px)
        if (auto.phase === 'RACE' && (auto.target_x || auto.target_y)) {
          ctx.beginPath()
          ctx.arc(sx(auto.target_x), sy(auto.target_y), 4, 0, Math.PI * 2)
          ctx.strokeStyle = C.target
          ctx.lineWidth = 2
          ctx.stroke()
        }
        drawVehicle(ctx, auto.pose_x, auto.pose_y, auto.pose_yaw, sx, sy, px)
      }
      if (mapPreview.hint) drawHint(ctx, mapPreview.hint.x, mapPreview.hint.y, sx, sy)
      drawScale(ctx, w, h, px)
    }
    return rafLoop(draw)
  }, [])

  // 画面座標 → 世界座標。`sx`/`sy`の逆変換（中心基準、yは反転）
  const toWorld = (clientX: number, clientY: number): [number, number] => {
    const rect = ref.current!.getBoundingClientRect()
    const { ox, oy, px } = xform.current
    return [ox + (clientX - rect.left - rect.width / 2) / px,
      oy - (clientY - rect.top - rect.height / 2) / px]
  }

  const handleClick = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (dragged.current) {
      dragged.current = false        // ドラッグの終わりに来るクリックは捨てる
      return
    }
    if (!onWorldClick || !ref.current) return
    const [wx, wy] = toWorld(e.clientX, e.clientY)
    onWorldClick(wx, wy, xform.current.px)
  }

  const onPointerDown = (e: React.PointerEvent<HTMLCanvasElement>) => {
    // ドラッグの後にクリックが来ない環境（タッチ）でも、次のクリックを捨てないよう押すたびに戻す
    dragged.current = false
    if (!onWorldDrag || e.button !== 0) return
    drag.current = { cx: e.clientX, cy: e.clientY, moved: false }
    e.currentTarget.setPointerCapture(e.pointerId)
  }
  const onPointerMove = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const d = drag.current
    if (!d || !ref.current) return
    if (!d.moved && Math.hypot(e.clientX - d.cx, e.clientY - d.cy) < DRAG_PX) return
    d.moved = true
    rubber = [...toWorld(d.cx, d.cy), ...toWorld(e.clientX, e.clientY)]
  }
  const onPointerUp = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const d = drag.current
    drag.current = null
    rubber = null
    if (!d?.moved || !onWorldDrag || !ref.current) return
    dragged.current = true
    onWorldDrag(...toWorld(d.cx, d.cy), ...toWorld(e.clientX, e.clientY))
  }
  const onPointerCancel = () => {
    drag.current = null
    rubber = null
  }

  return (
    <canvas
      ref={ref}
      className="map-canvas"
      // ドラッグで選ぶ間は、タッチでページがスクロール・拡大しないようにする
      style={onWorldDrag ? { touchAction: 'none' } : undefined}
      onClick={onWorldClick ? handleClick : undefined}
      onPointerDown={onPointerDown}
      onPointerMove={onPointerMove}
      onPointerUp={onPointerUp}
      onPointerCancel={onPointerCancel}
    />
  )
}

function drawGrid(
  ctx: CanvasRenderingContext2D,
  w: number,
  h: number,
  sx: (x: number) => number,
  sy: (y: number) => number,
  px: number,
  box: { x0: number; y0: number; x1: number; y1: number },
) {
  // 1m 刻み。狭いときだけ 0.5m にする
  const step = px > 90 ? 0.5 : px > 25 ? 1 : 2
  ctx.strokeStyle = C.grid
  ctx.lineWidth = 1
  ctx.beginPath()
  for (let x = Math.floor(box.x0 / step) * step; x <= box.x1 + step; x += step) {
    ctx.moveTo(sx(x), 0)
    ctx.lineTo(sx(x), h)
  }
  for (let y = Math.floor(box.y0 / step) * step; y <= box.y1 + step; y += step) {
    ctx.moveTo(0, sy(y))
    ctx.lineTo(w, sy(y))
  }
  ctx.stroke()
  // 原点（SLAM の起点 ＝ engage した場所）
  ctx.strokeStyle = C.gridText
  ctx.beginPath()
  ctx.moveTo(sx(0) - 6, sy(0))
  ctx.lineTo(sx(0) + 6, sy(0))
  ctx.moveTo(sx(0), sy(0) - 6)
  ctx.lineTo(sx(0), sy(0) + 6)
  ctx.stroke()
}

function drawPolyline(
  ctx: CanvasRenderingContext2D,
  pts: Float64Array,
  sx: (x: number) => number,
  sy: (y: number) => number,
  color: string,
  width: number,
  dash: number[] = [],
  closed = true,
) {
  if (pts.length < 4) return
  ctx.setLineDash(dash)
  ctx.beginPath()
  // `i + 1 < length` で回しているので、`i` と `i+1` はどちらも範囲内
  for (let i = 0; i + 1 < pts.length; i += 2) {
    const x = sx(pts[i]!)
    const y = sy(pts[i + 1]!)
    if (i === 0) ctx.moveTo(x, y)
    else ctx.lineTo(x, y)
  }
  if (closed) ctx.closePath()
  ctx.strokeStyle = color
  ctx.lineWidth = width
  ctx.stroke()
  ctx.setLineDash([])
}

/** レーシングラインを**速度で色分け**して描く。
 *  1本の線を色だけ変えると継ぎ目が切れるので、区間ごとに引き直す。 */
function drawRaceline(
  ctx: CanvasRenderingContext2D,
  map: { raceline: Float64Array; racelineV: Float64Array },
  sx: (x: number) => number,
  sy: (y: number) => number,
  closed = true,
) {
  const p = map.raceline
  const v = map.racelineV
  if (p.length < 4) return
  let lo = Infinity
  let hi = -Infinity
  for (const s of v) {
    if (s < lo) lo = s
    if (s > hi) hi = s
  }
  const n = p.length / 2
  ctx.lineWidth = 3
  ctx.lineCap = 'round'
  // 開いた経路（停止点へ向かう経路）は終点→始点をつながない
  for (let i = 0; i < (closed ? n : n - 1); i++) {
    const j = (i + 1) % n
    ctx.beginPath()
    // `n = p.length / 2` なので `i*2+1` も `j*2+1` も範囲内（`j` は環状に折り返す）
    ctx.moveTo(sx(p[i * 2]!), sy(p[i * 2 + 1]!))
    ctx.lineTo(sx(p[j * 2]!), sy(p[j * 2 + 1]!))
    ctx.strokeStyle = v.length > i ? speedColor(v[i]!, lo, hi) : '#ffc63f'
    ctx.stroke()
  }
  ctx.lineCap = 'butt'
}

/** 道路グラフ（`slam2d_route`）。**判断の材料**なので格子の次に、目立たない色で描く。
 *  分岐・合流の節点は小さな点で示す（エッジの端がそれ）。 */
function drawGraph(
  ctx: CanvasRenderingContext2D,
  pts: Float64Array,
  breaks: number[],
  sx: (x: number) => number,
  sy: (y: number) => number,
) {
  const n = pts.length / 2
  if (n < 2) return
  ctx.strokeStyle = '#3a4a58'
  ctx.lineWidth = 1
  ctx.beginPath()
  for (let b = 0; b < breaks.length; b++) {
    const i0 = breaks[b]!
    const i1 = b + 1 < breaks.length ? breaks[b + 1]! : n
    for (let i = i0; i < i1; i++) {
      const x = sx(pts[i * 2]!)
      const y = sy(pts[i * 2 + 1]!)
      if (i === i0) ctx.moveTo(x, y)
      else ctx.lineTo(x, y)
    }
  }
  ctx.stroke()
  ctx.fillStyle = '#6b7c8c'
  for (const i0 of breaks) {
    ctx.beginPath()
    ctx.arc(sx(pts[i0 * 2]!), sy(pts[i0 * 2 + 1]!), 2.5, 0, Math.PI * 2)
    ctx.fill()
  }
}

/** 経由点（グループの色の番号付き丸）と停止点（名前付きの四角＋向きの矢印）。
 *  `editing` は今編集している対象（強調して描く）。 */
function drawRouteCfg(
  ctx: CanvasRenderingContext2D,
  cfg: RouteCfg,
  sx: (x: number) => number,
  sy: (y: number) => number,
  editing: string,
) {
  ctx.font = '10px ui-monospace, monospace'
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  for (const [g, pts] of Object.entries(cfg.groups)) {
    const col = GROUP_COLOR[g] ?? '#888'
    const hot = editing === g
    pts.forEach((p, i) => {
      const cx = sx(p[0]!)
      const cy = sy(p[1]!)
      ctx.beginPath()
      ctx.arc(cx, cy, hot ? 8 : 6, 0, Math.PI * 2)
      ctx.fillStyle = hot ? col : `${col}66`
      ctx.fill()
      ctx.strokeStyle = col
      ctx.lineWidth = 1.5
      ctx.stroke()
      ctx.fillStyle = hot ? '#0b0e11' : '#e8e8e8'
      ctx.fillText(`${hot ? '' : g}${i + 1}`, cx, cy)
      if (p.length > 2 && p[2] !== null && p[2] !== undefined) {
        const a = p[2]
        ctx.beginPath()
        ctx.moveTo(cx + Math.cos(a) * 9, cy - Math.sin(a) * 9)
        ctx.lineTo(cx + Math.cos(a) * 16, cy - Math.sin(a) * 16)
        ctx.strokeStyle = col
        ctx.stroke()
      }
    })
  }
  // 避ける範囲（赤い半透明の矩形）
  ctx.fillStyle = editing === 'avoid' ? 'rgba(224, 87, 77, 0.35)' : 'rgba(224, 87, 77, 0.2)'
  ctx.strokeStyle = '#e0574d'
  ctx.lineWidth = editing === 'avoid' ? 2 : 1
  for (const [x0, y0, x1, y1] of cfg.avoid_rects ?? []) {
    const rx = sx(x0!)
    const ry = sy(y1!)
    const rw = sx(x1!) - rx
    const rh = sy(y0!) - ry
    ctx.fillRect(rx, ry, rw, rh)
    ctx.strokeRect(rx, ry, rw, rh)
  }
  // 避ける点（赤い×）
  ctx.lineWidth = editing === 'avoid' ? 3 : 2
  for (const [x, y] of cfg.avoid ?? []) {
    const cx = sx(x!)
    const cy = sy(y!)
    ctx.beginPath()
    ctx.moveTo(cx - 7, cy - 7)
    ctx.lineTo(cx + 7, cy + 7)
    ctx.moveTo(cx + 7, cy - 7)
    ctx.lineTo(cx - 7, cy + 7)
    ctx.stroke()
  }
  for (const [name, st] of Object.entries(cfg.stops)) {
    const cx = sx(st.x)
    const cy = sy(st.y)
    const hot = editing === name
    ctx.strokeStyle = hot ? '#ffffff' : '#c8c8c8'
    ctx.lineWidth = hot ? 2.5 : 1.5
    ctx.strokeRect(cx - 7, cy - 7, 14, 14)
    if (st.yaw !== null) {
      ctx.beginPath()
      ctx.moveTo(cx, cy)
      ctx.lineTo(cx + Math.cos(st.yaw) * 18, cy - Math.sin(st.yaw) * 18)
      ctx.stroke()
    }
    ctx.fillStyle = '#e8e8e8'
    ctx.fillText(`${name}${st.mode === 'park' ? '🅿' : ''}`, cx, cy - 14)
  }
  ctx.textAlign = 'start'
  ctx.textBaseline = 'alphabetic'
}

/** 動的障害物。**半径ぶんの円**で描く（点で描くと大きさが読めない）。 */
function drawObstacles(
  ctx: CanvasRenderingContext2D,
  flat: number[],
  sx: (x: number) => number,
  sy: (y: number) => number,
  px: number,
) {
  // `[x, y, r]` の3つ組。`i + 2 < length` で回すので3要素とも範囲内
  for (let i = 0; i + 2 < flat.length; i += 3) {
    ctx.beginPath()
    ctx.arc(sx(flat[i]!), sy(flat[i + 1]!), Math.max(3, flat[i + 2]! * px), 0, Math.PI * 2)
    ctx.fillStyle = `${C.obstacle}55`
    ctx.fill()
    ctx.strokeStyle = C.obstacle
    ctx.lineWidth = 1.5
    ctx.stroke()
  }
}

function drawVehicle(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  yaw: number,
  sx: (v: number) => number,
  sy: (v: number) => number,
  px: number,
) {
  const W = VEHICLE.width * px
  const front = VEHICLE.front * px
  const back = VEHICLE.back * px
  ctx.save()
  ctx.translate(sx(x), sy(y))
  // 世界の反時計回り正 → 画面は y 反転なので符号を返す
  ctx.rotate(-yaw)
  ctx.beginPath()
  ctx.rect(-back, -W / 2, front + back, W)
  ctx.fillStyle = C.body
  ctx.fill()
  ctx.strokeStyle = C.bodyLine
  ctx.lineWidth = 1.5
  ctx.stroke()
  // 車輪（後輪は車軸＝原点、前輪は wheelbase 前方）
  const wl = 2 * VEHICLE_GEOM.wheelRadius * px
  const ww = VEHICLE_GEOM.wheelWidth * px
  ctx.fillStyle = C.bodyLine
  for (const ax of [0, VEHICLE.wheelbase]) {
    for (const side of [-1, 1]) {
      ctx.fillRect(ax * px - wl / 2, (side * VEHICLE_GEOM.track * px) / 2 - ww / 2, wl, ww)
    }
  }
  // 前を示す線
  ctx.beginPath()
  ctx.moveTo(0, 0)
  ctx.lineTo(front, 0)
  ctx.stroke()
  ctx.restore()
}

/** 自己位置ヒント（`bus/mapPreview.ts`）。**十字＋輪**にして、点だけより
 *  地図上で見失いにくくする（`drawObstacles`の塗り円と紛れないよう輪だけ）。 */
function drawHint(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  sx: (v: number) => number,
  sy: (v: number) => number,
) {
  const cx = sx(x)
  const cy = sy(y)
  ctx.strokeStyle = C.hint
  ctx.lineWidth = 2
  ctx.beginPath()
  ctx.arc(cx, cy, 8, 0, Math.PI * 2)
  ctx.moveTo(cx - 12, cy)
  ctx.lineTo(cx - 4, cy)
  ctx.moveTo(cx + 4, cy)
  ctx.lineTo(cx + 12, cy)
  ctx.moveTo(cx, cy - 12)
  ctx.lineTo(cx, cy - 4)
  ctx.moveTo(cx, cy + 4)
  ctx.lineTo(cx, cy + 12)
  ctx.stroke()
}

function drawScale(ctx: CanvasRenderingContext2D, w: number, h: number, px: number) {
  const meters = px > 90 ? 0.5 : px > 25 ? 1 : 5
  const len = meters * px
  const x = w - len - 16
  const y = h - 16
  ctx.strokeStyle = C.text
  ctx.lineWidth = 2
  ctx.beginPath()
  ctx.moveTo(x, y)
  ctx.lineTo(x + len, y)
  ctx.moveTo(x, y - 4)
  ctx.lineTo(x, y + 4)
  ctx.moveTo(x + len, y - 4)
  ctx.lineTo(x + len, y + 4)
  ctx.stroke()
  ctx.fillStyle = C.text
  ctx.font = '11px ui-monospace, monospace'
  ctx.fillText(`${meters}m`, x + len / 2 - 8, y - 6)
}
