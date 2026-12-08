/**
 * 50Hz で届くデータの置き場。**React の state には入れない。**
 *
 * `docs/system_overview.md` §10.3 のとおり、20〜30Hz のデータを setState すると
 * 再レンダリングで破綻する。流量の多いものは3つに分けて扱う。
 *
 *   1. 点群・カメラ  → ここ（可変オブジェクト）に置き、Canvas が rAF で読む
 *   2. 数値表示      → 8Hz に間引いて `useNumbers()` から配る（人間は 20Hz の数字を読めない）
 *   3. 接続状態・設定 → イベント時だけ zustand（`store/ui.ts`）
 */
import { useSyncExternalStore } from 'react'
import type { ArrowSignalStatus, AutoState, LineScan, LinkDiag, MapData, Scan, TargetTrack, VehicleState } from '../types'

/** 最新値。**書き換わり続けるので、React から直接読まないこと。** */
export const live = {
  vs: null as VehicleState | null,
  /** `vs` が古いか（サーバの `vs_stale`。io_node が止まっても telemetry_node は最後の `vs` を送り直すので、
   *  届いていること自体は新しさを意味しない。レビュー A-3）。未受信・切断中も true */
  vsStale: true,
  scan: null as Scan | null,
  link: null as LinkDiag | null,
  /** planning_node の判断。LiDAR ビューが rAF で読んでギャップを重畳する */
  auto: null as AutoState | null,
  /** `line_trace` が認識している白線の目標点。`CameraView` が rAF で読んで重畳する */
  lineCam: null as LineScan | null,
  /** `follow_object` の追跡結果。`CameraView` が rAF で読んで重畳する */
  track: null as TargetTrack | null,
  /** 矢印信号認識の直近判定。`CameraView` が rAF で読んで前方カメラ映像に重畳し、
   * 設定パネルがライブチューニング用に読む */
  signal: null as ArrowSignalStatus | null,
  /** 地図と経路（`/ws/map`）。**点群と違って変わったときだけ届く**ので、
   *  接続が切れても消さない（`clearLive` で触らない）。最後に見えていた地図が
   *  残っている方が、再接続待ちの間も状況を読める */
  map: null as MapData | null,
  /** テレメトリを最後に受けた時刻（performance.now） */
  lastRxMs: 0,
  /** 実測の受信レート [Hz]。**GUI 側が詰まっていないか**を見るために出す */
  rxHz: 0,
  /** 点群を最後に受けた時刻 */
  lastScanMs: 0,
  scanHz: 0,
  /** planning_node の判断を最後に受けた時刻。**古さで「planner が死んだ」が分かる** */
  lastAutoMs: 0,
  /** ARM が自動解除されるまでの残り [ms]。20Hz で減るのでここに置く */
  armRemainingMs: 0,
  /** RasPi 本体の CPU 温度 ℃。実機以外（シム等）では null */
  piTempC: null as number | null,
  /** ラジコンタブの LiDAR ミニマップの半径 [m]（`LidarMini.tsx`）。
   * ゲームパッドの右スティック上下で rAF ごとに変わるので zustand には置かない
   * （`useDriving.ts`）。既定 3m は元の固定値 `RADIUS_M` を踏襲 */
  lidarMiniZoomM: 3,
}

/**
 * 実際に車へ向かっている指令。20Hz で書き換わるのでここに置く（zustand には入れない）。
 *
 * **自律走行中は planner の値**（`live.auto`）を写す。GUI が送っている生の値
 * （AUTO では速度・舵とも 0）を出すと、走っているのに計器が 0 のままになる。
 */
export const cmdOut = {
  speed: 0, steer: 0, active: false, torqueMode: false, torque: 0,
  /** 今の指令が planner 由来か。計器に「AUTO」と出すために持つ */
  auto: false,
}

let rxCount = 0
let scanCount = 0
let rateT0 = 0

export function noteTelemetry(
  vs: VehicleState | null,
  link: LinkDiag | null,
  scan: Scan | null,
  auto: AutoState | null,
  piTempC: number | null = null,
  lineCam: LineScan | null = null,
  track: TargetTrack | null = null,
  signal: ArrowSignalStatus | null = null,
  /** サーバの `vs_stale`。古い Pi は送らない（undefined）ので、そのときは `vs` の有無だけで決める */
  vsStale: boolean | undefined = undefined,
) {
  const now = performance.now()
  if (vs) live.vs = vs
  live.vsStale = vsStale ?? !vs
  if (link) live.link = link
  live.piTempC = piTempC
  if (auto) {
    live.auto = auto
    live.lastAutoMs = now
  }
  // `auto` と同じ扱い（`line_perception_node` が動いていれば常に非 null）。
  // 見失った（`seen=false`）ことも現在値として届くので、それ自体は上書きしてよい
  if (lineCam) live.lineCam = lineCam
  // `lineCam` と同じ扱い（`cam_track_node` が動いていれば常に非 null）。
  // 未選択・見失いも現在値として届くので、それ自体は上書きしてよい
  if (track) live.track = track
  // `lineCam`/`track` と同じ扱い（`arrow_signal_node` が動いていれば常に非 null）。
  // 非該当・ON/OFFも現在値として届くので、それ自体は上書きしてよい
  if (signal) live.signal = signal
  if (scan) {
    live.scan = scan
    live.lastScanMs = now
    scanCount++
  }
  live.lastRxMs = now
  rxCount++
  if (now - rateT0 >= 1000) {
    const dt = (now - rateT0) / 1000
    live.rxHz = rxCount / dt
    live.scanHz = scanCount / dt
    rxCount = 0
    scanCount = 0
    rateT0 = now
  }
}

export function clearLive() {
  live.vs = null
  live.vsStale = true
  live.scan = null
  live.link = null
  live.auto = null
  live.lineCam = null
  live.track = null
  live.signal = null
  live.rxHz = 0
  live.scanHz = 0
}

// ── 数値表示用の間引き（8Hz） ──────────────────────────────────────

/** 受信が途絶したとみなす時間。これを超えたら数値をグレーにする */
export const STALE_MS = 500
const NUMBERS_HZ = 8

export type Numbers = {
  rev: number
  /** テレメトリそのものが途絶えている（WS の受信が止まった） */
  stale: boolean
  /** `vs`（車両状態）が古い。テレメトリは届いていても io_node が止まっていると true になる。
   *  **車両状態の数字（速度・電圧・舵角…）は `stale || vsStale` で灰色にする**（`vsOld()`） */
  vsStale: boolean
  vs: VehicleState | null
  link: LinkDiag | null
  rxHz: number
  scanHz: number
  scanAgeMs: number
  /** **直近の1周**で欠けていたセクタ数。累積ではない（累積は link 側にある） */
  scanMissing: number
  /** LiDAR の回転数 [°/s]（直近の1周）。未受信なら null */
  scanRotDps: number | null
  out: {
    speed: number; steer: number; active: boolean
    torqueMode: boolean; torque: number; auto: boolean
  }
  /** ARM の自動解除までの残り [ms] */
  armRemainingMs: number
  /** planning_node の判断。**engage していなくても入る** */
  auto: AutoState | null
  /** その判断の古さ [ms]。`Infinity` は未受信 */
  autoAgeMs: number
  /** RasPi 本体の CPU 温度 ℃。実機以外（シム等）では null */
  piTempC: number | null
  /** 矢印信号認識の直近判定。設定パネルのライブチューニング用readout */
  signal: ArrowSignalStatus | null
}

let snapshot: Numbers = {
  rev: 0,
  stale: true,
  vsStale: true,
  vs: null,
  link: null,
  rxHz: 0,
  scanHz: 0,
  scanAgeMs: Infinity,
  scanMissing: 0,
  scanRotDps: null,
  out: { speed: 0, steer: 0, active: false, torqueMode: false, torque: 0, auto: false },
  armRemainingMs: 0,
  auto: null,
  autoAgeMs: Infinity,
  piTempC: null,
  signal: null,
}
const listeners = new Set<() => void>()

/** `out` 以外は浅く、`out` は中身で比べる。**同じなら前のスナップショットを返し続ける**
 *  （8Hz で毎回新しいオブジェクトを作ると、何も変わっていないのに購読している全部が描き直される。P-10） */
function sameNumbers(a: Numbers, b: Numbers): boolean {
  for (const k of Object.keys(b) as (keyof Numbers)[]) {
    if (k === 'rev' || k === 'out') continue
    if (!Object.is(a[k], b[k])) return false
  }
  const ao = a.out
  const bo = b.out
  return ao.speed === bo.speed && ao.steer === bo.steer && ao.active === bo.active
    && ao.torqueMode === bo.torqueMode && ao.torque === bo.torque && ao.auto === bo.auto
}

/** いまの `live` から作る（`rev` は呼び手が決める） */
function buildNumbers(now: number, rev: number): Numbers {
  return {
    rev,
    stale: live.lastRxMs === 0 || now - live.lastRxMs > STALE_MS,
    vsStale: live.vsStale,
    vs: live.vs,
    link: live.link,
    rxHz: live.rxHz,
    scanHz: live.scanHz,
    scanAgeMs: live.lastScanMs ? now - live.lastScanMs : Infinity,
    scanMissing: live.scan ? live.scan.sector_seen.filter((s) => !s).length : 0,
    scanRotDps: live.scan ? live.scan.rot_speed_dps : null,
    out: { ...cmdOut },
    armRemainingMs: live.armRemainingMs,
    auto: live.auto,
    autoAgeMs: live.lastAutoMs ? now - live.lastAutoMs : Infinity,
    piTempC: live.piTempC,
    signal: live.signal,
  }
}

/** 8Hz の刻み。中身が変わったときだけ `snapshot` を差し替えて購読者に知らせる。今のスナップショットを返す */
export function tickNumbers(now = performance.now()): Numbers {
  const next = buildNumbers(now, snapshot.rev + 1)
  if (sameNumbers(snapshot, next)) return snapshot
  snapshot = next
  for (const l of listeners) l()
  return snapshot
}

const numbersTimer = setInterval(() => tickNumbers(), 1000 / NUMBERS_HZ)
// 開発中の HMR でこのモジュールが読み直されるたびに刻みが増えないよう、古い方を止める
import.meta.hot?.dispose(() => clearInterval(numbersTimer))

function subscribe(fn: () => void) {
  listeners.add(fn)
  return () => listeners.delete(fn)
}

/** 数値表示用のスナップショット。8Hz でしか変わらない（中身が同じなら同じ参照）。 */
export function useNumbers(): Numbers {
  return useSyncExternalStore(subscribe, () => snapshot)
}

/**
 * スナップショットの一部だけを購読する。**選んだ値が変わったときだけ**描き直す（P-10）。
 *
 * `sel` は**プリミティブか、スナップショットが既に持っている参照**（`n.link`・`n.auto` など）を返すこと。
 * 毎回新しいオブジェクト・配列を返すと、毎回「変わった」と判定されて無限に描き直す（React の約束）。
 */
export function useNumber<T>(sel: (n: Numbers) => T): T {
  return useSyncExternalStore(subscribe, () => sel(snapshot))
}

/** 車両状態の数字を古いものとして沈めるか（テレメトリ途絶か、`vs` そのものが古い） */
export function vsOld(n: Pick<Numbers, 'stale' | 'vsStale'>): boolean {
  return n.stale || n.vsStale
}
