/**
 * 画面の骨格。タブは4枚（`system_overview.md` §10.2）。
 *
 *   ラジコン   運転を楽しむための画面。メータ主体、設定は歯車から
 *   自動運転   自律走行の監視・デバッグ。指令と実測を数値で並べる（Phase 3 で中身が育つ）
 *   診断       現在値と時系列。走行画面から外した数字と記録ファイル一覧はすべてここ
 *   システム同定  実車試験
 *
 * **既定はラジコン。** 自動運転は Phase 3 以降にならないと中身が無く、
 * 今開いて意味があるのはラジコンのため。
 *
 * 「地図生成」タブは持たない。世界座標の地図は自動運転タブの
 * `AutoMapPanel`（車体図の左、SLAMモード選択時だけ表示）に置く——モード選択・engageの入口を1箇所に保つ（`AutoPanel.tsx`）
 * のと同じ理由で、地図の操作もその画面に集約する。
 *
 * 「ログ」タブも同じ理由で持たない。録画の開始・停止は `LogControls`、
 * ファイル一覧は診断タブ（`components/diag/pages/LogsPage.tsx`）に置く——録るかどうかは
 * どのタブを見ていても意思表示できる方が自然で、一覧は診断タブと同じ「後から追う」場所のため。
 */
import { useEffect, useRef, useState } from 'react'
import { ConfirmHost } from './components/ConfirmDialog'
import { DriveControls } from './components/DriveControls'
import { ErrorBoundary } from './components/ErrorBoundary'
import { LogControls } from './components/LogControls'
import { SplashEmblem } from './components/SplashEmblem'
import { StatusBar } from './components/StatusBar'
import { live } from './bus/live'
import { useEngineSound } from './hooks/useEngineSound'
import { useParkBeep } from './hooks/useParkBeep'
import { useDriving } from './input/useDriving'
import { isTextEntry } from './input/useKeyboardInput'
import type { DrivingSettings } from './store/settings'
import { MSGS_SCHEMA } from './generated/msgs'
import { notify } from './store/notice'
import { useUi } from './store/ui'
import { MODEL_SLOTS, type ControlStatus, type ModelSlot, type ModelStatus } from './types'
import { AutoView } from './views/AutoView'
import { DiagView } from './views/DiagView'
import { RcView } from './views/RcView'
import { SysIdView } from './views/SysIdView'
import { ControlChannel } from './ws/control'
import { connectMap } from './ws/map'
import { connectTelemetry } from './ws/telemetry'

/** status から種類ごとのモデルの選択を拾う（`MODEL_SLOTS`。古いサーバに無い種類は null） */
function modelsOf(s: ControlStatus): Record<ModelSlot, ModelStatus | null> {
  return Object.fromEntries(MODEL_SLOTS.map((k) => [k, s[k] ?? null])) as Record<ModelSlot, ModelStatus | null>
}

/** 車が ARM 状態か（テレメトリ上の実際の状態） */
const isArmed = () => !!live.vs?.armed

const TABS = ['ラジコン', '自動運転', '診断', 'システム同定'] as const
type Tab = (typeof TABS)[number]

/** タブの下に小さく添える英字（レース用ダッシュのページ名の流儀）。意味は日本語の方が正 */
const TAB_SUB: Record<Tab, string> = {
  ラジコン: 'DRIVE',
  自動運転: 'AUTO',
  診断: 'DIAG',
  システム同定: 'CALIB',
}

/** 操縦しうるタブ。ここでだけ灯火・ファン操作（`DriveControls`）を出す（診断では邪魔になる） */
const DRIVING_TABS: Tab[] = ['ラジコン', '自動運転', 'システム同定']

export function App() {
  const [tab, setTab] = useState<Tab>('ラジコン')
  const [showSplash, setShowSplash] = useState(true)
  const [ch, setCh] = useState<ControlChannel | null>(null)
  const chRef = useRef<ControlChannel | null>(null)
  const set = useUi((s) => s.set)
  // 運転設定（driveMode/maxSpeed等）は「接続直後に届いた保存値を1回だけ取り込む」
  // 片方向寄りの同期（`ws/control.ts` の `setDriveSettings` 参照）。毎回の `status` で
  // 上書きすると、操作中に他クライアントのstatus echoでスライダーが巻き戻りかねない
  const driveSettingsSynced = useRef(false)

  useEffect(() => {
    const stopTelemetry = connectTelemetry(
      (open) => set({ telemetryOpen: open }),
      // **Pi 側だけ新しくなった状態。** 描き続けるほうが危ないので、
      // `ws/telemetry.ts` はフレームを捨てている。ここは知らせるだけ
      (got) => {
        console.error(
          `テレメトリの型定義が食い違っています（Pi: 0x${got.toString(16)}）。` +
            'gui を再ビルドしてください: npm run build',
        )
        set({ schemaMismatch: true })
      },
    )
    // 地図は**変わったときだけ**届く別チャンネル。タブを開いていなくても繋いでおく
    // （後から地図タブを開いた人に、その時点の1枚が出ている必要がある）
    const stopMap = connectMap((open) => set({ mapOpen: open }))

    const c: ControlChannel = new ControlChannel({
      onOpenChange: (open) => {
        set({ controlOpen: open, ...(open ? {} : { hasControl: false }) })
        // つなぎ直すたびに「まだ取り込んでいない」へ戻す（再接続で新しい保存値が
        // 来ているかもしれないため）
        if (open) driveSettingsSynced.current = false
      },
      // **操縦権が自分かどうかは名前の一致で判定する。**
      // 「誰かが持っている」だけだと2枚目のタブが自分だと誤認する
      onStatus: (s) => {
        // 型定義の札。テレメトリと同じ照合を、こちらのチャンネルでも行う
        // （古い Pi は札を送らない → 版が違うとして扱う）
        if (s.schema !== MSGS_SCHEMA && !useUi.getState().schemaMismatch) {
          console.error(
            `status の型定義が食い違っています（Pi: ${s.schema == null ? 'なし' : '0x' + s.schema.toString(16)}）。` +
              'Pi と GUI の版が違います',
          )
          set({ schemaMismatch: true })
        }
        // `?catalog=changed` で繋いでいるので、`auto.catalog` は接続時の1通目にしか載らない。
        // 載っていない status では前の宣言を保つ（`auto` を丸ごと置き換えない）
        // 自分が持っていた操縦権が外れたら、その理由を出す（自分で解放したときは理由が空）
        const hadControl = useUi.getState().hasControl
        if (hadControl && !(s.has_controller && s.controller === c.id) && s.released_reason) {
          notify(`操縦権が外れました: ${s.released_reason}`)
        }
        const prevCatalog = useUi.getState().auto?.catalog
        const auto = s.auto.catalog ? s.auto : { ...s.auto, catalog: prevCatalog ?? [] }
        set({
          status: s,
          hasControl: s.has_controller && s.controller === c.id,
          deniedBy: s.has_controller && s.controller !== c.id ? s.controller : null,
          ...(s.has_controller && s.controller === c.id ? { deniedReason: null } : {}),
          sfl: s.sfl,
          mcap: s.mcap,
          video: s.video ?? null,
          auto,
          fan: s.fan,
          cameraConfig: s.camera_config,
          signalConfig: s.signal_config,
          models: modelsOf(s),
        })
        if (!driveSettingsSynced.current && Object.keys(s.drive_settings ?? {}).length > 0) {
          driveSettingsSynced.current = true
          // **走行中（ARM 中）の再接続では取り込まない。** Wi-Fi の瞬断で繋ぎ直すたびに Pi の
          // 保存値で最高速・舵角などが走行中に書き換わるのを防ぐ。DISARM 中だけ取り込む
          // （ARM 中に変えた手元の値は、次の変更時に Pi へ送られる）
          const driving = useUi.getState().armRequested || isArmed()
          if (!driving) useUi.getState().setSettings(s.drive_settings as Partial<DrivingSettings>)
        }
      },
      onDenied: (holder, reason) => {
        if (reason === 'auto_engage' || reason === 'auto_busy') {
          set({ autoDenial: { reason, seq: (useUi.getState().autoDenial?.seq ?? 0) + 1 } })
        }
        if (reason === 'auto_busy') {
          // 自律走行中の操作は操縦者だけが行える。操縦権は変わらないので hasControl は触らない
          notify(`自律走行中は操縦者（${holder || '不明'}）以外は設定を変えられません（解除だけ可）`)
          return
        }
        // 書き込みの拒否（操縦権は変わらない）。`telemetry_node` の `OPERATOR_ONLY_KINDS`
        if (reason === 'operator_only') {
          notify(`操縦者（${holder || '不明'}）がいる間は、この設定は操縦者だけが変えられます`)
          return
        }
        if (reason === 'write_bad_token') {
          notify('設定を変えられません（トークンが違います）', 'bad')
          return
        }
        set({ deniedBy: holder, deniedReason: reason ?? null, hasControl: false })
        if (reason === 'bad_token') notify('操縦権を取れません（トークンが違います）', 'bad')
        else if (reason === 'auto_engage') notify('自律走行の engage には操縦権が要ります')
        else notify(`操縦権を取れません（操縦者: ${holder || '不明'}）`)
      },
      onRtt: (v) => set({ wsRttMs: v }),
      onLogs: (files) => set({ logFiles: files }),
      onModels: (slot, files) => set({ modelFiles: { ...useUi.getState().modelFiles, [slot]: files } }),
      onEstopPending: (pending) => set({ estopPending: pending }),
      onSignalModels: (files) => set({ signalModelFiles: files }),
      onMaps: (files) => set({ mapFiles: files }),
      onLogsDeleteResult: (error) => notify(`記録の削除に失敗: ${error || '理由不明'}`, 'bad'),
      onShutdownDenied: (reason) =>
        notify(
          reason === 'armed'
            ? 'ARM 中はシャットダウンできません（先に E-STOP か ARM 解除）'
            : `シャットダウンを拒否されました（${reason}）`,
          'bad',
        ),
      onMapsSaveResult: (ok, error) => set({ mapSaveResult: { ok, error } }),
      onMapsClearGripResult: (ok, error) =>
        notify(
          ok
            ? '学習値を消しました（次にこの地図で走ると学習をやり直します）'
            : `学習値を消せませんでした: ${error || '理由不明'}`,
          ok ? undefined : 'bad',
        ),
    })
    chRef.current = c
    setCh(c)

    const ping = window.setInterval(() => c.ping(), 1000)
    return () => {
      window.clearInterval(ping)
      c.close()
      stopTelemetry()
      stopMap()
    }
  }, [set])

  // 数字キー 1〜4 でタブを切り替える（操縦キーとは重ならない。文字を打つ欄では効かせない）
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.repeat || e.altKey || e.ctrlKey || e.metaKey || e.shiftKey) return
      if (e.target instanceof HTMLElement && isTextEntry(e.target)) return
      const i = ['Digit1', 'Digit2', 'Digit3', 'Digit4'].indexOf(e.code)
      const next = TABS[i]
      if (next) setTab(next)
    }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [])

  // **タブに関係なく操縦は生きている。** 診断タブを見ている間に急に止まると事故になる
  useDriving(ch)
  // GUI 演出のみ（車両側には無関係）。`ui.engineSoundOn` の間だけ鳴る
  useEngineSound()
  // クリアランスソナーの音。ARM 中だけ、どのタブでも鳴る（`hooks/useParkBeep.ts`）
  useParkBeep()

  // タブの中身の描画が落ちたとき（`ErrorBoundary`）。何が表示できていないか分からないまま
  // 走らせないよう、車を止める。`StatusBar` と `useDriving` は境界の外なので生きている
  const stopOnRenderError = () => {
    ch?.estop()
    useUi.getState().disarm('画面の表示エラーで停止')
  }

  return (
    <div className="app">
      {showSplash && <SplashEmblem onDone={() => setShowSplash(false)} />}
      <ConfirmHost />
      <StatusBar
        // **ARM も下ろす。** サーバの E-Stop は操縦権を外すだけなので、ARM を保持したままだと
        // すぐに取り直して走り続ける（Esc・パッドの × と同じ扱いにする）
        onEstop={() => {
          ch?.estop()
          useUi.getState().disarm('E-STOP ボタン')
        }}
        onShutdown={() => ch?.shutdown()}
        variant={tab === 'ラジコン' ? 'rc' : 'full'}
      />
      <nav className="tabs">
        <div className="tabset" role="tablist">
          {TABS.map((t, i) => (
            <button
              key={t}
              role="tab"
              aria-selected={t === tab}
              className={`tab ${t === tab ? 'on' : ''}`}
              onClick={() => setTab(t)}
              title={`${i + 1} キーでも切り替わる`}
            >
              <span className="tab-key">{i + 1}</span>
              <span className="tab-name">{t}</span>
              <span className="tab-sub">{TAB_SUB[t]}</span>
            </button>
          ))}
        </div>
        <ErrorBoundary name="記録" compact>
          <LogControls ch={ch} />
        </ErrorBoundary>
        <div className="spacer" />
        {DRIVING_TABS.includes(tab) && (
          <ErrorBoundary name="灯火" compact>
            <DriveControls hideLight={tab === 'ラジコン'} />
          </ErrorBoundary>
        )}
      </nav>

      {/* `key` をタブにしてあるので、タブを替えれば落ちた表示は作り直される */}
      {tab !== 'システム同定' && (
        <ErrorBoundary key={tab} name={tab} onError={stopOnRenderError}>
          {tab === 'ラジコン' ? (
            <RcView ch={ch} />
          ) : tab === '自動運転' ? (
            <AutoView ch={ch} />
          ) : (
            <DiagView ch={ch} />
          )}
        </ErrorBoundary>
      )}
      {/* **システム同定だけは外さずに隠す。** 試験の進行（終了の検知→解除→記録の停止）と
          記録のバッファをこのビューが持っているので、試験中に他のタブを見に行って外すと、
          記録が捨てられ、試験も終わりを検知されないまま残る */}
      <div style={{ display: tab === 'システム同定' ? 'contents' : 'none' }}>
        <ErrorBoundary name="システム同定" onError={stopOnRenderError}>
          <SysIdView ch={ch} />
        </ErrorBoundary>
      </div>
    </div>
  )
}
