/**
 * ステータスバー — 層 B（常時周辺視）。**横目で追える情報だけ**を置く。
 *
 * ここに数字を増やすと読めなくなるので、載せるのは
 * 「状態が変わったら即座に気づきたいもの」に限る。
 *
 * 通信の生の数字（UART/WS の RTT、受信 Hz、CRC/loss）は**平常時はどのタブでも畳む**
 * （診断タブに同じ数字が全部あるので重複させない）。リンクが劣化したときだけ1つのピルにまとめて出す。
 *
 * health（OK/DEGRADED等）は**variantに関係なく常に出す**（正常なことも一目で分かる方が良い）。
 *
 * ## variant='rc'（ラジコンタブ）でも残っている違い
 *
 * TC/TVのピルは引き続き `variant === 'full'` のときだけ出す。ラジコンでは同じ介入を
 * `AssistLamps`（映像下のランプ）が別の見た目で常時出しているので、ピルまで出すと重複する。
 *
 * E-STOP・ARM・ラッチ警告・接続断・Wi-Fi・health・自動停止 は variant に関係なく必ず出す
 * （自動停止はタブごとに場所が違うと分かりにくいので統一している）。
 */
import { useNumbers } from '../bus/live'
import { MODE_NAME, healthLevel, ms, rttLevel } from '../format'
import { armBlockReason, armBlockedOnlyByInhibit, useUi } from '../store/ui'
import { GUI_VERSION, versionLabel, versionMismatch } from '../version'
import { useShallow } from 'zustand/react/shallow'
import { askConfirm } from './ConfirmDialog'
import { WifiIcon } from './WifiIcon'

export type StatusVariant = 'full' | 'rc'

export function StatusBar({
  onEstop,
  onShutdown,
  variant = 'full',
}: {
  onEstop: () => void
  onShutdown: () => void
  variant?: StatusVariant
}) {
  const n = useNumbers()
  const ui = useUi(
    useShallow((s) => ({
      armRequested: s.armRequested,
      controlOpen: s.controlOpen,
      disarmReason: s.disarmReason,
      estopPending: s.estopPending,
      notice: s.notice,
      schemaMismatch: s.schemaMismatch,
      settings: s.settings,
      status: s.status,
      telemetryOpen: s.telemetryOpen,
    })),
  )
  const vs = n.vs
  const link = n.link

  const health = link?.health ?? 'INIT'
  const mode = MODE_NAME[vs?.mode ?? 0]
  const rtt = rttLevel(link?.cmd_rtt_ms)
  // ラジコンでも「通信が怪しい」ことだけは伝える。数字ではなく1つのピルで
  const linkBad = health !== 'OK' && health !== 'INIT'
  const linkPoor = linkBad || rtt !== 'ok' || n.stale
  // テレメトリは届いているのに `vs` が古い＝io_node が止まっている疑い（A-3）。途絶のピルとは別に出す
  const vsOnlyStale = !n.stale && n.vsStale && ui.telemetryOpen
  const piVersion = ui.status?.version
  const verMismatch = versionMismatch(GUI_VERSION, piVersion)

  // ラッチ系は health より目立たせる。**人間が物理操作しないと戻らない**ため
  const latches: string[] = []
  if (link?.estop_active) latches.push('E-STOP 発動中 — 車両のボタン2を押すまで解除されません')
  if (link?.drive_power_locked) latches.push('駆動電源ラッチ — 電源を入れ直してください')
  if (vs && !vs.steer_center_valid) latches.push('ステア原点が未保存 — 走行禁止')
  if (link?.protocol_match === false) latches.push('プロトコル版数が不一致')
  // STM32 が GPIO6 のハートビートを一度も検出していない＝E-Stop の層が働いていない。
  // 自動停止のセンサが両方使えないときは、近づいても止まらない
  if (link?.no_heartbeat) latches.push('STM32 がハートビートを検出していません — E-Stop が効かない可能性があります（ARM は封印されます）')
  if (link?.auto_stop_blind) latches.push('自動停止のセンサ（LiDAR・前後の超音波）がすべて使えません — 障害物の手前で止まりません')
  // STM32 が MD の異常で走行を止めている（後輪を制動→位置保持「固定中」。ARM を外すまで戻らない）。
  // どの MD がなぜ、は STM32 の LOG（`link.stm_log`）にしか出ない
  if (vs?.faults.includes('md_fault')) {
    latches.push(`MD 異常で停止中 — ARM し直すまで解除されません${link?.stm_log?.length ? `（${link.stm_log.join(' / ')}）` : ''}`)
  }

  return (
    <>
      <header className="statusbar">
        <div className="brand">
          <span className="brand-mark" aria-hidden="true" />
          <span className="brand-name">SURGE</span>
          <span className="brand-mk">Mk.2</span>
        </div>

        {/* **実機かシムかは何よりも先に分かる必要がある。** variant で省かない。
            これを見落としたまま --allow-arm すると本物の車が動く。
            GUI がシミュレータについて知っているのはこの1ビットだけで、
            コース切替やノイズ量の操作は sim.gui（pygame）側にある */}
        {link?.sim && (
          <span
            className="pill sim"
            title="UART の相手は実 STM32 ではなくシミュレータ（sim/link.py）。コース切替やノイズ量の調整はシミュレータGUI 側で行う"
          >
            SIM
          </span>
        )}

        <span className={`pill lv-${healthLevel(health)}`}>{health}</span>
        {/* mode=0 は DISARM と同義（`MODE_NAME`）。ARM ピルと並べると「DISARM」が2つ出るので、
            未 ARM のときはモードのピルを出さず ARM ピルに一本化する */}
        {vs?.armed && <span className="pill">{mode}</span>}
        <span className={`pill ${vs?.armed ? 'lv-warn' : 'dim'}`}>
          {vs?.armed ? 'ARMED' : 'DISARM'}
        </span>
        {link?.arm_inhibited && (
          <span className="pill dim" title={link.arm_inhibit_reason || 'io_node が ARM を通さない。GUI からは解禁できない'}>
            arm 封印中
          </span>
        )}
        {/* ラジコンでは TC/TV の介入をランプ（`components/rc/AssistLamps.tsx`）で出すので
            重複させない。あちらは一瞬の介入もラッチして光る */}
        {variant === 'full' && vs?.tc_active && <span className="pill lv-warn">TC</span>}
        {variant === 'full' && vs?.tv_active && <span className="pill lv-warn">TV</span>}
        {variant === 'full' && vs?.abs_active && <span className="pill lv-warn">ABS</span>}
        {variant === 'full' && vs?.launch_active && <span className="pill lv-warn">LAUNCH</span>}
        {variant === 'full' && vs?.wheel_lift_active && <span className="pill lv-warn">片輪浮き</span>}
        {/* 自動停止。**「許可しているか」と「今まさに効いているか」は別物**なので
            両方を1つのピルで出し分ける。効いている間は急減速の理由がこれだと即分かるように
            lv-bad まで上げる（TC/TV より強い介入で、指令が完全に無視されるため）。
            **variantに関係なく常に出す**（`AssistLamps` ではなくこちらに一本化している） */}
        <span
          className={`pill ${vs?.auto_stop_active ? 'lv-bad' : 'dim'}`}
          title={
            ui.settings.autoStop
              ? '進行方向の超音波が 20cm 未満なら STM32 が指令を無視して最大制動する（ラジコンタブの設定で OFF にできる）'
              : '自動停止は無効。STM32 は超音波を見ても止めない（ラジコンタブの設定で ON にできる）'
          }
        >
          {vs?.auto_stop_active ? '自動停止 作動中' : ui.settings.autoStop ? '自動停止' : '自動停止 OFF'}
        </span>

        <div className="spacer" />

        {/* 平常時はどのタブでも何も出さない。**遅い・切れかけのときだけ**1つのピルで割り込む。
            詳しい数字（RTT・受信Hz・CRC・パケットロス）は診断タブに全部ある */}
        {linkPoor && (
          <span
            className={`pill ${n.stale || linkBad ? 'lv-bad' : 'lv-warn'}`}
            title="通信の詳しい数字（RTT・受信 Hz・CRC・パケットロス）は診断タブにある"
          >
            {n.stale ? '通信 途絶' : linkBad ? `通信 ${health}` : `通信 遅延 ${ms(link?.cmd_rtt_ms, 0)}`}
          </span>
        )}

        {vsOnlyStale && (
          <span
            className="pill lv-bad"
            title={
              `車両状態（vehicle_state）が ${n.vs ? '古い' : '届いていない'}。io_node が止まっている疑い。` +
              '速度・電圧などの表示は最後の値で、ARM はできない（サーバも ARM を落として中継する）'
            }
          >
            車両状態 {n.vs ? '古い' : '未受信'}
          </span>
        )}
        {/* GUI と Pi のコードの版が違う（C-2）。型定義の札が同じでも振る舞いは違いうる。
            Mac の `npm run dev` から実車に繋いだとき・deploy し忘れたときに出る */}
        {/* 開きっぱなしのタブは読み込んだときの GUI のまま。deploy（校正 GUI の「実機へ反映」も）の後は、Pi が配る
            GUI と版は揃っていても**このタブだけ古い**ので、押して読み込み直せるようにする。走行中（ARM 中）に
            読み込み直すと操縦の接続が切れて止まるので、DISARM のときだけ */}
        {verMismatch && (
          <button
            type="button"
            className="pill lv-warn pill-button"
            disabled={!!vs?.armed}
            onClick={() => window.location.reload()}
            title={
              `Pi のコード ${versionLabel(piVersion)} / この GUI ${versionLabel(GUI_VERSION)}。` +
              (vs?.armed
                ? 'DISARM してから押すと読み込み直す。'
                : '押すとこの画面を読み込み直す（deploy の後、開いたままのタブが古いとき）。') +
              'それでも消えなければ tools/deploy.sh で揃える（診断タブの「センサ・Pi」にも出る）'
            }
          >
            版ずれ{vs?.armed ? '' : ' ↻'}
          </button>
        )}

        {/* Pi側の物理Wi-Fiリンク。**「接続/切断」（WSが繋がっているか）とは別物**——
            電波は繋がっていてもPi側プロセスが落ちていればWSは切れるし、逆にWSが
            繋がっていても電波が弱ければ切れる予兆として先に読める */}
        <span
          className="metric"
          title={
            ui.status?.wifi?.available === false
              ? 'この機体ではWi-Fi状態を取得できない'
              : ui.status?.wifi?.ssid == null
                ? 'Wi-Fi 未接続'
                : `SSID: ${ui.status.wifi.ssid} / ${ui.status.wifi.rssi_dbm ?? '—'}dBm`
          }
        >
          <WifiIcon dbm={ui.status?.wifi?.rssi_dbm ?? null} />
        </span>

        {/* **型の食い違いは「切断」と別に出す。** 同じ表示にすると Wi-Fi を
            疑って時間を溶かす。実際には繋がっていて、GUI が古いだけ */}
        <span
          className={`pill ${ui.schemaMismatch ? 'lv-bad' : ui.telemetryOpen ? 'lv-ok' : 'lv-bad'}`}
          title={
            ui.schemaMismatch
              ? 'Pi と GUI の版が違います（型定義が食い違っています）。gui を再ビルドしてください（npm run build）'
              : undefined
          }
        >
          {ui.schemaMismatch ? '版不一致' : ui.telemetryOpen ? '接続' : '切断'}
        </span>
        {/* 直前に ARM が下りた理由（E-STOP・操縦権の喪失・無操作など）。**なぜ止まったかを
            必ず見せる**——出さないと、押していないのに ARM が外れた理由が分からない */}
        {ui.notice && (
          <span className={`pill ${ui.notice.level === 'bad' ? 'lv-bad' : 'lv-warn'}`} role="status">
            {ui.notice.text}
          </span>
        )}
        {!ui.armRequested && ui.disarmReason && (
          <span className="pill lv-warn" title="直前に ARM が解除された理由">
            {ui.disarmReason}
          </span>
        )}
        <ArmButton />
        {/* 制御の WS が開いていない間に押した E-STOP は、繋がった瞬間に最初に送る（`ControlChannel.estop`）。
            **届いていないことを隠さない**——押したつもりで止まっていないのが一番危ない */}
        <button
          className={`estop ${ui.estopPending ? 'pending' : ''}`}
          onClick={onEstop}
          title={
            ui.estopPending
              ? 'Pi に未送信。制御の接続が戻った瞬間に最初に送る（車は cmd の途絶でも止まる）'
              : !ui.controlOpen
                ? '制御の接続が切れている。押すと繋がった瞬間に送る（車は cmd の途絶でも止まる）'
                : 'Esc キーでも同じ'
          }
        >
          E-STOP
          {ui.estopPending ? <small className="estop-note">未送信</small> : !ui.controlOpen && <small className="estop-note">未接続</small>}
        </button>
        <button
          className="shutdown-btn"
          onClick={() => {
            void askConfirm('ラズパイをシャットダウンしますか？').then((ok) => ok && onShutdown())
          }}
          title="Pi を安全にシャットダウンする"
        >
          シャットダウン
        </button>
      </header>

      {latches.map((t) => (
        <div className="latch" key={t}>
          {t}
        </div>
      ))}
    </>
  )
}

/**
 * ARM の保持ボタン。**押している間ではなく、押したら保持される。**
 *
 * 保持中は無操作の残り時間を出す。これが見えていないと
 * 「いつの間にか切れていた／切れていなかった」が分からない。
 */
function ArmButton() {
  const n = useNumbers()
  const { armRequested, telemetryOpen, schemaMismatch } = useUi(
    useShallow((s) => ({ armRequested: s.armRequested, telemetryOpen: s.telemetryOpen, schemaMismatch: s.schemaMismatch })),
  )
  // 入れてはいけない理由。**判定は `arm()` と同じ関数**（Enter・パッドの × も同じ。A-4）
  const gate = { telemetryOpen, schemaMismatch, link: n.link, vsStale: n.vsStale }
  const why = armBlockReason(gate)
  const left = n.armRemainingMs
  // 封印だけが理由なら押せる。押すと ARM は入れずに DISARM を送り、io_node の封印を解かせる
  // （`store/ui.ts` の `armBlockedOnlyByInhibit`。押せないと封印が永久に解けない）
  const unlatch = !!why && !armRequested && armBlockedOnlyByInhibit(gate)
  // **解除はいつでも押せる。** 止めるのは「入れる」方だけ
  const blocked = !!why && !armRequested && !unlatch

  const toggle = () => {
    // 自分で押して解除したときは理由を出さない（見れば分かる。指示による）。
    // 理由を出すのは、押していないのに外れたとき（E-STOP・操縦権の喪失・無操作など）だけ
    const ui = useUi.getState()
    if (ui.armRequested) ui.disarm('')
    else ui.arm()
  }

  return (
    <button
      className={`armbtn ${armRequested ? 'on' : ''} ${n.link?.no_heartbeat || n.link?.auto_stop_blind ? 'warn' : ''}`}
      onClick={toggle}
      disabled={blocked}
      title={
        blocked
          ? `${why}。GUI からは解禁できない`
          : unlatch
            ? `${why}。押すと DISARM を送って封印を解く（ARM は入らない。解けたらもう一度押す）。Enter キーでも同じ`
            : n.link?.no_heartbeat
            ? '⚠ STM32 がハートビートを検出していない（E-Stop が効かない）。Enter キーでも同じ'
            : n.link?.auto_stop_blind
              ? '⚠ 自動停止のセンサが使えない（障害物で止まらない）。Enter キーでも同じ'
              : 'Enter キーでも同じ。無操作で自動解除される'
      }
    >
      {/* 残り 10秒を切ったら 0.1秒刻みにする。長いうちは秒刻みの方が落ち着いて読める */}
      {armRequested
        ? `ARM 保持中 ${left >= 10_000 ? Math.ceil(left / 1000) : (left / 1000).toFixed(1)}s`
        : unlatch ? 'ARM 封印を解く' : 'ARM'}
    </button>
  )
}
