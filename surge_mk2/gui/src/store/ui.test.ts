import { beforeEach, describe, expect, it } from 'vitest'
import { live } from '../bus/live'
import type { LinkDiag } from '../generated/msgs'
import { LIGHT_DAYTIME, LIGHT_NORMAL, LIGHT_OFF, REARM_POKE_MS, armBlockReason, armHoldReason, useUi, type ArmGateInput } from './ui'

/** ARM を入れてよい link（封印・E-Stop なし） */
const OK_LINK = { estop_active: false, arm_inhibited: false, arm_inhibit_reason: '' }

beforeEach(() => {
  // 既定は「入れてよい」状態。ARM の可否のテストは下の describe で崩す
  useUi.setState({ armRequested: false, disarmReason: '', rearmPokeUntil: 0, lightMode: LIGHT_OFF, telemetryOpen: true, schemaMismatch: false })
  live.link = { ...OK_LINK } as LinkDiag
  live.vsStale = false
})

describe('arm / disarm（ARM と灯火）', () => {
  it('ARM で消灯なら DAY を点け、理由を消す', () => {
    useUi.setState({ disarmReason: '前の理由' })
    useUi.getState().arm()
    const s = useUi.getState()
    expect(s.armRequested).toBe(true)
    expect(s.lightMode).toBe(LIGHT_DAYTIME)
    expect(s.disarmReason).toBe('')
  })
  it('ARM のとき NORMAL を選んでいたら下げない', () => {
    useUi.setState({ lightMode: LIGHT_NORMAL })
    useUi.getState().arm()
    expect(useUi.getState().lightMode).toBe(LIGHT_NORMAL)
  })
  it('DISARM で消灯に戻し、理由を残す', () => {
    useUi.getState().arm()
    useUi.getState().disarm('無操作')
    const s = useUi.getState()
    expect(s.armRequested).toBe(false)
    expect(s.lightMode).toBe(LIGHT_OFF)
    expect(s.disarmReason).toBe('無操作')
  })
  it('ARM していなければ DISARM は何もしない（理由も灯火も書き換えない）', () => {
    useUi.setState({ lightMode: LIGHT_NORMAL, disarmReason: '前の理由' })
    useUi.getState().disarm('別の理由')
    const s = useUi.getState()
    expect(s.lightMode).toBe(LIGHT_NORMAL)
    expect(s.disarmReason).toBe('前の理由')
  })
  it('DISARM 中に手で点けた灯火はそのまま（変化のときだけ書き換える）', () => {
    useUi.getState().set({ lightMode: LIGHT_NORMAL })
    expect(useUi.getState().lightMode).toBe(LIGHT_NORMAL)
  })
  it('ARM 中に二度押しても状態は変わらない', () => {
    useUi.getState().arm()
    useUi.getState().set({ lightMode: LIGHT_OFF }) // ARM 中に手で消した
    useUi.getState().arm()
    expect(useUi.getState().lightMode).toBe(LIGHT_OFF)
  })
})

describe('armBlockReason（ARM を入れてよいか。入口によらず同じ判定。A-4）', () => {
  const ok: ArmGateInput = { telemetryOpen: true, schemaMismatch: false, link: OK_LINK, vsStale: false }
  it('全部そろえば空（入れてよい）', () => {
    expect(armBlockReason(ok)).toBe('')
  })
  it.each<[string, Partial<ArmGateInput>, RegExp]>([
    ['テレメトリ未接続', { telemetryOpen: false }, /テレメトリ未接続/],
    ['型定義の不一致', { schemaMismatch: true }, /版が違う/],
    ['link 未受信', { link: null }, /未受信/],
    ['E-Stop 中', { link: { ...OK_LINK, estop_active: true } }, /E-STOP/],
    ['封印中（理由つき）', { link: { ...OK_LINK, arm_inhibited: true, arm_inhibit_reason: 'GPIO6 を開けなかった' } }, /GPIO6 を開けなかった/],
    ['封印中（理由なし）', { link: { ...OK_LINK, arm_inhibited: true } }, /封印中/],
    ['vs が古い', { vsStale: true }, /車両状態が古い/],
  ])('%s なら理由を返す', (_name, patch, re) => {
    expect(armBlockReason({ ...ok, ...patch })).toMatch(re)
  })
})

describe('armHoldReason（ARM を保つか。engage 中は Wi-Fi の切断だけでは下ろさない）', () => {
  const ok: ArmGateInput = { telemetryOpen: true, schemaMismatch: false, link: OK_LINK, vsStale: false }
  // clearLive の後と同じ形（テレメトリが切れると link は消え vsStale は true）
  const lost: ArmGateInput = { telemetryOpen: false, schemaMismatch: false, link: null, vsStale: true }
  it('engage 中はテレメトリ切断・link 未受信で下ろさない', () => {
    expect(armHoldReason(lost, true)).toBe('')
    expect(armHoldReason({ ...ok, link: null }, true)).toBe('')
  })
  it('engage していなければ切断で下ろす（入れる条件と同じ）', () => {
    expect(armHoldReason(lost, false)).toMatch(/テレメトリ未接続/)
  })
  it.each<[string, Partial<ArmGateInput>, RegExp]>([
    ['E-Stop 中', { link: { ...OK_LINK, estop_active: true } }, /E-STOP/],
    ['封印中', { link: { ...OK_LINK, arm_inhibited: true } }, /封印中/],
    ['vs が古い', { vsStale: true }, /車両状態が古い/],
    ['型定義の不一致', { schemaMismatch: true }, /版が違う/],
  ])('engage 中でも %s なら下ろす', (_name, patch, re) => {
    expect(armHoldReason({ ...ok, ...patch }, true)).toMatch(re)
  })
})

describe('arm() が判定を使う（Enter・ボタン・パッドの × が同じ関数を通る）', () => {
  it('入れてよければ入り true', () => {
    expect(useUi.getState().arm()).toBe(true)
    expect(useUi.getState().armRequested).toBe(true)
  })
  it('vs が古ければ入れず、理由を disarmReason に出して false', () => {
    live.vsStale = true
    expect(useUi.getState().arm()).toBe(false)
    const s = useUi.getState()
    expect(s.armRequested).toBe(false)
    expect(s.disarmReason).toMatch(/車両状態が古い/)
    expect(s.lightMode).toBe(LIGHT_OFF) // 入らなかったので灯火も点けない
  })
  it('link が無い（テレメトリが切れて消された）と入れない', () => {
    live.link = null
    expect(useUi.getState().arm()).toBe(false)
    expect(useUi.getState().armRequested).toBe(false)
  })
  it('封印中は入れないが、封印を解くための DISARM を送らせる（送らないと永久に解けない）', () => {
    live.link = { ...OK_LINK, arm_inhibited: true, arm_inhibit_reason: 'GUI の E-Stop で止めた' } as LinkDiag
    const t0 = performance.now()
    expect(useUi.getState().arm()).toBe(false)
    const s = useUi.getState()
    expect(s.armRequested).toBe(false)
    expect(s.disarmReason).toMatch(/GUI の E-Stop で止めた/)
    expect(s.disarmReason).toMatch(/もう一度 ARM/)
    expect(s.rearmPokeUntil).toBeGreaterThanOrEqual(t0 + REARM_POKE_MS)
  })
  it('E-Stop の発動中・vs が古いときは DISARM を送らせない（解けないので押し直しを促さない）', () => {
    live.link = { ...OK_LINK, estop_active: true, arm_inhibited: true } as LinkDiag
    expect(useUi.getState().arm()).toBe(false)
    expect(useUi.getState().rearmPokeUntil).toBe(0)
    live.link = { ...OK_LINK, arm_inhibited: true } as LinkDiag
    live.vsStale = true
    expect(useUi.getState().arm()).toBe(false)
    expect(useUi.getState().rearmPokeUntil).toBe(0)
  })
  it('テレメトリ未接続・版不一致では入れない', () => {
    useUi.setState({ telemetryOpen: false })
    expect(useUi.getState().arm()).toBe(false)
    useUi.setState({ telemetryOpen: true, schemaMismatch: true })
    expect(useUi.getState().arm()).toBe(false)
  })
  it('ARM 中に条件が崩れても arm() は true のまま（下ろすのは送信ループ・解除はいつでもできる）', () => {
    useUi.getState().arm()
    live.vsStale = true
    expect(useUi.getState().arm()).toBe(true)
    useUi.getState().disarm('')
    expect(useUi.getState().armRequested).toBe(false)
  })
})
