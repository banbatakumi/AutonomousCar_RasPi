import { beforeEach, describe, expect, it } from 'vitest'
import type { VehicleState } from '../types'
import { clearLive, live, noteTelemetry, tickNumbers, vsOld } from './live'

beforeEach(() => {
  clearLive()
  live.lastRxMs = 0
})

describe('数値のスナップショット（8Hz。P-10）', () => {
  it('中身が変わらなければ同じ参照を返し続け、変われば差し替える', () => {
    const a = tickNumbers(1000)
    expect(tickNumbers(1125)).toBe(a) // 何も届いていない → 描き直させない
    noteTelemetry({ speed: 1 } as VehicleState, null, null, null, null, null, null, null, false)
    const b = tickNumbers(1250)
    expect(b).not.toBe(a)
    expect(b.vs?.speed).toBe(1)
    expect(b.vsStale).toBe(false)
  })
})

describe('vs の古さ（A-3）', () => {
  it('サーバの vs_stale をそのまま持ち、送らない古い Pi では vs の有無で決める', () => {
    noteTelemetry({ speed: 0 } as VehicleState, null, null, null, null, null, null, null, true)
    expect(live.vsStale).toBe(true)
    noteTelemetry({ speed: 0 } as VehicleState, null, null, null, null, null, null, null, false)
    expect(live.vsStale).toBe(false)
    noteTelemetry(null, null, null, null)
    expect(live.vsStale).toBe(true)
    noteTelemetry({ speed: 0 } as VehicleState, null, null, null)
    expect(live.vsStale).toBe(false)
  })
  it('切断（clearLive）で古いに戻る', () => {
    live.vsStale = false
    clearLive()
    expect(live.vsStale).toBe(true)
  })
  it('vsOld はテレメトリ途絶か vs が古いとき', () => {
    expect(vsOld({ stale: false, vsStale: false })).toBe(false)
    expect(vsOld({ stale: true, vsStale: false })).toBe(true)
    expect(vsOld({ stale: false, vsStale: true })).toBe(true)
  })
})
