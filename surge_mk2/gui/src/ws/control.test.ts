import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { ControlChannel, type ControlHandlers } from './control'

/** 手で開閉を起こせる WebSocket の代わり（送ったものを覚える） */
class FakeWs {
  static all: FakeWs[] = []
  static readonly OPEN = 1
  binaryType = 'blob'
  readyState = 0
  onopen: ((e: Event) => void) | null = null
  onmessage: ((e: MessageEvent) => void) | null = null
  onclose: ((e: CloseEvent) => void) | null = null
  onerror: ((e: Event) => void) | null = null
  private listeners: Record<string, (() => void)[]> = {}
  sent: Record<string, unknown>[] = []
  constructor(readonly url: string) {
    FakeWs.all.push(this)
  }
  addEventListener(t: string, f: () => void) {
    ;(this.listeners[t] ??= []).push(f)
  }
  send(text: string) {
    this.sent.push(JSON.parse(text) as Record<string, unknown>)
  }
  open() {
    this.readyState = 1
    this.listeners.open?.forEach((f) => f())
    this.onopen?.(new Event('open'))
  }
  message(data: unknown) {
    this.onmessage?.({ data: JSON.stringify(data) } as MessageEvent)
  }
  close() {
    this.readyState = 3
  }
  serverClose() {
    this.readyState = 3
    this.onclose?.({} as CloseEvent)
  }
}

const last = () => FakeWs.all[FakeWs.all.length - 1]!

function handlers(over: Partial<ControlHandlers> = {}): ControlHandlers {
  const noop = () => {}
  return {
    onStatus: noop, onOpenChange: noop, onDenied: noop, onRtt: noop, onLogs: noop, onModels: noop,
    onSignalModels: noop, onEstopPending: noop, onMaps: noop, onMapsSaveResult: noop,
    onMapsClearGripResult: noop, onLogsDeleteResult: noop, onShutdownDenied: noop,
    ...over,
  }
}

beforeEach(() => {
  FakeWs.all = []
  vi.useFakeTimers()
  vi.stubGlobal('WebSocket', FakeWs)
})
afterEach(() => {
  vi.useRealTimers()
  vi.unstubAllGlobals()
})

describe('E-STOP（未接続の間に押したもの）', () => {
  it('開いていれば即送る', () => {
    const ch = new ControlChannel(handlers())
    last().open()
    ch.estop()
    expect(last().sent).toEqual([{ type: 'estop' }])
    ch.close()
  })

  it('開いていない間は黙って捨てず1件だけ保留し、繋がった瞬間に何よりも先に送る', () => {
    const pending: boolean[] = []
    const order: string[] = []
    const ch = new ControlChannel(handlers({
      onEstopPending: (p) => pending.push(p),
      onOpenChange: (open) => open && order.push('open'),
    }))
    ch.estop()
    ch.estop() // 何度押しても送るのは1件
    expect(pending).toEqual([true])
    // 溜めておいた設定（再接続で送る）より先に E-STOP が出る
    ch.setFan({ duty: 0.5 })
    last().open()
    const sent = last().sent.map((m) => m.type)
    expect(sent[0]).toBe('estop')
    expect(sent.filter((t) => t === 'estop')).toHaveLength(1)
    expect(sent).toContain('fan')
    expect(pending).toEqual([true, false])
    expect(order).toEqual(['open']) // 画面への「繋がった」は E-STOP を送った後
    ch.close()
  })

  it('切れて張り直す途中に押したものも、次に繋がったときに送る', () => {
    const ch = new ControlChannel(handlers())
    last().open()
    last().serverClose()
    ch.estop()
    vi.advanceTimersByTime(500) // RECONNECT_MS
    const ws = last()
    expect(FakeWs.all).toHaveLength(2)
    expect(ws.sent).toEqual([])
    ws.open()
    expect(ws.sent[0]).toEqual({ type: 'estop' })
    ch.close()
  })
})

describe('推論モデルの一覧・選択（種類は MODEL_SLOTS。VC-4）', () => {
  it('種類のキーからメッセージの名前を作る（サーバの ModelSlot.list_kind/select_kind と同じ）', () => {
    const ch = new ControlChannel(handlers())
    last().open()
    ch.modelList('stereo_e2e_model')
    ch.modelSelect('cam_e2e_model', 'm1')
    const [list, sel] = last().sent
    expect(list).toMatchObject({ type: 'stereo_e2e_model_list' })
    expect(sel).toMatchObject({ type: 'cam_e2e_model_select', name: 'm1' })
    ch.close()
  })

  it('一覧の応答（`<slot>s` / `<slot>_files`）を種類つきで渡す', () => {
    const got: [string, unknown[]][] = []
    const ch = new ControlChannel(handlers({ onModels: (slot, files) => got.push([slot, files]) }))
    last().open()
    const f = { name: 'a', size: 1, mtime: 2, has_config: true, note: '' }
    last().message({ type: 'e2e_fusion_models', e2e_fusion_model_files: [f] })
    last().message({ type: 'e2e_models' }) // 欠けていたら空
    expect(got).toEqual([['e2e_fusion_model', [f]], ['e2e_model', []]])
    ch.close()
  })
})
