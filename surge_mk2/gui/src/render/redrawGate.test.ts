import { describe, expect, it } from 'vitest'
import { makeRedrawGate } from './redrawGate'

describe('makeRedrawGate', () => {
  it('初回は描き、材料が同じなら描かず、1つでも変われば描く', () => {
    const gate = makeRedrawGate()
    const scan = { dist: [1] }
    expect(gate([scan, 4, 100])).toBe(true)
    expect(gate([scan, 4, 100])).toBe(false)
    expect(gate([{ dist: [1] }, 4, 100])).toBe(true) // 中身が同じでも別の参照（新しく届いた）なら描く
    expect(gate([{ dist: [1] }, 4, 100])).toBe(true)
  })
  it('NaN 同士は同じとみなす（毎フレーム描き直さない）', () => {
    const gate = makeRedrawGate()
    expect(gate([NaN, null])).toBe(true)
    expect(gate([NaN, null])).toBe(false)
    expect(gate([NaN, undefined])).toBe(true)
  })
})
