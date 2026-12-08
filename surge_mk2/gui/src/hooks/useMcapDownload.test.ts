import { describe, expect, it } from 'vitest'
import { mcapBufferFull } from './useMcapDownload'

describe('mcapBufferFull（ブラウザに溜める記録の上限）', () => {
  it('上限ちょうどで止め、その手前では止めない', () => {
    expect(mcapBufferFull(99, 100)).toBe(false)
    expect(mcapBufferFull(100, 100)).toBe(true)
  })
  it('既定の上限は 1GB 未満（iPad のタブが落ちる手前）', () => {
    expect(mcapBufferFull(2 ** 30)).toBe(true)
    expect(mcapBufferFull(256 * 2 ** 20)).toBe(false)
  })
})
