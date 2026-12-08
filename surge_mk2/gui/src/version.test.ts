import { describe, expect, it } from 'vitest'
import { GUI_VERSION, versionLabel, versionMismatch } from './version'
import type { DeployVersion } from './types'

const pi = (p: Partial<DeployVersion>): DeployVersion => ({ commit: 'abc', dirty: '', deployed_at: '', source: 'deploy', ...p })

describe('versionMismatch（GUI と Pi のコードの版。C-2）', () => {
  it('同じ commit・同じ差分なら一致', () => {
    expect(versionMismatch({ commit: 'abc', dirty: '' }, pi({}))).toBe(false)
    expect(versionMismatch({ commit: 'abc', dirty: 'd1' }, pi({ dirty: 'd1' }))).toBe(false)
  })
  it('commit か差分のハッシュが違えば不一致（deploy は同じ作り方のハッシュを書く）', () => {
    expect(versionMismatch({ commit: 'abd', dirty: '' }, pi({}))).toBe(true)
    expect(versionMismatch({ commit: 'abc', dirty: 'd2' }, pi({ dirty: 'd1' }))).toBe(true)
    expect(versionMismatch({ commit: 'abc', dirty: '' }, pi({ dirty: 'd1' }))).toBe(true)
  })
  it('Mac の作業ツリー（source=git）は変更の有無だけを比べる（dirty は印だけ）', () => {
    expect(versionMismatch({ commit: 'abc', dirty: 'd1' }, pi({ source: 'git', dirty: 'dirty' }))).toBe(false)
    expect(versionMismatch({ commit: 'abc', dirty: '' }, pi({ source: 'git', dirty: 'dirty' }))).toBe(true)
  })
  it('どちらかが分からなければ違うと言わない（古い Pi・git の無い環境）', () => {
    expect(versionMismatch({ commit: 'abc', dirty: '' }, undefined)).toBe(false)
    expect(versionMismatch({ commit: 'abc', dirty: '' }, pi({ commit: 'unknown', source: 'unknown' }))).toBe(false)
    expect(versionMismatch({ commit: 'unknown', dirty: '' }, pi({ commit: 'zzz' }))).toBe(false)
  })
})

describe('versionLabel', () => {
  it('commit+差分・不明', () => {
    expect(versionLabel({ commit: 'abc', dirty: '' })).toBe('abc')
    expect(versionLabel({ commit: 'abc', dirty: 'd1' })).toBe('abc+d1')
    expect(versionLabel({ commit: 'unknown', dirty: '' })).toBe('不明')
    expect(versionLabel(undefined)).toBe('不明')
  })
})

describe('GUI_VERSION（vite の define で埋め込む）', () => {
  it('commit と dirty の文字列を持つ', () => {
    expect(typeof GUI_VERSION.commit).toBe('string')
    expect(GUI_VERSION.commit.length).toBeGreaterThan(0)
    expect(typeof GUI_VERSION.dirty).toBe('string')
  })
})
