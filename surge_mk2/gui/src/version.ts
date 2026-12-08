/**
 * この GUI の版と、Pi に配ったコードの版（`status.version`）の突き合わせ（レビュー C-2）。
 *
 * 実機のコードが master と食い違っていたのに確かめる手段が無かった。GUI は Pi が配る（`telemetry_node`）ので
 * 普通は同じ版だが、`npm run dev` で Mac の GUI から実車に繋ぐと版がずれる。**型定義の札（`schemaMismatch`）が
 * 同じでも中身の振る舞いは違いうる**ので、版そのものを並べて違えば注意を出す。
 */
import type { DeployVersion } from './types'

/** この GUI をビルドしたコードの版（`vite.config.ts` が埋め込む） */
export const GUI_VERSION: { commit: string; dirty: string } = __GUI_VERSION__

/** 版の短い表示（`abc123def456` / `abc123def456+差分` / `不明`） */
export function versionLabel(v: { commit: string; dirty: string } | null | undefined): string {
  if (!v || !v.commit || v.commit === 'unknown') return '不明'
  return v.dirty ? `${v.commit}+${v.dirty}` : v.commit
}

/**
 * GUI と Pi の版が違うか。**どちらかが分からないときは違うと言わない**（古い Pi・git の無い環境で
 * 鳴りっぱなしにしない）。
 *
 * Pi が配ったもの（`source: deploy`）は差分のハッシュまで比べる（deploy と GUI のビルドは同じ作り方）。
 * Mac の作業ツリー（`source: git`、シム・bus_demo）は `dirty` が印（`dirty`）だけなので、
 * 未コミットの変更の有無だけを比べる。
 */
export function versionMismatch(gui: { commit: string; dirty: string }, pi: DeployVersion | null | undefined): boolean {
  if (!pi || !pi.commit || pi.commit === 'unknown' || !gui.commit || gui.commit === 'unknown') return false
  if (gui.commit !== pi.commit) return true
  if (pi.source === 'git') return !!gui.dirty !== !!pi.dirty
  return gui.dirty !== pi.dirty
}
