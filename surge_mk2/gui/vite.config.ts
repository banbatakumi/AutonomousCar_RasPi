/// <reference types="vitest/config" />
import { execFileSync } from 'node:child_process'
import { createHash } from 'node:crypto'
import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'

// 開発中は Vite の dev サーバ(5173)で動かし、WebSocket だけ Pi へ中継する。
// こうすると GUI と WS が同一オリジンのままなので、
// **本番(Pi の telemetry_node が配る)と開発で接続先の書き分けが要らない。**
//
//   SURGE_HOST=surge-mk2.local npm run dev     # 実車に繋ぐ
//   npm run dev                            # 手元の telemetry_node (localhost:8000)
const host = process.env.SURGE_HOST ?? 'localhost'
const port = process.env.SURGE_PORT ?? '8000'

/** git を呼ぶ（無い・リポジトリでない・失敗なら null）。出力は生のバイト（差分のハッシュを deploy と揃えるため） */
function git(...args: string[]): Buffer | null {
  try {
    return execFileSync('git', args, { cwd: import.meta.dirname, stdio: ['ignore', 'pipe', 'ignore'], maxBuffer: 256 << 20 })
  } catch {
    return null
  }
}

/**
 * この GUI をビルドしたコードの版（レビュー C-2）。Pi の `status.version` と比べて、違えば画面に注意を出す
 * （`src/version.ts`）。**`tools/deploy.sh` が `DEPLOYED_VERSION.json` に書く値と同じ作り方にする**:
 * `commit` は `git rev-parse --short=12 HEAD`、`dirty` は未コミットの変更があれば `git diff HEAD` の
 * sha256 の先頭12桁（同じ差分なら同じ値）。deploy は同じ作業ツリーで GUI をビルドしてから配るので、
 * 配った直後は一致する
 */
function guiVersion(): { commit: string; dirty: string } {
  const commit = git('rev-parse', '--short=12', 'HEAD')?.toString().trim() || 'unknown'
  const status = git('status', '--porcelain', '--untracked-files=no')?.toString().trim() ?? ''
  const diff = status ? git('diff', 'HEAD') : null
  const dirty = diff ? createHash('sha256').update(diff).digest('hex').slice(0, 12) : ''
  return { commit, dirty }
}

export default defineConfig({
  plugins: [react()],
  // ビルドしたコードの版を埋め込む（`src/vite-env.d.ts` の `__GUI_VERSION__`）
  define: { __GUI_VERSION__: JSON.stringify(guiVersion()) },
  // telemetry_node がどのパスから配っても動くように相対パスで吐く
  base: './',
  build: { outDir: 'dist', emptyOutDir: true },
  // 単体テスト（`npm test`）。ストアが localStorage・window を触るので DOM を模した環境で回す
  test: {
    environment: 'happy-dom',
    include: ['src/**/*.test.ts'],
  },
  server: {
    proxy: {
      '/ws': { target: `ws://${host}:${port}`, ws: true, changeOrigin: true },
      // `.sfl`/`.mcap` のダウンロード（`GET /logs/<name>`）。開発中もPiから直接落とせるように
      '/logs': { target: `http://${host}:${port}`, changeOrigin: true },
      // 保存済み地図のダウンロード（`GET /maps/<name>`）・プレビュー取得
      // （`GET /maps/<name>/preview`）。`/logs`と同じ理由
      '/maps': { target: `http://${host}:${port}`, changeOrigin: true },
      // 📷 撮影ボタン（`GET /snapshot/<cam>.png`）。`/logs`と同じ理由
      '/snapshot': { target: `http://${host}:${port}`, changeOrigin: true },
    },
  },
})
