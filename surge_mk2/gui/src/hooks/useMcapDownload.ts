/**
 * mcap記録の開始〜ブラウザへのダウンロードまでをまとめたフック。
 *
 * 元は旧「ログ」タブの `McapSection` に
 * 直書きだったが、システム同定タブ
 * （`SysIdView.tsx`）も「試験開始と同時に記録を始め、試験終了で自動的に
 * ダウンロードする」という同じ仕組みを要るため切り出した。
 *
 * **記録中かどうか（`active`/`elapsed_s`）はサーバ側の状態（`ControlStatus.mcap`）
 * が真値。** このフックが持つのはブラウザ側のバッファとダウンロード処理だけ。
 *
 * **サーバ側が `/ws/record` を切断した瞬間が「録画完結」の合図。** mcap の索引は
 * 最後に書かれるので、`active` が false になった時点ではなく中継そのものが
 * 終わるまで待ってからダウンロードする（`RecordChannel` の docstring参照）。
 *
 * ## ブラウザのメモリに上限なく溜めない
 *
 * 記録はダウンロードするまでブラウザのメモリ（チャンクの配列）に溜まる。止め忘れると iPad のタブが
 * メモリ不足で落ち、**それまでの記録ごと失う**。`MCAP_BUFFER_LIMIT_BYTES` を超えたら記録の停止を
 * 送り、サーバが索引を書いて中継を閉じたところで、いつもどおり保存する（上限を少し超えて終わる）。
 */
import { useEffect, useRef, useState } from 'react'
import { notify } from '../store/notice'
import type { ControlChannel } from '../ws/control'
import { RecordChannel } from '../ws/record'

/** ブラウザに溜める記録の上限 [byte]。iPad Safari のタブは 1〜2GB 前後で落ちるので、その手前で止める
 *  （画像を入れて数分ぶん。長く録るなら Pi に書く `.sfl` を使う） */
const MCAP_BUFFER_LIMIT_BYTES = 768 * 1024 * 1024

/** 溜めた量が上限に達したか（止める判定。境界の扱いをテストで固定する） */
export function mcapBufferFull(bytes: number, limit = MCAP_BUFFER_LIMIT_BYTES): boolean {
  return bytes >= limit
}

export function useMcapDownload(ch: ControlChannel | null, filenamePrefix = 'surge') {
  const [bufferedBytes, setBufferedBytes] = useState(0)
  const recRef = useRef<RecordChannel | null>(null)
  const chunksRef = useRef<ArrayBuffer[]>([])
  const onFinishedRef = useRef<(() => void) | undefined>(undefined)
  /** 溜めた量 [byte]（state は描画用。判定は描き直しを待たずにこちらで） */
  const bytesRef = useRef(0)
  /** 上限で停止を送ったか（1回だけ送る） */
  const capStoppedRef = useRef(false)

  const finish = () => {
    recRef.current = null
    if (chunksRef.current.length > 0) {
      const blob = new Blob(chunksRef.current, { type: 'application/octet-stream' })
      const url = URL.createObjectURL(blob)
      const a = document.createElement('a')
      const stamp = new Date().toISOString().replace(/[-:]/g, '').replace('T', '_').slice(0, 15)
      a.href = url
      a.download = `${filenamePrefix}_${stamp}.mcap`
      document.body.appendChild(a)
      a.click()
      a.remove()
      // `click()` 直後に同期で revoke すると、ダウンロード開始処理が
      // 追いつかない環境で失敗しうる（既知のブラウザの罠）。一呼吸置く
      window.setTimeout(() => URL.revokeObjectURL(url), 0)
    }
    chunksRef.current = []
    bytesRef.current = 0
    setBufferedBytes(0)
    onFinishedRef.current?.()
  }

  const start = (imageOn: boolean, onFinished?: () => void) => {
    if (!ch) return
    // 前回の記録が終わらないまま再度 start() が呼ばれても、古い接続を
    // リークさせない（多重呼び出しで WS が孤立し、未フラッシュのチャンクが
    // 失われる事故を防ぐ）
    recRef.current?.close()
    onFinishedRef.current = onFinished
    chunksRef.current = []
    bytesRef.current = 0
    capStoppedRef.current = false
    setBufferedBytes(0)
    recRef.current = new RecordChannel(
      (chunk) => {
        chunksRef.current.push(chunk)
        bytesRef.current += chunk.byteLength
        setBufferedBytes(bytesRef.current)
        // 上限に達したら停止を送る。索引を書いて中継が閉じるまでは受け続ける（閉じたら `finish` で保存）
        if (!capStoppedRef.current && mcapBufferFull(bytesRef.current)) {
          capStoppedRef.current = true
          ch.mcapRecordStop()
          notify(`記録がブラウザのメモリの上限（${Math.round(MCAP_BUFFER_LIMIT_BYTES / 2 ** 20)}MB）に達したので止めて保存します`)
        }
      },
      finish,
    )
    ch.mcapRecordStart(imageOn ? undefined : 0)
  }

  useEffect(
    () => () => {
      recRef.current?.close()
    },
    [],
  )

  return { bufferedBytes, start }
}
