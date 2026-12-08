/**
 * Canvas の描き直しを「描く材料が変わったときだけ」にする門（レビュー P-10）。
 *
 * rAF は 60Hz で回るが、点群は 10Hz、地図はもっと遅い。材料が同じなのに毎フレーム全部描き直すと、
 * iPad が発熱して電池が減るだけで絵は変わらない。**材料（データの参照・ズーム・画素数など）を並べて渡し、
 * 1つでも前回と違えば true** を返す。参照の比較なので、`live.scan` のように届くたびに差し替わる物は
 * そのまま並べてよい（中身を書き換える物は版の番号を並べる）。
 */
export function makeRedrawGate(): (keys: readonly unknown[]) => boolean {
  let prev: readonly unknown[] | null = null
  return (keys) => {
    if (prev && prev.length === keys.length && prev.every((v, i) => Object.is(v, keys[i]))) return false
    prev = [...keys]
    return true
  }
}
