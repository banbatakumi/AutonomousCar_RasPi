"""シミュレータのコース置き場（`<名前>.png`＋`.json`、または `.json` だけの中心線方式）。

`list_course_files()` はこの置き場の一覧を返す公開関数。**stdlib だけで書く**——`sim.run`
（numpy を import する前に Rosetta の診断をする）と `tools/launcher.py`（Tk だけの窓）が
import するため。numpy を使う `sim.course.list_courses` もこれに委ねる（実装は1つ）。
"""

from __future__ import annotations

from pathlib import Path

__all__ = ["COURSE_DIR", "list_course_files"]

COURSE_DIR = Path(__file__).resolve().parent


def list_course_files(directory: str | Path = COURSE_DIR) -> list[Path]:
    """コースの一覧。名前順。

    PNG と、**PNG を伴わない JSON**（センターライン方式）を返す。
    PNG のサイドカー JSON を二重に並べないための区別。置き場が無ければ空。
    """
    d = Path(directory)
    if not d.is_dir():
        return []
    pngs = sorted(d.glob("*.png"))
    stems = {p.stem for p in pngs}
    return pngs + sorted(j for j in d.glob("*.json") if j.stem not in stems)
