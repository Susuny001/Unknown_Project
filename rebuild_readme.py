#!/usr/bin/env python3
"""根据 data/ 下的批次 CSV 重建 README 汇总表（口径：策略主动结束测量时间 ÷ 总数）。"""
import csv
import json
import statistics
from pathlib import Path

PUB = Path(__file__).resolve().parent
DATA = PUB / "data" / "q4_fixed_400000_400999"

HEADER = """# 独立测试记录（只读，不改算法）

本分支只存放外部独立测试的数据，不包含、不修改项目算法代码。

## 测试口径

- 题号：第四问（Q4）
- 固定测试集：连续 1000 个种子 `400000–400999`，每次测试都用同一批种子，便于跨版本比较
- **结束时间 = 机器狗开始移动到策略主动结束测量的时间**（最后一口之后的覆盖确认也计入，不是最后一口时刻）
- 每局指标：`t = 结束时间 ÷ 本局烧饼总数`（单个取食平均值）
- 批次主指标：1000 局 `t` 的**平均值**；另附中位数、标准差、最小/最大、达标局数（题面严格阈值 250，旧 300 也列出）、最长连续达标、100% 吃完局数
- 每个批次冻结当次 `codex/bearing-geometry` 的 HEAD 提交号，测试过程中不改变代码版本
- 运行方式：`python3 run_batch.py --question 4 --seed 400000 --rounds 1000`，逐局调用项目自带的 `flatbread_search.solve` 与 `flatbread_simulator`，不做任何改动
- 数值复核：与本仓库 `solution/flatbread_benchmark.py` 同种子逐局数值一致（已抽 400000–400002 核对到小数点后 6 位）

## 批次汇总

| 批次 | 时间（UTC+8） | 算法提交 | 1000 局平均秒/个 | 中位数 | 标准差 | 最小 | 最大 | ≤250 达标 | ≤300 达标 | 最长连达（250 / 300） | 全吃 |
|---|---|---|---|---|---|---|---|---|---|---|---|
"""


def load(path: Path):
    rows = list(csv.DictReader(path.open(encoding="utf-8")))
    ts = [float(r["seconds_per_flatbread_to_stop"]) if "seconds_per_flatbread_to_stop" in r
          else float(r["strategy_stop_s"]) / int(r["total"]) for r in rows]
    return rows, ts


def streak(ts, th):
    st = lo = 0
    for t in ts:
        st = st + 1 if t < th else 0
        lo = max(lo, st)
    return sum(1 for t in ts if t < th), lo


def main() -> None:
    lines = [HEADER]
    detail = []
    for idx, path in enumerate(sorted(DATA.glob("batch*.csv")), 1):
        rows, ts = load(path)
        batch = path.stem.split("_")[0].replace("batch", "")
        sha = path.stem.split("_")[1]
        meta = {}
        js = path.with_suffix(".json")
        if js.exists():
            meta = json.loads(js.read_text())["summary"]
        when = meta.get("finished_at", "")[:16]
        p250, l250 = streak(ts, 250)
        p300, l300 = streak(ts, 300)
        complete = sum(1 for r in rows if float(r["eaten"]) == float(r["total"]))
        lines.append(
            f"| {batch} | {when} | `{sha}` | **{statistics.fmean(ts):.3f}** | "
            f"{statistics.median(ts):.3f} | {statistics.pstdev(ts):.3f} | {min(ts):.3f} | {max(ts):.3f} | "
            f"{p250} / {len(ts)} | {p300} / {len(ts)} | {l250} / {l300} | {complete} / {len(ts)} |"
        )
        detail.append(f"- `{path.name}`：{len(ts)} 行逐局明细")
    lines.append("")
    lines.append("## 逐局数据")
    lines.append("")
    lines.extend(detail)
    lines.append("")
    lines.append("字段说明：`seconds_per_flatbread_to_stop` 为每局单个取食平均值（结束时间÷总数）；"
                 "`strategy_stop_s` 为策略主动结束测量的模拟时间；`collection_time_s` 为最后一口时间，仅作对照。")
    (PUB / "README.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines[-6:]))


if __name__ == "__main__":
    main()
