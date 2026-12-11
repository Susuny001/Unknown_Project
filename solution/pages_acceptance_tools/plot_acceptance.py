#!/usr/bin/env python3
"""Render a sanitized ten-round Q3/Q4 CSV to one local, standalone SVG.

Usage: python3 plot_acceptance.py private.csv private.svg
Input columns: question,round,seconds_per_item,stop_seconds
question: Q3/Q4 (or 3/4); round: slot 1..10, not a source identifier.
Use --trend with question,checked_at,seconds_per_item for the single-panel
check-time comparison. Supply each question's observed timestamp and the largest
official seconds/item among its ten rounds. A fourth stop_seconds column is
accepted for compatibility but not used. No timestamps or values are imputed.
--trend --window-start ISO [--window-end ISO] displays 24 half-hour slots;
end denotes the start of the last slot, i.e. start + 11h30m. Observations are
included up to (but not including) start + 12h. Gaps break the line.
"""
import argparse
import csv
from datetime import datetime, timedelta, timezone
import math
import os
from pathlib import Path
import sys
import tempfile
from xml.etree import ElementTree as ET

COLUMNS = ("question", "round", "seconds_per_item", "stop_seconds")
QUESTIONS = ("Q3", "Q4")
ROUNDS = range(1, 11)
SLOTS = {str(r): r for r in ROUNDS}
COLORS = {"Q3": "#0e6483", "Q4": "#b5441b"}


STEP = timedelta(minutes=30)
N_CHECKS = 24


def utc_stamp(value, field):
    try:
        stamp = datetime.fromisoformat(value.replace("Z", "+00:00"))
        if stamp.tzinfo is None:
            raise ValueError
        return stamp.astimezone(timezone.utc)
    except (ValueError, OverflowError):
        raise ValueError(field + " 应为含时区的 ISO 日期时间") from None


def check_window(start_arg, end_arg, trend):
    if start_arg is None and end_arg is None:
        return None
    if not trend:
        raise ValueError("时间窗仅适用于 --trend")
    start = utc_stamp(start_arg, "--window-start") if start_arg is not None else None
    end = utc_stamp(end_arg, "--window-end") if end_arg is not None else None
    distance = (N_CHECKS-1)*STEP
    try:
        start = start if start is not None else end-distance
        if end is not None and end != start+distance:
            raise ValueError("--window-end 为末槽起点，必须等于首槽起点 + 11 小时 30 分")
        return start, start+N_CHECKS*STEP
    except OverflowError:
        raise ValueError("时间窗超出日期范围") from None


def read_metrics(stream, trend=False, window=None):
    """Validate metric values, slots and timestamps without imputing data."""
    columns = (COLUMNS[0], "checked_at", *COLUMNS[2:]) if trend else COLUMNS
    rows = csv.reader(stream, strict=True)
    header = tuple(next(rows, ()))
    if window and not header:
        if not any(row for row in rows):
            return {}
        raise ValueError("缺少表头")
    if trend and header == columns[:-1]:
        columns = header
    elif header != columns:
        raise ValueError("表头必须为 " + ",".join(columns[:-1] if trend else columns))
    data = {}
    for row in rows:
        if not row:  # empty separator line
            continue
        where = f"第 {rows.line_num} 行"
        if len(row) != len(columns):
            raise ValueError(where + f"：应有 {len(columns)} 列")
        q, slot, *raw = (s.strip() for s in row)
        q = {"3": "Q3", "4": "Q4"}.get(q.upper(), q.upper())
        if q not in QUESTIONS:
            raise ValueError(where + "：question 应为 Q3/Q4")
        if trend:
            slot_id = utc_stamp(slot, where + "：checked_at")
        else:
            if slot not in SLOTS:
                raise ValueError(where + "：round 应为 1–10 的局序")
            slot_id = SLOTS[slot]
        key = (q, slot_id)
        if key in data:
            raise ValueError(f"{where}：{q} 记录重复")
        values = []
        for field, value in zip(COLUMNS[2:], raw[:1] if trend else raw):
            try:
                number = float(value)
                if not math.isfinite(number) or number < 0:
                    raise ValueError
            except ValueError:
                raise ValueError(f"{where}（{q}）：{field} 缺失或不是非负有限数") from None
            values.append(number)
        data[key] = tuple(values)
    if window:
        return {k: v for k, v in data.items() if window[0] <= k[1] < window[1]}
    if not data:
        raise ValueError("没有数据行")
    if trend:
        missing = [q for q in QUESTIONS if not any(key[0] == q for key in data)]
    else:
        missing = [f"{q}/{i}" for q in QUESTIONS for i in ROUNDS if (q, i) not in data]
    if missing:
        raise ValueError("缺少观测记录：" + "、".join(missing))
    return data


def svg_for(data, trend=False, window=None):
    title = "第三问与第四问：" + ("历次验收耗时趋势" if trend else "十局耗时对照")
    slots = sorted({k[1] for k in data})
    canvas_h = 468 if trend else 680
    root = ET.Element("svg", xmlns="http://www.w3.org/2000/svg", viewBox=f"0 0 960 {canvas_h}",
                      width="960", height=str(canvas_h), role="img", **{"aria-labelledby": "heading details"})
    def tag(parent, name, **attrs):
        return ET.SubElement(parent, name, {k.replace("_", "-"): str(v) for k, v in attrs.items()})
    tag(root, "title", id="heading").text = title
    tag(root, "desc", id="details").text = (
        "按实际验收检查时间绘制两题的耗时，每点取该题当次十局中最大的官方单件平均耗时。"
        if trend else "上图为官方单件平均耗时，下图为停止时总耗时；横轴为批内局序 1 至 10。")
    tag(root, "rect", width=960, height=canvas_h, fill="white")
    body = tag(root, "g", font_family="system-ui,'Noto Sans CJK SC','Microsoft YaHei',sans-serif", fill="#233645")
    def label(x, y, text, size=14, anchor="start", weight=400):
        tag(body, "text", x=x, y=y, font_size=size, text_anchor=anchor, font_weight=weight).text = text
    def stroke(q):
        style = {"stroke": COLORS[q], "stroke_width": 2.6, "fill": "none", "stroke_linejoin": "round"}
        if q == "Q4":
            style["stroke_dasharray"] = "7 5"
        return style
    def marker(parent, x, y, q):
        if q == "Q3":
            return tag(parent, "circle", cx=x, cy=y, r=5.5, stroke=COLORS[q], stroke_width=2, fill="white")
        return tag(parent, "path", d=f"M {x} {y-3.7:.2f} l 3.7 3.7 -3.7 3.7 -3.7 -3.7 Z", fill=COLORS[q])
    label(36, 44, title, 26, weight=700)
    for q, x, caption in [("Q3", 650, "第三问 Q3"), ("Q4", 795, "第四问 Q4")]:
        tag(body, "line", x1=x, x2=x+34, y1=37, y2=37, **stroke(q))
        marker(body, x+17, 37, q)
        label(x+42, 42, caption)
    left, right, height = 100, 900, 176
    if trend:
        start, end = window if window else (slots[0], slots[-1])
        span = (end - start).total_seconds()
        def x_pos(t):
            return round(left+(right-left)*(t-start).total_seconds()/span, 2) if span else (left+right)/2
        xs = {s: x_pos(s) for s in slots}
        if window:
            shown = [start+i*STEP for i in (0, 6, 12, 18, 23)]
        else:
            # Label only real observation times and keep neighboring labels apart.
            shown = [start]
            for t in slots[1:-1]:
                if xs[t]-xs[shown[-1]] >= 145 and xs[end]-xs[t] >= 145:
                    shown.append(t)
            if end != start:
                shown.append(end)
        ticks = []
        for t in shown:
            text = t.strftime("%H:%M:%S")
            if t.microsecond:
                text += "." + f"{t.microsecond:06d}".rstrip("0")
            ticks.append((x_pos(t), t.strftime("%Y-%m-%d"), text))
    else:
        xs = {i: round(left+(right-left)*(i-1)/9, 2) for i in slots}
        ticks = [(x, str(i), "") for i,x in xs.items()]
    if trend:
        height = 233
        panels = [(124, "每次验收十局中最大的单件平均耗时（秒/件）")]
    else:
        panels = [(125, "官方单件平均耗时（秒/件）"), (408, "到停止时的总耗时（秒）")]
    for j, (top, caption) in enumerate(panels):
        label(36, top-28, caption, 18, weight=650)
        # Each metric has its own zero-based scale, shared by both questions.
        peak = max((values[j] for values in data.values()), default=0.0) or 1.0
        for k in range(5):
            frac = k / 4
            y = top + height * (1-frac)
            tag(body, "line", x1=left, x2=right, y1=y, y2=y, stroke="#dbe3e7")
            if data:
                label(left-10, y+5, format(peak * frac, ".4g"), 13, "end")
        if window:
            group = tag(body, "g", id="planned-slot-starts")
            for slot_idx in range(N_CHECKS):
                t = start+slot_idx*STEP
                x = x_pos(t)
                tick = tag(group, "line", x1=x, x2=x, y1=top+height-4, y2=top+height+5, stroke="#a6b5bc")
                tag(tick, "title").text = f"计划时段 {slot_idx+1}：{t.isoformat()}"
            if not data:
                label((left+right)/2, top+height/2-12, "没有可绘制的实测", 17, "middle", 600)
        for x, tick_label, time_label in ticks:
            if not window:
                tag(body, "line", x1=x, x2=x, y1=top+height, y2=top+height+5, stroke="#7f939d")
            label(x, top+height+24, tick_label, anchor="middle")
            if time_label:
                label(x, top+height+41, time_label, 12, anchor="middle")
        for q in QUESTIONS:
            group = tag(body, "g", id=f"{COLUMNS[j+2]}-{q}")
            observed = [i for i in slots if (q, i) in data]
            points = [(xs[i], round(top+height*(1-data[q,i][j]/peak), 2)) for i in observed]
            if len(points) > 1:
                # In a fixed window, never bridge an entirely unobserved slot.
                segments = [[]]
                for idx, point in enumerate(points):
                    if window and idx and (observed[idx]-start)//STEP - (observed[idx-1]-start)//STEP > 1:
                        segments.append([])
                    segments[-1].append(point)
                for segment in segments:
                    if len(segment) >= 2:
                        tag(group, "polyline", points=" ".join(f"{x},{y}" for x,y in segment), **stroke(q))
            for i, (x, y) in zip(observed, points):
                point = marker(group, x, y, q)
                key = i.isoformat() if trend else f"第 {i} 局"
                tag(point, "title").text = f"{q} {key}：{data[q,i][j]} " + ("秒/件" if j == 0 else "秒")
    axis = "实际验收检查时间（UTC）" if trend else "批内局序"
    if window:
        axis += " · 细刻度为每半小时计划时段的起点"
    label(500, canvas_h-30, axis, 16, "middle")
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trend", action="store_true", help="以带时区的 checked_at 绘制历次验收趋势")
    parser.add_argument("--window-start", help="首个半小时计划时段的起点（带时区 ISO 日期时间）")
    parser.add_argument("--window-end", help="第 24 个半小时计划时段的起点（不等于窗口排除的右边界）")
    parser.add_argument("csv", type=Path, help="本地已脱敏 CSV")
    parser.add_argument("svg", type=Path, help="本地输出 SVG（同名图会被替换）")
    args = parser.parse_args()
    temp = None
    try:
        if args.svg.suffix.lower() != ".svg" or args.svg.resolve() == args.csv.resolve():
            raise ValueError("输出须是独立的 .svg 文件")
        window = check_window(args.window_start, args.window_end, args.trend)
        with args.csv.open(encoding="utf-8-sig", newline="") as f:
            image = svg_for(read_metrics(f, args.trend, window), args.trend, window)
        # Validate first, then atomically replace. Do not leave partial charts.
        with tempfile.NamedTemporaryFile(dir=args.svg.parent, delete=False) as f:
            temp = Path(f.name)
            f.write(image)
        os.replace(temp, args.svg)
    except (ValueError, csv.Error, OSError) as exc:
        print(f"图未更新：{exc}", file=sys.stderr)
        return 1
    finally:
        if temp is not None and temp.exists():
            temp.unlink()
    return 0


if __name__ == "__main__":
    sys.exit(main())
