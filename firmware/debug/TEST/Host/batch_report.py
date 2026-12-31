"""右锐角局部测试。读取完整 d，按首个锐角及 START 九项参数统计。"""
import argparse
import csv
import re
from datetime import datetime
from pathlib import Path

from corner_report import PARAMS, dumps


def presets():
    # 直接使用配套测试工程的表。匹配仅表明数值相同，不表示曾发送过 set。
    source = (Path(__file__).resolve().parents[1] / "Inc/track_command.h").read_text(encoding="utf-8")
    entries = re.findall(r"\{([\d, -]+)\}, /\* (set\d+) \*/", source)
    return {tuple(x.strip() for x in values.split(",")): name for values, name in entries}


def collect(folder, version, since=""):
    seen = {}
    table = presets()
    for path in sorted(folder.glob("comtool_*.log")):
        if path.stem[8:] < since:
            continue
        text = path.read_text(encoding="utf-8-sig", errors="replace")
        for n, (params, corners, frames) in enumerate(dumps(text, version), 1):
            ref = f"{path.name}#{n}"
            if any(k not in params for k in PARAMS) or any(
                not {"ms","evt","dir","seen","end","result"} <= c.keys() for c in corners
            ):
                print("跳过缺字段记录", ref)
                continue
            key = tuple(params[k] for k in PARAMS)
            # 完全相同的导出仍保留明细，汇总只计第一次。
            identity = (key, tuple(tuple(sorted(c.items())) for c in corners),
                        tuple(map(tuple, frames)))
            duplicate = seen.get(identity, "")
            seen.setdefault(identity, ref)
            c = corners[0] if corners else {}
            right = c.get("dir") == "2"
            hit = int(c.get("seen", "-1"))
            unlocked = right and c.get("result") == "2"
            last = frames[-1]
            stop = last[8] if last[9] == "1" else ""
            label = ("未记录锐角" if not c else "首锁非右" if not right else
                     "回中解锁" if unlocked else "未见线" if hit < 0 else "见线未解锁")
            margin = int(params["acute"]) - hit if right and hit >= 0 and int(params["acute"]) else ""
            yield [ref, duplicate, table.get(key, "自定义"), *key, len(corners),
                   c.get("evt",""), c.get("dir",""), c.get("seen",""), margin,
                   c.get("end",""), c.get("result",""), label, last[0], stop, "", ""]


def save(rows, prefix):
    groups = {}
    with prefix.with_suffix(".csv").open("x", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        columns = ["导出", "疑似重复来源", "匹配组", *PARAMS, "锐角数", "首事件", "方向",
                         "见线ms", "右锁见线余量ms", "结束ms", "结果", "首弯状态", "末帧ms",
                         "停车事件", "实车通过(手填)", "电压与备注(手填)"]
        writer.writerow(columns)
        for row in rows:
            writer.writerow(row)
            if not row[1]:
                groups.setdefault(tuple(row[2:3+len(PARAMS)]), []).append(dict(zip(columns, row)))
    with prefix.with_name(prefix.name+"_分组.csv").open("x", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["匹配组", *PARAMS, "有效导出", "首锁右", "右锁见线", "右锁回中",
                         "右锁回中且限时停车", "右锁最晚见线ms", "最小余量ms"])
        for key, group in groups.items():
            right = [r for r in group if r["方向"] == "2"]
            hits = [int(r["见线ms"]) for r in right if int(r["见线ms"]) >= 0]
            margins = [r["右锁见线余量ms"] for r in right if r["右锁见线余量ms"] != ""]
            ok = [r for r in right if r["结果"] == "2"]
            writer.writerow([*key, len(group), len(right), len(hits), len(ok),
                             sum(r["停车事件"] == "13" for r in ok), max(hits,default=""), min(margins,default="")])
            print(key[0], "右锁回中", len(ok), "/", len(group), "最晚见线", max(hits,default="—"))
    print("明细及分组", prefix.resolve(), "疑似重复", sum(bool(r[1]) for r in rows))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", nargs="?", type=Path, default=Path("D:/comtool"))
    parser.add_argument("--version", default="P5.11.49")
    parser.add_argument("--since", default="", help="首份导出文件的时间，例如 2026_12_20_20_38_29")
    args = parser.parse_args()
    rows = list(collect(args.folder, args.version, args.since))
    if not rows:
        parser.exit(1, "该时间段没有可用的完整 d 导出。\\n")
    save(rows, Path(f"局部右锐角_{args.version.replace('.', '-')}_{datetime.now():%Y%m%d_%H%M%S}"))
