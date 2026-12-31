"""汇总 ComTool 的 d 导出。仅用 Python 标准库，不连接串口，不改日志。"""
import argparse
import csv
import re
from datetime import datetime
from pathlib import Path


PARAMS = "base kp outer inner search lost memory acute boost".split()
HEADER = ["日志", "导出序号", "版本", *PARAMS, "停车ms", "停车事件", "末尾连续全白ms",
          "锐角序号", "入弯ms", "触发事件", "方向", "首次见线ms", "首次黑线", "结束耗时ms",
          "结束事件", "控制器记录", "实车通过(手填)"]
RESULTS = {2: "回中解锁", 4: "横线清锁", 8: "丢线超时", 9: "锁向超时",
           10: "急转超时", 12: "外沿超时", 13: "运行限时", 18: "横线直行超时"}


def fields(line):
    return dict(re.findall(r"(\w+)=(-?[0-9A-F]+)", line))


def dumps(text, version):
    # 每次重新发 d 都会输出 PROFILE 和 START，不能用文件末尾的调参回执。
    for block in re.split(r"(?m)^(?:<= )?PROFILE ", text)[1:]:
        lines = [line.strip() for line in block.splitlines() if line.strip()]
        if len(lines) < 2 or lines[0] != version or not lines[1].startswith("START "):
            continue
        if "TRACE END" not in lines:  # stat 或未传完的 d
            continue
        lines = lines[:lines.index("TRACE END")]
        start = next((i for i, line in enumerate(lines) if line.startswith("TRACE BEGIN ")), None)
        if start is None or start+1 >= len(lines):
            continue
        frames = [line.split(",") for line in lines[start+2:]]
        if (not frames or str(len(frames)) != lines[start].split()[-1]
                or not all(re.fullmatch(r"\d+,[0-9A-F]{2},-?\d+,-?\d+,-?\d+,\d+,\d+,\d+,\d+,[01],[0-9A-F]{2}", line)
                           for line in lines[start+2:])):
            continue
        corners = [fields(line) for line in lines[2:start] if line.startswith("CORNER ")]
        yield fields(lines[1]), corners, frames


def from_trace(frames):
    """旧版无摘要，仅提取缓冲区内实际看到的 16/17/19。"""
    for i, f in enumerate(frames):
        if f[8] not in ("16", "17", "19"):
            continue
        c = dict(ms=f[0], evt=f[8], dir=f[5], seen="-1", ir="00", end="-1", result="0")
        for row in frames[i+1:]:
            dt = str(int(row[0])-int(f[0]))
            if c["seen"] == "-1" and row[10] != "00" and row[8] != "13":
                c.update(seen=dt, ir=row[10])
            if row[5] == "0" or row[9] == "1":
                c.update(end=dt, result=row[8])
                break
        yield c


def report(folder, version):
    for log in sorted(folder.glob("comtool_*.log")):
        text = log.read_text(encoding="utf-8-sig", errors="replace")
        for n, (params, corners, frames) in enumerate(dumps(text, version), 1):
            last = frames[-1]
            first = len(frames)-1
            while first > 0 and frames[first][1] == "00" and frames[first-1][1] == "00":
                first -= 1
            white = int(last[0])-int(frames[first][0])
            common = [log.name, n, version, *(params.get(k, "") for k in PARAMS),
                      last[0], last[8] if last[9] == "1" else "", white]
            if not corners:
                corners = list(from_trace(frames))
            if not corners:
                status = "未记录锐角锁向"
                if last[8] == "18":
                    status += "，横线直行超时"
                if last[8] == "8" and white == 400:
                    status += "，短时找线" if frames[first][8] == "15" else "，短时丢线"
                yield common + [""]*8 + [status, ""]
            for i, c in enumerate(corners, 1):
                result = int(c["result"])
                status = RESULTS.get(result, "未记录结束")
                if c["seen"] == "-1" and result == 8:
                    status = "未见线超时"
                yield common + [i, c["ms"], c["evt"], {"1":"左","2":"右"}.get(c["dir"], "?"),
                                c["seen"], c["ir"], c["end"], result, status, ""]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", nargs="?", type=Path, default=Path("D:/comtool"))
    parser.add_argument("--version", default="P5.11.49")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    rows = list(report(args.folder, args.version))
    if not rows:
        parser.exit(1, f"{args.folder} 没有 {args.version} 的完整 d 导出。\n")
    out = args.out or Path(f"锐角汇总_{datetime.now():%Y%m%d_%H%M%S}.csv")
    with out.open("x", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        writer.writerows(rows)
    print(f"{len(rows)} 行，{out.resolve()}。每次完整导出均保留，同一趟重复发 d 请只计一次。")
