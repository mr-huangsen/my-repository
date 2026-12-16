"""读取 control 的 .active / .log 日志，绘制车辆状态、跟踪误差和控制指令。"""

import argparse
from datetime import datetime
from pathlib import Path
import re

import matplotlib.pyplot as plt


PLOT_DIR = Path(__file__).resolve().parent
LOG_DIR = PLOT_DIR.parent / "logs"

# 保留日志和旧脚本里的 commond 拼写。每条记录按完整字段解析，避免拆开科学计数法。
RECORDS = {
    "current_point,x,y,v,phi,steer:": ("x", "y", "v", "phi", "steer"),
    "match_point,x,y,v,phi,kappa:": (
        "match_point_x", "match_point_y", "match_point_v", "match_point_phi", "match_point_kappa",
    ),
    "lat_error:error_d,error_dot_d,error_phi,error_dot_phi:": (
        "error_d", "error_dot_d", "error_phi", "error_dot_phi",
    ),
    "lon_error:error_s,error_dot_s,error_dot_dot_s:": ("error_s", "error_dot_s", "error_dot_dot_s"),
    "LQR RESULT:": ("LQR_RESULT",),
    "commond,lat :": ("commond_lat",),
    "commond, lon :": ("commond_lon",),
    "location receive success, x: ,y: ,yaw:": ("location_x", "location_y", "location_yaw"),
}
LOCAL_KEYS = ("local_path_x", "local_path_y", "local_path_phi", "local_path_kappa")
NUMBER = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
LOCATION = re.compile(
    rf"location receive success,\s*x:\s*({NUMBER}),\s*y:\s*({NUMBER}),\s*"
    rf"yaw:\s*({NUMBER})(?=\s*(?:,|$))"
)
LOCAL_POINT = re.compile(
    rf"local_path\.x:\s*({NUMBER}),\s*local_path\.y:\s*({NUMBER}),\s*"
    rf"local_path\.phi:\s*({NUMBER}),\s*local_path\.kappa:\s*({NUMBER})(?=\s*(?:,|$))"
)
TIMESTAMP = re.compile(r"^\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3})\]")


def extract_numbers_with_regex(text):
    """兼容同一行输出 lat 和 lon 的旧日志。"""
    match = re.search(rf"lat\s*[:=]\s*({NUMBER})\s*,\s*lon\s*[:=]\s*({NUMBER})", text, re.I)
    return tuple(map(float, match.groups())) if match else (None, None)


def extract_path_param(text):
    match = LOCAL_POINT.search(text)
    return tuple(map(float, match.groups())) if match else (None,) * 4


def parse_record(line):
    """每次只返回一组完整数据，跳过无关行和写到一半的记录。"""
    if "local_path.index:" in line:
        values = extract_path_param(line)
        if values[0] is not None:
            return LOCAL_KEYS, values
        return None

    if "location receive success" in line:
        match = LOCATION.search(line)
        if match:
            return ("location_x", "location_y", "location_yaw"), tuple(map(float, match.groups()))

    if "commond," in line and "lat" in line and "lon" in line:
        values = extract_numbers_with_regex(line)
        if values[0] is not None:
            return ("commond_lat", "commond_lon"), values

    for marker, keys in RECORDS.items():
        if marker not in line:
            continue
        fields = line.partition(marker)[2].split(",")
        if len(fields) != len(keys):
            return None
        try:
            return keys, tuple(map(float, fields))
        except ValueError:
            return None
    return None


def extract_vehicle_data(file_path):
    """按各条记录的日志时间绘图，缺少某个通道时不挪动其他通道的样本。"""
    data = {key: [] for keys in RECORDS.values() for key in keys}
    data.update({key: [] for key in LOCAL_KEYS})
    times = {key: [] for key in data}
    start = None
    with open(file_path, encoding="utf-8", errors="replace") as log:
        for line in log:
            record = parse_record(line)
            if record is None:
                continue
            keys, values = record
            stamp = TIMESTAMP.match(line)
            if stamp:
                now = datetime.fromisoformat(stamp[1])
                if start is None:
                    start = now
                elapsed = (now - start).total_seconds()
            for key, value in zip(keys, values):
                data[key].append(value)
                if stamp:
                    times[key].append(elapsed)
    data["times"] = times
    return data


def finish_figure(fig, save_path):
    if save_path:
        fig.savefig(save_path, dpi=180, bbox_inches="tight")
        print(f"已保存 {save_path}")
    return fig


def plot_series(data, title, series, save_path, columns=1):
    """每个通道单独使用自己的时间轴，无时间戳的旧日志使用采样序号。"""
    available = [item for item in series if data.get(item[0])]
    if not available:
        return None
    columns = min(columns, len(available))
    rows = (len(available) + columns - 1) // columns
    fig, axes = plt.subplots(rows, columns, figsize=(12, max(4, rows * 3.2)),
                             squeeze=False, layout="constrained")
    fig.suptitle(title, fontsize=15, fontweight="bold")
    for ax, (key, label, color) in zip(axes.flat, available):
        values = data[key]
        times = data.get("times", {}).get(key, [])
        timed = len(times) == len(values)
        ax.plot(times if timed else range(len(values)), values, color=color,
                linewidth=1.3, marker="." if len(values) == 1 else None)
        ax.set_ylabel(label)
        ax.set_xlabel("Elapsed log time (s)" if timed else "Sample index")
        ax.grid(True, linestyle="--", alpha=0.35)
    for ax in list(axes.flat)[len(available):]:
        ax.remove()
    return finish_figure(fig, save_path)


def plot_data(data, save_path=None):
    return plot_series(data, "Vehicle state", [
        ("x", "X (m)", "tab:blue"),
        ("y", "Y (m)", "tab:green"),
        ("v", "Speed (m/s)", "tab:orange"),
        ("phi", "Yaw (rad)", "tab:red"),
        ("steer", "Steering angle (rad)", "tab:purple"),
    ], save_path, columns=3)


def plot_error_data(data, save_path=None):
    return plot_series(data, "Tracking errors", [
        ("error_d", "Lateral error (m)", "tab:blue"),
        ("error_phi", "Heading error (rad)", "tab:green"),
        ("error_s", "Longitudinal error (m)", "tab:orange"),
    ], save_path)


def plot_control_commond_data(data, save_path=None):
    return plot_series(data, "Control commands", [
        ("LQR_RESULT", "LQR output (rad)", "tab:blue"),
        ("commond_lat", "Steering command (rad)", "tab:green"),
        ("commond_lon", "Speed command (m/s)", "tab:orange"),
    ], save_path)


def plot_comparison_chart(data, save_path=None):
    return plot_series(data, "Reference geometry and steering", [
        ("match_point_phi", "Reference yaw (rad)", "tab:orange"),
        ("match_point_kappa", "Reference curvature (1/m)", "tab:red"),
        ("commond_lat", "Steering command (rad)", "tab:purple"),
    ], save_path)


def plot_match_point_phi(data, save_path=None):
    return plot_series(data, "Reference heading", [
        ("match_point_phi", "Yaw (rad)", "tab:blue"),
    ], save_path)


def plot_match_point_v(data, save_path=None):
    return plot_series(data, "Reference speed", [
        ("match_point_v", "Speed (m/s)", "tab:blue"),
    ], save_path)


def plot_xy(data, title, curves, save_path):
    if not any(data.get(x) and data.get(y) for x, y, *_ in curves):
        return None
    fig, ax = plt.subplots(figsize=(11, 5), layout="constrained")
    for x, y, label, style in curves:
        if data.get(x) and data.get(y):
            ax.plot(data[x], data[y], style, label=label, linewidth=1.5,
                    marker="." if len(data[x]) == 1 else None)
    ax.set(title=title, xlabel="X (m)", ylabel="Y (m)")
    ax.legend()
    ax.grid(True, linestyle="--", alpha=0.35)
    return finish_figure(fig, save_path)


def plot_path_data(data, save_path=None):
    return plot_xy(data, "Vehicle and matched reference paths", [
        ("x", "y", "Vehicle", "-"),
        ("match_point_x", "match_point_y", "Matched reference", "--"),
    ], save_path)


def plot_local_path_data(data, save_path=None):
    return plot_xy(data, "Local path", [
        ("local_path_x", "local_path_y", "Local path", "-"),
    ], save_path)


def latest_log():
    files = [p for p in LOG_DIR.glob("control_*") if p.suffix in {".active", ".log"} and p.is_file()]
    if not files:
        raise FileNotFoundError(f"{LOG_DIR} 下没有 control 日志，请指定日志文件")
    return max(files, key=lambda path: path.stat().st_mtime_ns)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, nargs="?", help="日志文件，默认读取最新的 control 日志")
    parser.add_argument("-o", "--output-dir", type=Path, help="输出目录，默认为 plot/<日志文件名>/")
    parser.add_argument("--no-show", action="store_true", help="只保存图片，不弹出绘图窗口")
    args = parser.parse_args()
    if args.no_show:
        plt.switch_backend("Agg")

    plots = [
        ("vehicle_control_plot.png", plot_data),
        ("control_error_plot.png", plot_error_data),
        ("path.png", plot_path_data),
        ("local_path.png", plot_local_path_data),
        ("control_commond.png", plot_control_commond_data),
        ("comparison_chart.png", plot_comparison_chart),
        ("match_point_phi.png", plot_match_point_phi),
        ("match_point_v.png", plot_match_point_v),
    ]
    try:
        log = args.log or latest_log()
        print(f"读取日志 {log}")
        data = extract_vehicle_data(log)
        output = args.output_dir or PLOT_DIR / log.stem
        print(f"车辆状态 {len(data['x'])} 条，匹配点 {len(data['match_point_x'])} 条，"
              f"横向误差 {len(data['error_d'])} 条，转向指令 {len(data['commond_lat'])} 条")
        if not any(data[k] for k in ("x", "match_point_x", "error_d", "error_s", "commond_lat",
                                      "commond_lon", "LQR_RESULT", "local_path_x")):
            parser.error("未找到可绘制的控制数据，请检查日志内容")
        output.mkdir(parents=True, exist_ok=True)
        for filename, plot in plots:
            fig = plot(data, output / filename)
            if fig is not None and args.no_show:
                plt.close(fig)
    except OSError as error:
        parser.error(str(error))
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
