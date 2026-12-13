"""Launch with python -m supports.thumac_monitor."""
import queue
import re
import statistics
import threading
import time
import tkinter as tk
from collections import Counter, defaultdict, deque
from dataclasses import dataclass, field
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import serial
from serial.tools import list_ports

from .ble_dfu import read_application_zip, scan_dfu_devices, upload_dfu
from .protocol import (KINDS, Observation, Stream, diagnostic_summary,
                       measurement_summary, summarize, timing_summary)
from .upgrade import connected_ble_devices, find_jlink, program_hex


BG = "#F5F8FC"
PANEL = "#FFFFFF"
FIELD = "#EAF1F7"
INK = "#182637"
MUTED = "#47596C"
TEAL = "#09644F"
LINE = "#B9C8D7"
SELECTED = "#CFE5FA"
SUCCESS_CELL = "#DDF2E9"
LOW_COVERAGE = "#FFF0D5"
STAMP_TX = "#DFEDFC"
HEX_HEADER = "#164C8B"
FONT = "Microsoft YaHei UI"
WINDOWS = ("3", "10", "30", "60")
LINK_COLORS = ("#005AB5", "#C44900", "#7225A5", "#007451", "#A91A55", "#786100",
               "#007587", "#374151")
SUBPLOT_LIMIT = 3
LINK_SWITCH_LIMIT = 15
FRAME_LABELS = {0x32: "网络连通性", 0x37: "IMU", 0x38: "组网诊断", 0x39: "任务计时"}

QUERIES = {
    "运行状态": "STATUS", "MAC 配置": "MACCFG?", "PHY 配置": "PHYCFG?",
    "算法配置": "ALGOCFG?", "节点 ID": "DEVICEID", "序列号": "SN",
    "软件版本": "SW",
    "测距系数": "RANGECOEF", "PDoA 校准": "PDOA", "方位校准表": "AOACOEF",
    "方位偏置": "AOAOFFSET", "姿态配置": "POSE", "串口接收压测统计": "RXTEST?",
}
COMMAND_DESCRIPTIONS = {
    "LIST": "列出当前固件支持的命令",
    "PDOA": "查询或设置相位差校准参数",
    "SN": "查询或保存 12 位数字设备序列号",
    "MACCFG": "保存本机编号和时隙长度，配置变化后重启",
    "MACCFG?": "查询组网角色、时隙和本机编号",
    "PHYCFG?": "查询信道、速率和前导码等射频配置",
    "ALGOCFG?": "查询算法及数据上报状态",
    "RXTEST": "开启或关闭串口接收压测",
    "RXTEST?": "查询压测接收帧数、校验错误和丢字节数",
    "STATUS": "查询节点编号、上报开关与距离校准系数",
    "DEVICEID": "查询或设置节点编号，设置后重启",
    "TASKTIMING": "查询或切换任务计时，设置变化后重启",
    "SW": "查询固件软件版本",
    "OTA": "进入蓝牙固件升级模式",
    "RANGECOEF": "查询或设置距离校准系数",
    "AOACOEF": "查询或设置 36 项方位角校准表",
    "AOAOFFSET": "查询或设置方位角偏置",
    "MATRIXOUT": "查询或开关时间戳矩阵上报",
    "IMUOUT": "查询或开关 IMU 上报",
    "UWBOUT": "查询或开关距离和方位角上报",
    "DIAGOUT": "查询或开关组网诊断上报",
    "POSE": "查询或设置静态标志、位置和姿态",
}
MATRIX_OUTPUT_LABEL = "时间戳矩阵上报"
OUTPUTS = {"UWB 测量": "UWBOUT", MATRIX_OUTPUT_LABEL: "MATRIXOUT", "IMU": "IMUOUT",
           "组网诊断": "DIAGOUT", "任务计时": "TASKTIMING"}
FRAME_TEMPLATES = {0x32: "536 B", 0x37: "14 B", 0x38: "随版本变化",
                   0x39: "随版本变化"}
MAC_WRITE_PREFIXES = ("AT+DEVICEID=", "AT+MACCFG=")
ALGORITHM_FIELDS = {
    "SYNC", "RANGING", "TDOA", "TDMA", "LOG", "RESULT_LOG", "ROS",
    "UWBOUT", "MATRIXOUT", "IMUOUT", "DIAGOUT", "TASKTIMING",
}
RETIRED_FIELDS = {"OPENFLAG", "RESSWITCH", "ASCIIOUT", "HW", "PROINFO"}


@dataclass
class Reply:
    number: int
    command: str
    clock: str = field(default_factory=lambda: time.strftime("%H:%M:%S"))
    lines: list = field(default_factory=list)
    result: str = "pending"


def reply_result(command, line):
    if line == "CMD FAIL!" or line.startswith("ERROR:"):
        return "failed"
    if command.endswith("?"):
        return "ok" if line.startswith("+" + command[3:-1] + ":") else None
    return "ok" if line == "CMD PASS!" else None


def readable_reply(line):
    matrix_field = f"{MATRIX_OUTPUT_LABEL}（MATRIXOUT）"
    if line.startswith("MATRIXOUT = "):
        return matrix_field + line[len("MATRIXOUT"):]
    if re.match(r"^\+[A-Z]+:[A-Z_]+=", line):
        group, _, body = line.partition(":")
        fields = body.split(",")
        if group == "+ALGOCFG":
            fields = [item for item in fields if item.partition("=")[0] in ALGORITHM_FIELDS]
            fields = [matrix_field + item[len("MATRIXOUT"):] if item.startswith("MATRIXOUT=") else item
                      for item in fields]
        return f"{group}: " + ", ".join(fields)
    return line


def describe_command(line):
    if not re.fullmatch(r"AT\+[A-Z][A-Z0-9_]*\??", line):
        return line
    return f"{line}  —  {COMMAND_DESCRIPTIONS.get(line[3:], '中文说明未收录')}"


class Port:
    def __init__(self, name, baud, events):
        self.name, self.baud, self.events = name, baud, events
        self.requests = queue.Queue()
        self.stop = threading.Event()
        self.connection = None
        self.stream = Stream()
        self.observation = Observation()
        self.measurement_start = float("-inf")
        self.link_styles = {}
        self.latest = {}
        self.arrivals = defaultdict(lambda: deque(maxlen=320))
        self.history = {0x37: deque(maxlen=320), 0x38: deque(maxlen=2), 0x39: deque(maxlen=2)}
        self.counts = Counter()
        self.last_seen = 0
        self.outputs = {}
        self.mac_config = {}
        self.output_pending = None
        self.output_readback = False
        self.mac_write = None
        self.mac_readback = False
        self.sn = ""
        self.sn_pending = None
        self.sn_readback = False
        self.exchange = None
        self.command_number = 0
        threading.Thread(target=self.run, name=f"THUMAC {name}", daemon=True).start()

    def run(self):
        try:
            with serial.Serial(self.name, self.baud, timeout=0.045, write_timeout=0.5) as conn:
                self.connection = conn
                self.events.put((self, "open", None))
                cmd, deadline, next_send = None, 0, 0
                while not self.stop.is_set():
                    now = time.monotonic()
                    if cmd and now >= deadline:
                        self.events.put((self, "complete", "timeout"))
                        cmd = None
                    if cmd is None and now >= next_send:
                        try:
                            cmd = self.requests.get_nowait()
                        except queue.Empty:
                            pass
                        else:
                            conn.write((cmd + "\r\n").encode("ascii"))
                            self.events.put((self, "command", cmd))
                            deadline = time.monotonic() + 3
                    data = conn.read(min(8192, conn.in_waiting) or 1)
                    if data:
                        frames = self.stream.feed(data)
                        self.events.put((self, "data", (time.monotonic(), frames, self.stream.errors.copy())))
                        if cmd:
                            for line in frames:
                                if not isinstance(line, str):
                                    continue
                                result = reply_result(cmd, line)
                                if result:
                                    self.events.put((self, "complete", result))
                                    if result == "ok" and cmd.startswith((*MAC_WRITE_PREFIXES, "AT+TASKTIMING=")):
                                        next_send = time.monotonic() + 1.7
                                    cmd = None
                                    break
        except (OSError, ValueError, OverflowError) as exc:
            self.events.put((self, "error", str(exc)))
        finally:
            self.connection = None

    def shutdown(self):
        self.stop.set()
        conn = self.connection
        if conn is not None:
            try:
                conn.cancel_read()
            except (serial.SerialException, OSError, AttributeError):
                pass


class Toggle(tk.Canvas):
    def __init__(self, parent, command):
        super().__init__(parent, width=98, height=30, background=BG, highlightthickness=0,
                         cursor="hand2", takefocus=True)
        self.state = None
        self.bind("<Button-1>", lambda _: command())
        self.bind("<space>", lambda _: command())
        self.bind("<Return>", lambda _: command())
        self.draw(None)

    def draw(self, value, label=None):
        key = value, label
        if self.state == key:
            return
        self.state = key
        self.delete("all")
        color = TEAL if value is True else "#748699" if value is False else LINE
        for left in (2, 24):
            self.create_oval(left, 3, left + 24, 27, fill=color, outline="")
        self.create_rectangle(14, 3, 36, 27, fill=color, outline="")
        x = 26 if value is True else 4
        self.create_oval(x, 5, x + 20, 25, fill=PANEL, outline="")
        if label is None:
            label = "开启" if value is True else "关闭" if value is False else value or "未读"
        self.create_text(54, 15, anchor="w", text=label, fill=INK, font=(FONT, 9))


class Grid(ttk.Frame):
    def __init__(self, parent):
        super().__init__(parent)
        self.canvas = tk.Canvas(self, background=BG, highlightthickness=0, height=290)
        xbar = ttk.Scrollbar(self, orient="horizontal", command=self.canvas.xview)
        ybar = ttk.Scrollbar(self, command=self.canvas.yview)
        self.canvas.configure(xscrollcommand=xbar.set, yscrollcommand=ybar.set)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        ybar.grid(row=0, column=1, sticky="ns")
        xbar.grid(row=1, column=0, sticky="ew")
        self.columnconfigure(0, weight=1)
        self.rowconfigure(0, weight=1)
        self.signature = None

    def draw(self, nodes, cells, empty, width=117):
        signature = (tuple(nodes), tuple(cells.items()), empty, width)
        if signature == self.signature:
            return
        self.signature = signature
        c = self.canvas
        c.delete("all")
        if not nodes:
            c.create_text(22, 32, anchor="w", fill=MUTED, font=(FONT, 10), text=empty)
            c.configure(scrollregion=(0, 0, 420, 100))
            return
        left, top, height = 54, 32, 48
        for k, node in enumerate(nodes):
            c.create_text(left + (k + 0.5) * width, 15, text=str(node), fill=MUTED, font=(FONT, 10, "bold"))
            c.create_text(24, top + (k + 0.5) * height, text=str(node), fill=MUTED, font=(FONT, 10, "bold"))
        for i, observer in enumerate(nodes):
            for j, target in enumerate(nodes):
                x, y = left + j * width, top + i * height
                value, hint, color = cells.get((observer, target), ("—", "", PANEL))
                c.create_rectangle(x, y, x + width - 2, y + height - 2, fill=color, outline="")
                c.create_text(x + width / 2, y + (15 if hint else 22), text=value,
                              fill=INK if value != "—" else MUTED, font=(FONT, 10, "bold"))
                if hint:
                    c.create_text(x + width / 2, y + 34, text=hint, fill=MUTED, font=(FONT, 8))
        c.configure(scrollregion=(0, 0, left + len(nodes) * width, top + len(nodes) * height))


class PageTabs(ttk.Frame):
    """Fixed-size navigation with independent content pages."""

    def __init__(self, parent, on_change):
        super().__init__(parent)
        self.on_change = on_change
        self.current = None
        self.items = {}
        self.rail_items = []
        self.rail = tk.Frame(self, background=FIELD, padx=3, pady=0)
        self.rail.pack(fill="x")
        self.rail.bind("<Configure>", lambda _: self.layout_tabs())
        tk.Frame(self, background=LINE, height=1).pack(fill="x")
        self.outlet = ttk.Frame(self)
        self.outlet.pack(fill="both", expand=True)

    def add(self, key, label):
        button_height, indicator_height = 37, 3
        item = tk.Frame(self.rail, background=FIELD)
        button = tk.Button(item, text=label, font=(FONT, 10), padx=7, pady=8,
                           relief="flat", borderwidth=0, highlightthickness=0,
                           background=FIELD, foreground=MUTED, activebackground=SELECTED,
                           activeforeground=INK, command=lambda: self.select(key))
        item.configure(width=button.winfo_reqwidth(), height=button_height + indicator_height)
        button.place(x=0, y=0, relwidth=1, height=button_height)
        button.bind("<Left>", lambda _: self.step(-1))
        button.bind("<Right>", lambda _: self.step(1))
        underline = tk.Frame(item, height=3, background=FIELD)
        underline.place(x=0, y=button_height, relwidth=1, height=indicator_height)
        page = ttk.Frame(self.outlet, padding=(12, 9))
        self.items[key] = (page, button, underline)
        self.rail_items.append(item)
        self.layout_tabs()
        if self.current is None:
            self.select(key, notify=False)
        return page

    def layout_tabs(self):
        width = self.rail.winfo_width() - 6
        row, used = 0, 0
        for item in self.rail_items:
            size = item.winfo_reqwidth() + 2
            if used and used + size > width:
                row, used = row + 1, 0
            item.place(x=used + 3, y=40 * row)
            used += size
        self.rail.configure(height=40 * (row + 1))

    def select(self, key, notify=True):
        if key == self.current:
            return
        if self.current is not None:
            page, button, underline = self.items[self.current]
            page.pack_forget()
            button.configure(background=FIELD, foreground=MUTED)
            underline.configure(background=FIELD)
        self.current = key
        page, button, underline = self.items[key]
        button.configure(background=PANEL, foreground=HEX_HEADER)
        underline.configure(background=HEX_HEADER)
        page.pack(fill="both", expand=True)
        if notify:
            self.on_change()

    def step(self, offset):
        keys = list(self.items)
        target = keys[(keys.index(self.current) + offset) % len(keys)]
        self.select(target)
        self.items[target][1].focus_set()
        return "break"


@dataclass
class FrameView:
    kind: int
    freeze: tk.BooleanVar
    note: ttk.Label
    title: ttk.Label
    detail: ttk.Label
    grid: Grid = None
    chart: tk.Canvas = None
    source: str = ""
    frame: object = None
    chart_size: tuple = ()


class App:
    def __init__(self, root):
        self.root = root
        self.events = queue.Queue()
        self.ota_pending = None
        self.ports = {}
        self.console = defaultdict(lambda: deque(maxlen=100))
        self.console_version = None
        self.frame_views = {}
        self.pickers = []
        self.matrix_redraw_at = 0.0
        self.trend_redraw_at = 0.0
        self.status = tk.StringVar(value="选择一个或多个节点串口")
        self.seconds = tk.StringVar(value="10")
        self.trend_seconds = tk.StringVar(value="10")
        self.source = tk.StringVar()
        self.baud = tk.StringVar(value="460800")
        self.port_names = []
        root.title("THUMAC 串口工作台")
        root.geometry("1220x820")
        root.minsize(920, 670)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.theme()
        self.build()
        self.refresh_ports()
        self.poll()
        self.render()

    def theme(self):
        style = ttk.Style()
        style.theme_use("clam")
        style.configure(".", font=(FONT, 10), background=BG, foreground=INK, fieldbackground=FIELD,
                        bordercolor=LINE, lightcolor=LINE, darkcolor=LINE, troughcolor=PANEL)
        style.configure("TButton", background=FIELD, padding=(9, 5))
        style.map("TButton", background=[("active", SELECTED)])
        style.configure("Title.TLabel", font=(FONT, 23, "bold"), foreground=INK)
        style.configure("Section.TLabel", font=(FONT, 13, "bold"), foreground=TEAL)
        style.configure("Muted.TLabel", foreground=MUTED)
        style.configure("Treeview", background=PANEL, foreground=INK, rowheight=27)
        style.configure("Treeview.Heading", background=FIELD, foreground=INK)
        style.map("Treeview", background=[("selected", SELECTED)],
                  foreground=[("selected", INK)])
        style.map("TCombobox", fieldbackground=[("readonly", FIELD)],
                  foreground=[("readonly", INK)], selectbackground=[("readonly", FIELD)],
                  selectforeground=[("readonly", INK)])
        self.root.option_add("*TCombobox*Listbox.background", PANEL)
        self.root.option_add("*TCombobox*Listbox.foreground", INK)
        self.root.option_add("*TCombobox*Listbox.selectBackground", SELECTED)
        self.root.option_add("*TCombobox*Listbox.selectForeground", INK)

    def build(self):
        header = ttk.Frame(self.root, padding=(18, 13))
        header.pack(fill="x")
        ttk.Label(header, text="THUMAC 串口工作台", style="Title.TLabel").pack(side="left")
        ttk.Label(header, text="8N1 · 无流控", style="Muted.TLabel").pack(side="right")
        body = ttk.Frame(self.root, padding=(18, 0, 18, 12))
        body.pack(fill="both", expand=True)
        sidebar = ttk.Frame(body, width=166, padding=(0, 10, 14, 0))
        sidebar.pack(side="left", fill="y")
        ttk.Label(sidebar, text="串口", style="Section.TLabel").pack(anchor="w")
        self.port_box = tk.Listbox(sidebar, height=7, width=17, selectmode="extended",
                                   exportselection=False, background=PANEL, foreground=INK,
                                   selectbackground=SELECTED, selectforeground=INK, highlightbackground=LINE,
                                   highlightcolor=TEAL, relief="flat", font=("Consolas", 11))
        self.port_box.pack(fill="x", pady=(8, 6))
        ttk.Label(sidebar, text="波特率（连接时使用）", style="Muted.TLabel").pack(anchor="w")
        ttk.Combobox(sidebar, width=12, textvariable=self.baud,
                     values=("9600", "57600", "115200", "230400", "460800", "921600", "1000000")
                     ).pack(fill="x", pady=(3, 7))
        for label, callback in [("刷新串口", self.refresh_ports), ("连接所选", self.connect),
                                ("断开所选", self.disconnect)]:
            ttk.Button(sidebar, text=label, command=callback).pack(fill="x", pady=2)
        ttk.Label(sidebar, text="Ctrl / Shift 多选", style="Muted.TLabel").pack(anchor="w", pady=8)
        self.port_info = ttk.Label(sidebar, width=17, wraplength=146, justify="left", foreground=TEAL)
        self.port_info.pack(anchor="nw", fill="x", pady=(6, 0))
        ttk.Label(sidebar, text="串口状态", style="Section.TLabel").pack(anchor="w", pady=(18, 5))
        self.health = ttk.Label(sidebar, width=16, wraplength=146, justify="left", style="Muted.TLabel")
        self.health.pack(anchor="w")
        self.pages = PageTabs(body, lambda: self.refresh_view(force=True))
        self.pages.pack(side="left", fill="both", expand=True)
        self.config_page()
        self.matrices()
        self.measurement_page()
        self.frame_page(0x37, FRAME_LABELS[0x37])
        self.timestamp_page()
        for kind in (0x38, 0x32, 0x39):
            self.frame_page(kind, FRAME_LABELS[kind])
        self.ota_page()
        self.debugger_page()
        footer = ttk.Label(self.root, textvariable=self.status, padding=(18, 3, 18, 8),
                           style="Muted.TLabel")
        footer.pack(fill="x")

    def matrices(self):
        page = self.pages.add("measurements", "测距与测角")
        top = ttk.Frame(page)
        top.pack(fill="x", pady=(0, 5))
        ttk.Label(top, text="滚动窗口").pack(side="left")
        ttk.Combobox(top, width=5, state="readonly", values=WINDOWS,
                     textvariable=self.seconds).pack(side="left", padx=6)
        ttk.Label(top, text="秒 · 行为观测节点，列为目标节点 · 格内含标准差和有效率",
                  style="Muted.TLabel").pack(side="left")
        self.matrix_note = ttk.Label(page, style="Muted.TLabel")
        self.matrix_note.pack(anchor="w", pady=(0, 6))
        for title, attr in [("距离中位数（m）", "range_grid"), ("方位角圆均值（°）", "angle_grid")]:
            ttk.Label(page, text=title, style="Section.TLabel").pack(anchor="w", pady=(4, 3))
            grid = Grid(page)
            grid.pack(fill="both", expand=True)
            setattr(self, attr, grid)

    def source_picker(self, parent):
        picker = ttk.Combobox(parent, width=10, state="readonly", textvariable=self.source)
        picker.pack(side="left", padx=(0, 8))
        picker.bind("<<ComboboxSelected>>", lambda _: self.refresh_view(force=True))
        self.pickers.append(picker)
        return picker

    def measurement_page(self):
        page = self.pages.add("measurement_trends", "测距与测角实时图像")
        modes = ttk.Frame(page)
        modes.pack(fill="x", pady=(0, 6))
        self.trend_mode = tk.StringVar(value="overlay")
        self.trend_detail = tk.BooleanVar(value=True)
        for mode, label in (("overlay", "叠加总览"), ("subplots", "链路子图")):
            ttk.Radiobutton(modes, text=label, value=mode, variable=self.trend_mode,
                            command=self.show_trend_mode).pack(side="left", padx=(0, 12))
        self.detail_toggle = ttk.Checkbutton(modes, text="细节缩放", variable=self.trend_detail,
                                             command=lambda: self.refresh_view(force=True))
        self.detail_toggle.pack(side="left")
        self.detail_toggle.state(["disabled"])
        top = ttk.Frame(page)
        top.pack(fill="x", pady=(0, 5))
        self.source_picker(top)
        ttk.Label(top, text="滚动窗口（秒）").pack(side="left")
        window = ttk.Combobox(top, width=4, state="readonly", values=WINDOWS,
                              textvariable=self.trend_seconds)
        window.pack(side="left", padx=6)
        window.bind("<<ComboboxSelected>>", lambda _: self.refresh_view(force=True))
        self.trend_note = ttk.Label(top, style="Muted.TLabel")
        self.trend_note.pack(side="left", padx=5)
        ttk.Button(top, text="清空并重新收集", command=self.clear_measurements).pack(side="right")

        self.subplot_controls = ttk.Frame(page)
        self.subplot_link_note = ttk.Label(self.subplot_controls, style="Muted.TLabel")
        self.subplot_link_note.grid(row=0, column=0, columnspan=3, sticky="w")
        self.subplot_prev = ttk.Button(self.subplot_controls, text="上一页", command=lambda: self.step_link_page(-1))
        self.subplot_next = ttk.Button(self.subplot_controls, text="下一页", command=lambda: self.step_link_page(1))
        self.subplot_prev.grid(row=0, column=3, sticky="e")
        self.subplot_next.grid(row=0, column=4, sticky="e")
        self.subplot_switches = []
        for index in range(LINK_SWITCH_LIMIT):
            toggle = Toggle(self.subplot_controls, lambda slot=index: self.toggle_subplot_link(slot))
            toggle.configure(width=110)
            toggle.grid(row=1 + index // 5, column=index % 5, sticky="w")
            self.subplot_switches.append(toggle)
        self.subplot_source = None
        self.subplot_selected = None
        self.subplot_switch_peers = ()
        self.subplot_link_page = 0
        self.trend_plots = ttk.Frame(page)
        self.trend_plots.pack(fill="both", expand=True)
        self.overlay_plots = ttk.Frame(self.trend_plots)
        self.overlay_plots.pack(fill="both", expand=True)
        self.trend_canvases = []
        for name in ("距离（m）", "方位角（°）"):
            ttk.Label(self.overlay_plots, text=name, style="Section.TLabel").pack(anchor="w")
            canvas = tk.Canvas(self.overlay_plots, background=PANEL, height=96, highlightthickness=0)
            canvas.pack(fill="both", expand=True, pady=(2, 4))
            self.trend_canvases.append(canvas)

        self.subplot_plots = ttk.Frame(self.trend_plots)
        for column, name in enumerate(("距离（m）", "方位角（°）")):
            self.subplot_plots.columnconfigure(column, weight=1, uniform="measurement")
            ttk.Label(self.subplot_plots, text=name, style="Section.TLabel").grid(
                row=0, column=column, sticky="w")
        self.subplot_rows = []
        for index in range(SUBPLOT_LIMIT):
            row = 1 + 2 * index
            heading = ttk.Label(self.subplot_plots)
            heading.grid(row=row, column=0, columnspan=2, sticky="w")
            canvases = []
            for column in range(2):
                canvas = tk.Canvas(self.subplot_plots, background=PANEL, height=64, highlightthickness=0)
                canvas.grid(row=row + 1, column=column, sticky="nsew", padx=(0, 5), pady=(0, 3))
                canvases.append(canvas)
            self.subplot_rows.append((heading, canvases))

        self.trend_stats_note = ttk.Label(page, text="窗口统计 · 链路颜色对应曲线 · 标准差按样本计算",
                                         style="Muted.TLabel")
        self.trend_stats_note.pack(anchor="w")
        panel = ttk.Frame(page)
        panel.pack(fill="x", pady=(3, 0))
        columns = ("link", "range_mean", "range_median", "range_sd",
                   "angle_mean", "angle_median", "angle_sd")
        headings = ("本机 → 目标", "均值 (m)", "中位数 (m)", "标准差 (m)",
                    "均值 (°)", "中位数 (°)", "标准差 (°)")
        self.trend_stats = ttk.Treeview(panel, columns=columns, show="headings", height=3)
        for column, heading in zip(columns, headings):
            self.trend_stats.heading(column, text=heading)
            self.trend_stats.column(column, width=88, minwidth=68, anchor="center")
        bar = ttk.Scrollbar(panel, command=self.trend_stats.yview)
        self.trend_stats.configure(yscrollcommand=bar.set)
        bar.pack(side="right", fill="y")
        self.trend_stats.pack(side="left", fill="x", expand=True)

    def show_trend_mode(self):
        subplots = self.trend_mode.get() == "subplots"
        visible, hidden = ((self.subplot_plots, self.overlay_plots) if subplots
                           else (self.overlay_plots, self.subplot_plots))
        hidden.pack_forget()
        visible.pack(fill="both", expand=True)
        self.detail_toggle.state(["!disabled"] if subplots else ["disabled"])
        if subplots:
            self.subplot_controls.pack(before=self.trend_plots, fill="x", pady=(0, 4))
        else:
            self.subplot_controls.pack_forget()
        self.trend_stats_note.configure(text="窗口统计 · 三角标记超出纵轴的样本"
                                        if subplots else "窗口统计 · 链路颜色对应曲线 · 标准差按样本计算")
        self.root.after_idle(lambda: self.refresh_view(force=True))

    def step_link_page(self, offset):
        self.subplot_link_page += offset
        self.refresh_view(force=True)

    def toggle_subplot_link(self, slot):
        if slot >= len(self.subplot_switch_peers):
            return
        peer = self.subplot_switch_peers[slot]
        if peer in self.subplot_selected:
            self.subplot_selected.remove(peer)
        elif len(self.subplot_selected) >= SUBPLOT_LIMIT:
            messagebox.showerror("链路选择超限", "最多同时开启 3 条链路，请先关闭一条已选链路。",
                                 parent=self.root)
            return
        else:
            self.subplot_selected.add(peer)
        self.refresh_view(force=True)

    def update_link_switches(self, port, node, peers):
        source = port, node
        if self.subplot_source != source:
            self.subplot_source = source
            self.subplot_selected = None
            self.subplot_link_page = 0
        if self.subplot_selected is None and peers:
            self.subplot_selected = set(peers[:SUBPLOT_LIMIT])
        selected = self.subplot_selected if self.subplot_selected is not None else set()
        selected.intersection_update(peers)

        last_page = max(0, (len(peers) - 1) // LINK_SWITCH_LIMIT)
        self.subplot_link_page = min(max(0, self.subplot_link_page), last_page)
        start = self.subplot_link_page * LINK_SWITCH_LIMIT
        self.subplot_switch_peers = peers[start:start + LINK_SWITCH_LIMIT]
        note = f"选择链路 · 已选 {len(selected)}/{SUBPLOT_LIMIT}"
        if last_page:
            note += f" · 第 {self.subplot_link_page + 1}/{last_page + 1} 页"
            self.subplot_prev.grid()
            self.subplot_next.grid()
            self.subplot_prev.state(["!disabled"] if self.subplot_link_page else ["disabled"])
            self.subplot_next.state(["!disabled"] if self.subplot_link_page < last_page else ["disabled"])
        else:
            self.subplot_prev.grid_remove()
            self.subplot_next.grid_remove()
        self.subplot_link_note.configure(text=note)
        for index, toggle in enumerate(self.subplot_switches):
            if index >= len(self.subplot_switch_peers):
                toggle.grid_remove()
            else:
                peer = self.subplot_switch_peers[index]
                toggle.draw(peer in selected, f"目标 {peer}")
                toggle.grid()
        return sorted(selected)

    def clear_measurements(self):
        port = self.ports.get(self.source.get())
        if port:
            port.measurement_start = time.monotonic()
            self.subplot_selected = None
            self.refresh_view(force=True)

    def timestamp_page(self):
        page = self.pages.add("timestamps", "时间戳矩阵")
        top = ttk.Frame(page)
        top.pack(fill="x", pady=(0, 8))
        self.source_picker(top)
        self.stamp_note = ttk.Label(top, style="Muted.TLabel")
        self.stamp_note.pack(side="left")
        self.stamp_grid = Grid(page)
        self.stamp_grid.pack(fill="both", expand=True)

    def config_page(self):
        page = self.pages.add("config", "配置查询")
        top = ttk.Frame(page)
        top.pack(fill="x")
        self.source_picker(top)
        ttk.Button(top, text="命令列表", command=lambda: self.send("LIST")).pack(side="left")
        ttk.Button(top, text="清空查询记录", command=self.clear_console).pack(side="right")
        panel = ttk.Frame(page)
        panel.pack(fill="x", pady=(8, 8))
        for index, (name, cmd) in enumerate(QUERIES.items()):
            ttk.Button(panel, text=name, command=lambda value=cmd: self.send(value)).grid(
                row=index // 8, column=index % 8, padx=2, pady=2, sticky="ew")
        panel = ttk.Frame(page)
        panel.pack(fill="x", pady=(0, 8))
        self.mac_fields = {}
        for key, title in (("LOCAL_ID", "新节点 ID"), ("SLOT_US", "新时隙（µs）")):
            ttk.Label(panel, text=title, style="Muted.TLabel").pack(side="left", padx=(0, 4))
            self.mac_fields[key] = tk.StringVar()
            ttk.Entry(panel, width=7, textvariable=self.mac_fields[key]).pack(side="left", padx=(0, 10))
        ttk.Button(panel, text="保存 MAC 配置", command=self.set_mac).pack(side="left", padx=(0, 10))
        self.mac_current = ttk.Label(panel, text="留空保留原值", style="Muted.TLabel")
        self.mac_current.pack(side="left")
        panel = ttk.Frame(page)
        panel.pack(fill="x", pady=(0, 8))
        ttk.Label(panel, text="新 SN（12 位数字）", style="Muted.TLabel").pack(side="left", padx=(0, 4))
        self.sn_input = tk.StringVar()
        ttk.Entry(panel, width=16, textvariable=self.sn_input).pack(side="left", padx=(0, 10))
        ttk.Button(panel, text="保存 SN", command=self.set_sn).pack(side="left", padx=(0, 10))
        self.sn_current = ttk.Label(panel, style="Muted.TLabel")
        self.sn_current.pack(side="left")
        ttk.Label(page, text="数据上报", style="Section.TLabel").pack(anchor="w")
        panel = ttk.Frame(page)
        panel.pack(fill="x", pady=(3, 8))
        self.toggles = {}
        for k, (name, cmd) in enumerate(OUTPUTS.items()):
            card = ttk.Frame(panel)
            card.grid(row=0, column=k, padx=(0, 12), sticky="w")
            ttk.Label(card, text=name, style="Muted.TLabel").pack(anchor="w")
            self.toggles[cmd] = Toggle(card, lambda c=cmd: self.set_output(c))
            self.toggles[cmd].pack(anchor="w")
        diagrams = ttk.Frame(page)
        diagrams.pack(fill="x")
        ttk.Label(diagrams, text="时隙与帧结构", style="Section.TLabel").pack(side="left")
        self.frame_type = ttk.Combobox(diagrams, state="readonly", width=11,
                                       values=tuple(KINDS[kind] for kind in FRAME_LABELS))
        self.frame_type.current(0)
        self.frame_type.pack(side="right")
        self.frame_type.bind("<<ComboboxSelected>>", lambda _: self.draw_diagram())
        self.frame_diagram = tk.Canvas(page, height=67, background=BG, highlightthickness=0)
        self.frame_diagram.pack(fill="x", pady=(2, 0))
        self.frame_signature = None
        self.frame_diagram.bind("<Configure>", lambda _: self.draw_diagram())
        panel = ttk.Frame(page)
        panel.pack(fill="x", pady=(2, 8))
        self.air_diagram = tk.Canvas(panel, height=117, background=BG, highlightthickness=0)
        self.air_diagram.grid(row=0, column=0, sticky="ew")
        air_ybar = ttk.Scrollbar(panel, command=self.air_diagram.yview)
        air_xbar = ttk.Scrollbar(panel, orient="horizontal", command=self.air_diagram.xview)
        air_ybar.grid(row=0, column=1, sticky="ns")
        air_xbar.grid(row=1, column=0, sticky="ew")
        panel.columnconfigure(0, weight=1)
        self.air_diagram.configure(yscrollcommand=air_ybar.set, xscrollcommand=air_xbar.set)
        self.air_signature = None
        self.air_diagram.bind("<Configure>", lambda _: self.draw_air_diagram())
        self.terminal = self.text_area(page)
        self.terminal.tag_configure("command", foreground=HEX_HEADER, background=FIELD,
                                    font=("Consolas", 10, "bold"))
        self.terminal.tag_configure("pending", foreground=MUTED)
        self.terminal.tag_configure("failed", foreground="#9E3621")

    def frame_page(self, kind, title):
        page = self.pages.add(kind, title)
        top = ttk.Frame(page)
        top.pack(fill="x", pady=(0, 8))
        self.source_picker(top)
        note = ttk.Label(top, padding=(10, 0), style="Muted.TLabel")
        note.pack(side="left")
        freeze = tk.BooleanVar()
        ttk.Checkbutton(top, text="暂停帧刷新", variable=freeze,
                        command=self.refresh_view).pack(side="right")
        heading = ttk.Label(page, style="Section.TLabel")
        heading.pack(anchor="w")
        detail = ttk.Label(page, style="Muted.TLabel")
        detail.pack(anchor="w", pady=(3, 8))
        view = FrameView(kind, freeze, note, heading, detail)
        if kind == 0x32:
            view.grid = Grid(page)
            view.grid.pack(fill="both", expand=True)
        else:
            view.chart = tk.Canvas(page, background=BG, highlightthickness=0, height=310)
            view.chart.pack(fill="both", expand=True)
        self.frame_views[kind] = view

    def ota_page(self):
        page = self.pages.add("ota", "OTA升级")
        top = ttk.Frame(page)
        top.pack(fill="x")
        self.source_picker(top)
        self.ota_status = tk.StringVar(value="选择板端串口，然后发送 AT+OTA。")
        self.ota_button = ttk.Button(top, text="发送 AT+OTA", command=self.send_ota)
        self.ota_button.pack(side="left")
        ttk.Label(page, textvariable=self.ota_status, wraplength=580).pack(anchor="w", pady=(8, 16))
        ttk.Label(page, text="电脑蓝牙升级", style="Section.TLabel").pack(anchor="w")
        form = ttk.Frame(page)
        form.pack(fill="x", pady=(6, 8))
        form.columnconfigure(1, weight=1)
        self.dfu_zip = tk.StringVar()
        ttk.Label(form, text="升级包").grid(row=0, column=0, sticky="w", padx=(0, 8), pady=4)
        ttk.Entry(form, textvariable=self.dfu_zip).grid(row=0, column=1, sticky="ew", padx=(0, 6))
        ttk.Button(form, text="浏览", command=lambda: self.choose_upgrade_file(
            self.dfu_zip, (("Nordic DFU ZIP", "*.zip"),))).grid(row=0, column=2, sticky="ew")
        ttk.Label(form, text="DFU 设备").grid(row=1, column=0, sticky="w", pady=4)
        self.dfu_device = ttk.Combobox(form, state="disabled")
        self.dfu_device.grid(row=1, column=1, sticky="ew", padx=(0, 6))
        self.dfu_device.bind("<<ComboboxSelected>>", lambda _: self.dfu_transfer.state(["!disabled"]))
        self.dfu_devices = []
        self.dfu_scan = ttk.Button(form, text="扫描 DFU 设备", command=self.find_dfu_targets)
        self.dfu_scan.grid(row=1, column=2, sticky="ew")
        self.dfu_transfer = ttk.Button(page, text="开始蓝牙升级", command=self.start_ble_dfu, state="disabled")
        self.dfu_transfer.pack(anchor="w")
        self.dfu_progress = ttk.Progressbar(page, mode="determinate", maximum=100)
        self.dfu_progress.pack(fill="x", pady=(8, 4))
        self.dfu_status = tk.StringVar(value="板端进入 DFU 后，扫描并选择目标设备与升级包。")
        ttk.Label(page, textvariable=self.dfu_status, wraplength=580, justify="left"
                  ).pack(anchor="w", pady=(0, 16))
        ttk.Label(page, text="电脑蓝牙连接", style="Section.TLabel").pack(anchor="w")
        self.ble_status = tk.StringVar(value="检查 Windows 当前已连接的 BLE 设备。")
        self.ble_button = ttk.Button(page, text="检查蓝牙连接", command=self.check_bluetooth)
        self.ble_button.pack(anchor="w", pady=(5, 5))
        ttk.Label(page, textvariable=self.ble_status, wraplength=580, justify="left").pack(anchor="w")

    def find_dfu_targets(self):
        self.dfu_devices = []
        self.dfu_device.set("")
        self.dfu_device.configure(state="disabled", values=())
        self.dfu_transfer.state(["disabled"])
        self.dfu_status.set("正在扫描附近的 Nordic Secure DFU 设备…")

        def show(devices, error):
            if error:
                self.dfu_status.set(f"扫描失败：{error}")
            elif not devices:
                self.dfu_status.set("未发现 DFU 广播，请检查板端是否进入 DFU、电脑蓝牙是否开启。")
            else:
                self.dfu_devices = devices
                self.dfu_device.configure(state="readonly",
                                          values=tuple(f"{name} · {address}" for name, address, _ in devices))
                self.dfu_status.set(f"发现 {len(devices)} 台 DFU 设备，请按蓝牙地址选择目标。")

        self.run_upgrade_job(self.dfu_scan, scan_dfu_devices, show)

    def start_ble_dfu(self):
        index = self.dfu_device.current()
        if not 0 <= index < len(self.dfu_devices):
            self.dfu_status.set("请先扫描并选择 DFU 设备。")
            return
        image = Path(self.dfu_zip.get().strip().strip('"'))
        if not image.is_file() or image.suffix.lower() != ".zip":
            self.dfu_status.set("请选择 Nordic DFU 的 .zip 升级包。")
            return
        name, address, device = self.dfu_devices[index]
        if not messagebox.askokcancel("确认蓝牙升级", f"目标：{name} · {address}\n升级包：{image.name}",
                                      parent=self.root):
            return
        self.dfu_scan.state(["disabled"])
        self.dfu_device.configure(state="disabled")
        self.dfu_progress.configure(value=0)
        self.dfu_status.set("正在读取 DFU 包…")

        def update(message, percent):
            self.dfu_status.set(message)
            self.dfu_progress.configure(value=percent)

        def transfer(report):
            init_packet, firmware = read_application_zip(image)
            upload_dfu(device, init_packet, firmware, report)

        def finish(_, error):
            self.dfu_scan.state(["!disabled"])
            if error:
                self.dfu_device.configure(state="readonly")
                self.dfu_status.set(f"升级未确认：{error}")
            else:
                self.dfu_devices = []
                self.dfu_device.set("")
                self.dfu_device.configure(values=())
                self.dfu_transfer.state(["disabled"])

        self.run_upgrade_job(self.dfu_transfer, transfer, finish, progress=update)

    def debugger_page(self):
        page = self.pages.add("debugger", "调试器升级")
        ttk.Label(page, text="J-Link · nRF52840 · SWD", style="Section.TLabel").pack(anchor="w")
        form = ttk.Frame(page)
        form.pack(fill="x", pady=(8, 4))
        form.columnconfigure(1, weight=1)
        self.jlink_path = tk.StringVar(value=find_jlink())
        self.flash_hex = tk.StringVar()
        self.jlink_serial = tk.StringVar()
        for row, (label, variable, patterns) in enumerate((
            ("J-Link Commander", self.jlink_path, (("J-Link Commander", "JLink.exe"),)),
            ("固件镜像", self.flash_hex, (("Intel HEX", "*.hex"),)),
        )):
            ttk.Label(form, text=label).grid(row=row, column=0, sticky="w", padx=(0, 8), pady=4)
            ttk.Entry(form, textvariable=variable).grid(row=row, column=1, sticky="ew", padx=(0, 6))
            ttk.Button(form, text="浏览", command=lambda v=variable, p=patterns: self.choose_upgrade_file(v, p)
                       ).grid(row=row, column=2)
        ttk.Label(form, text="J-Link 序列号").grid(row=2, column=0, sticky="w")
        ttk.Entry(form, textvariable=self.jlink_serial, width=22).grid(row=2, column=1, sticky="w")
        ttk.Label(form, text="仅连接一个调试器时可留空", style="Muted.TLabel").grid(row=3, column=1, sticky="w")
        self.flash_status = tk.StringVar(value="选择要烧录的 HEX 镜像。")
        self.flash_button = ttk.Button(page, text="烧录并验证", command=self.start_flash)
        self.flash_button.pack(anchor="w", pady=(6, 4))
        ttk.Label(page, textvariable=self.flash_status).pack(anchor="w", pady=(0, 5))
        self.flash_log = self.text_area(page)

    @staticmethod
    def choose_upgrade_file(variable, patterns):
        selected = filedialog.askopenfilename(filetypes=patterns)
        if selected:
            variable.set(selected)

    def send_ota(self):
        port = self.ports.get(self.source.get())
        if port is None or port.connection is None:
            self.ota_status.set("请先连接板端串口。")
            return
        if self.ota_pending is not None:
            return
        self.ota_pending = port
        self.ota_button.state(["disabled"])
        self.ota_status.set(f"{port.name} · 已排队发送 AT+OTA，等待板端回复。")
        self.send("OTA", port.name)

    def finish_ota(self, result):
        port = self.ota_pending
        self.ota_pending = None
        self.ota_button.state(["!disabled"])
        details = {
            "ok": "板端已确认。设备将重启，由已烧录的 bootloader 进入蓝牙 DFU。",
            "failed": "板端拒绝进入 OTA，请核对 bootloader。",
            "timeout": "等待 AT+OTA 回复超时，无法确认是否已进入 DFU。",
            "disconnected": "串口已断开，无法确认是否已进入 DFU。",
        }
        self.ota_status.set(f"{port.name} · {details[result]}")

    def check_bluetooth(self):
        self.ble_status.set("正在检查 Windows BLE 连接…")

        def show(devices, error):
            if error:
                self.ble_status.set(f"无法读取 Windows BLE 连接：{error}")
            elif devices:
                self.ble_status.set("Windows 已连接的 BLE 设备\n" + "、".join(devices))
            else:
                self.ble_status.set("Windows 当前未连接 BLE 设备。")

        self.run_upgrade_job(self.ble_button, connected_ble_devices, show)

    def start_flash(self):
        executable = Path(self.jlink_path.get().strip().strip('"'))
        image = Path(self.flash_hex.get().strip().strip('"'))
        serial_number = self.jlink_serial.get().strip()
        if not executable.is_file() or executable.name.lower() != "jlink.exe":
            self.flash_status.set("请选择 SEGGER 安装目录中的 JLink.exe。")
            return
        if not image.is_file() or image.suffix.lower() != ".hex":
            self.flash_status.set("请选择有效的 .hex 镜像文件。")
            return
        if serial_number and not (serial_number.isascii() and serial_number.isdecimal()):
            self.flash_status.set("J-Link 序列号应为数字。")
            return
        if not messagebox.askokcancel("确认烧录", f"将向 nRF52840 写入并验证此镜像：\n{image}\n"
                                                      f"调试器序列号：{serial_number or '自动选择'}",
                                      parent=self.root):
            return
        self.flash_status.set("正在检查 USB J-Link…")
        self.write_flash_log("")

        def update(status, chunk):
            self.flash_status.set(status)
            if chunk:
                self.flash_log.configure(state="normal")
                self.flash_log.insert("end", chunk)
                self.flash_log.see("end")
                self.flash_log.configure(state="disabled")

        def show(result, error):
            if error:
                update("烧录流程未完成。", "\n" + error)
            else:
                verified, log = result
                self.flash_status.set("烧录和验证成功。" if verified else "烧录或验证未确认，请查看输出。")
                self.write_flash_log(log)

        self.run_upgrade_job(
            self.flash_button,
            lambda report: program_hex(executable.resolve(), image.resolve(), serial_number, report),
            show, progress=update)

    def write_flash_log(self, log):
        self.flash_log.configure(state="normal")
        self.flash_log.delete("1.0", "end")
        self.flash_log.insert("end", log)
        self.flash_log.configure(state="disabled")

    def run_upgrade_job(self, button, action, finished, progress=None):
        button.state(["disabled"])
        events = queue.Queue()

        def report(*args):
            events.put(("progress", args))

        def work():
            try:
                result = action(report) if progress else action()
                events.put(("done", (result, "")))
            except Exception as exc:
                events.put(("done", (None, f"{type(exc).__name__}: {exc}")))

        def collect():
            while True:
                try:
                    event, args = events.get_nowait()
                except queue.Empty:
                    self.root.after(100, collect)
                    return
                if event == "done":
                    button.state(["!disabled"])
                    finished(*args)
                    return
                progress(*args)

        threading.Thread(target=work, daemon=True).start()
        self.root.after(100, collect)

    def text_area(self, parent):
        panel = ttk.Frame(parent)
        panel.pack(fill="both", expand=True)
        text = tk.Text(panel, wrap="none", background=PANEL, foreground=INK, relief="flat",
                       padx=9, pady=7, state="disabled", font=("Consolas", 10))
        bar = ttk.Scrollbar(panel, command=text.yview)
        bottom = ttk.Scrollbar(panel, orient="horizontal", command=text.xview)
        text.configure(yscrollcommand=bar.set, xscrollcommand=bottom.set)
        bar.grid(row=0, column=1, sticky="ns")
        bottom.grid(row=1, column=0, sticky="ew")
        text.grid(row=0, column=0, sticky="nsew")
        panel.rowconfigure(0, weight=1)
        panel.columnconfigure(0, weight=1)
        return text

    def refresh_ports(self):
        selected = set(self.selected_ports())
        ports = sorted(list_ports.comports(), key=lambda port: port.device)
        self.port_names = [port.device for port in ports]
        self.port_box.delete(0, "end")
        for i, port in enumerate(ports):
            self.port_box.insert("end", port.device + ("  ✓" if port.device in self.ports else ""))
            if port.device in selected:
                self.port_box.selection_set(i)
        if not self.port_box.curselection():
            for i, port in enumerate(ports):
                if port.vid is not None:
                    self.port_box.selection_set(i)
                    break

    def selected_ports(self):
        return [self.port_names[i] for i in self.port_box.curselection()]

    def connect(self):
        try:
            baud = int(self.baud.get())
            if baud <= 0:
                raise ValueError
        except ValueError:
            self.status.set("请输入正整数波特率")
            return
        existing = []
        for name in self.selected_ports():
            if name not in self.ports:
                self.ports[name] = Port(name, baud, self.events)
            elif self.ports[name].baud != baud:
                existing.append(name)
        if existing:
            self.status.set("请先断开再重新连接以应用新波特率  " + "、".join(existing))
        self.update_sources()

    def disconnect(self):
        for name in self.selected_ports():
            port = self.ports.pop(name, None)
            if port:
                port.shutdown()
        self.update_sources()

    def update_sources(self):
        if self.ota_pending is not None and self.ports.get(self.ota_pending.name) is not self.ota_pending:
            self.finish_ota("disconnected")
        names = sorted(self.ports)
        for picker in self.pickers:
            picker.configure(values=names)
        if self.source.get() not in names:
            self.source.set(names[0] if names else "")
        self.refresh_ports()
        self.refresh_view(force=True)

    def send(self, command, source=None):
        port = self.ports.get(source or self.source.get())
        if not port:
            self.status.set("请先连接一个串口")
            return
        port.requests.put("AT+" + command)

    def clear_console(self):
        self.console[self.source.get()].clear()
        self.render_console()

    def set_mac(self):
        port = self.ports.get(self.source.get())
        if port is None:
            self.status.set("请先连接一个串口")
            return
        if port.mac_write is not None or port.output_pending is not None or port.sn_pending is not None:
            self.status.set("请等待上一次配置写入和回读")
            return
        fields = {}
        for key, minimum, maximum, label in (
            ("LOCAL_ID", 1, 16, "节点 ID"), ("SLOT_US", 2500, 6000, "时隙长度"),
        ):
            text = self.mac_fields[key].get().strip()
            if not text:
                continue
            if not re.fullmatch(r"[0-9]{1,5}", text) or not minimum <= int(text) <= maximum:
                self.status.set(f"{label}请输入 {minimum}–{maximum} 之间的整数")
                return
            fields[key] = str(int(text))
        if not fields:
            self.status.set("请输入至少一项 MAC 参数")
            return
        if "SLOT_US" in fields and not messagebox.askokcancel(
                "保存时隙长度", f"{port.name} 写入后会重启，同一组网的所有节点需要使用相同的时隙长度。"):
            return
        port.mac_write = fields
        if "SLOT_US" in fields:
            command = "MACCFG=" + ",".join(f"{key}={value}" for key, value in fields.items())
        else:
            command = f"DEVICEID={fields['LOCAL_ID']}"
        self.send(command, port.name)

    def set_sn(self):
        port = self.ports.get(self.source.get())
        if port is None or port.connection is None:
            self.status.set("请先连接一个串口")
            return
        if port.mac_write is not None or port.output_pending is not None or port.sn_pending is not None:
            self.status.set("请等待上一次配置写入和回读")
            return
        value = self.sn_input.get().strip()
        if not re.fullmatch(r"[0-9]{12}", value):
            self.status.set("SN 请输入 12 位数字")
            return
        port.sn_pending = value
        self.status.set(f"{port.name} · 正在保存并回读 SN")
        self.send(f"SN={value}", port.name)

    def set_output(self, command):
        source = self.source.get()
        port = self.ports.get(source)
        if not port:
            self.status.set("请先连接一个串口")
            return
        if port.output_pending is not None or port.mac_write is not None or port.sn_pending is not None:
            return
        if command not in port.outputs:
            self.send("STATUS", source)
            self.status.set("正在查询板端开关状态")
            return
        if command == "TASKTIMING" and not messagebox.askokcancel(
                "任务计时", f"{source} 的任务计时状态变化时，固件会重启。"):
            return
        value = not port.outputs[command]
        port.output_pending = (command, value)
        self.send(f"{command}={'ON' if value else 'OFF'}", source)
        self.render_toggles(port)

    def render_toggles(self, port):
        for key, toggle in self.toggles.items():
            pending = port.output_pending if port else None
            value = "确认中" if pending and key == pending[0] else port.outputs.get(key) if port else None
            toggle.draw(value)

    def poll(self):
        for _ in range(450):
            try:
                port, event, value = self.events.get_nowait()
            except queue.Empty:
                break
            if self.ports.get(port.name) is not port:
                continue
            if event == "error":
                if port.exchange:
                    port.exchange.result = "disconnected"
                self.ports.pop(port.name)
                self.status.set(f"{port.name} · {value}")
                self.update_sources()
            elif event == "open":
                self.status.set(f"{port.name} 已连接 · {port.baud} baud")
                self.send("STATUS", port.name)
                self.send("MACCFG?", port.name)
            elif event == "command":
                port.command_number += 1
                port.exchange = Reply(port.command_number, value)
                self.console[port.name].append(port.exchange)
            elif event == "complete":
                self.complete(port, value)
            else:
                stamp, frames, errors = value
                port.last_seen = stamp
                port.errors = errors
                for frame in frames:
                    if isinstance(frame, str):
                        self.receive_reply(port, frame)
                        continue
                    port.latest[frame.kind] = frame
                    port.counts[frame.kind] += 1
                    port.arrivals[frame.kind].append(stamp)
                    if frame.kind in port.history:
                        port.history[frame.kind].append((stamp, frame))
                    if frame.node:
                        port.node = frame.node
                    if frame.kind == 0x32:
                        port.observation.update(frame, stamp)
        self.root.after(45, self.poll)

    def receive_reply(self, port, line):
        if port.exchange:
            field = line.partition(" = ")[0]
            command = line[3:] if line.startswith("AT+") else ""
            if field not in RETIRED_FIELDS and command not in RETIRED_FIELDS:
                port.exchange.lines.append(readable_reply(line))
        if line.startswith("+MACCFG:"):
            port.mac_config = dict(item.strip().split("=", 1)
                                   for item in line.partition(":")[2].split(",") if "=" in item)
            local_id = port.mac_config.get("LOCAL_ID", "")
            if local_id.isascii() and local_id.isdecimal():
                port.node = int(local_id)
        key, _, value = line.partition(" = ")
        if key == "DEVICEID" and value.isascii() and value.isdecimal():
            port.node = int(value)
        if key == "SN":
            port.sn = value
        if key in OUTPUTS.values() and value in ("ON", "OFF"):
            port.outputs[key] = value == "ON"

    def complete(self, port, result):
        exchange = port.exchange
        port.exchange = None
        if exchange is None:
            return
        exchange.result = result
        if exchange.command == "AT+OTA" and port is self.ota_pending:
            self.finish_ota(result)
        if port.sn_pending is not None:
            if exchange.command == f"AT+SN={port.sn_pending}":
                if result == "ok":
                    port.sn_readback = True
                    self.send("SN", port.name)
                else:
                    port.sn_pending = None
                    reason = "写入超时" if result == "timeout" else "板端拒绝写入，请确认固件支持保存 SN"
                    self.status.set(f"{port.name} · {reason}")
            elif port.sn_readback and exchange.command == "AT+SN":
                verified = result == "ok" and f"SN = {port.sn_pending}" in exchange.lines
                port.sn_pending = None
                port.sn_readback = False
                reason = "SN 已保存并回读确认" if verified else "SN 回读未确认"
                self.status.set(f"{port.name} · {reason}")
        if port.mac_write is not None:
            if exchange.command.startswith(MAC_WRITE_PREFIXES):
                if result == "ok":
                    port.mac_readback = True
                    self.send("MACCFG?", port.name)
                else:
                    unsupported_slot = "SLOT_US" in port.mac_write and "ERROR:UNSUPPORTED" in exchange.lines
                    port.mac_write = None
                    reason = ("当前固件不支持写入时隙长度，请更新固件"
                              if unsupported_slot else "MAC 配置未确认，请检查回复")
                    self.status.set(f"{port.name} · {reason}")
            elif port.mac_readback and exchange.command == "AT+MACCFG?":
                verified = result == "ok" and all(port.mac_config.get(key) == value
                                                  for key, value in port.mac_write.items())
                port.mac_write = None
                port.mac_readback = False
                self.status.set(f"{port.name} · " + ("已回读 MAC 配置" if verified else "MAC 配置回读不符"))
        if port.output_pending is None:
            return
        key, expected = port.output_pending
        if exchange.command.startswith(f"AT+{key}="):
            if result == "ok":
                port.output_readback = True
                port.outputs.pop(key, None)
                self.send("STATUS", port.name)
            else:
                port.output_pending = None
                self.status.set(f"{port.name} · {key} 设置{'超时' if result == 'timeout' else '失败'}")
        elif port.output_readback and exchange.command == "AT+STATUS":
            port.output_pending = None
            port.output_readback = False
            if result == "ok" and port.outputs.get(key) is expected:
                self.status.set(f"{port.name} · {key} 已确认{'开启' if expected else '关闭'}")
            else:
                self.status.set(f"{port.name} · 未能核实 {key} 的新状态")

    def render(self):
        self.refresh_view()
        self.root.after(100, self.render)

    def refresh_view(self, force=False):
        now = time.monotonic()
        self.port_info.configure(text="\n".join(
            f"{name}  ·  ID {getattr(port, 'node', '—')}\n{port.baud} baud"
            for name, port in sorted(self.ports.items())))
        chosen = self.ports.get(self.source.get())
        totals = chosen.counts if chosen else {}
        errors = getattr(chosen, "errors", {}) if chosen else {}
        self.health.configure(text="\n".join(f"{KINDS[k]}  {totals.get(k, 0)}" for k in KINDS)
                              + "\n\n解析错误  " + str(sum(errors.values())))
        selected = self.pages.current
        if selected == "measurements" and (force or now >= self.matrix_redraw_at):
            self.matrix_redraw_at = now + 0.20
            self.render_matrices(now)
        elif selected == "measurement_trends" and (force or now >= self.trend_redraw_at):
            self.trend_redraw_at = now + 0.20
            self.render_measurements(chosen, now)
        elif selected == "timestamps":
            self.render_timestamps(chosen)
        elif selected == "config":
            config = chosen.mac_config if chosen else {}
            self.mac_current.configure(text=f"当前 ID {config.get('LOCAL_ID', '—')} · {config.get('SLOT_US', '—')} µs"
                                       if config else "留空保留原值")
            sn = chosen.sn if chosen else ""
            self.sn_current.configure(text=f"当前 SN {sn or '—'}")
            self.render_toggles(chosen)
            self.render_console()
            self.draw_diagram()
            self.draw_air_diagram()
        elif selected in self.frame_views:
            self.render_frame(self.frame_views[selected], chosen, now)

    def render_matrices(self, now):
        rows, conflicts = {}, set()
        seconds = int(self.seconds.get())
        nodes = {port.node for port in self.ports.values() if getattr(port, "node", 0) > 0}
        for port in self.ports.values():
            obs = port.observation
            history = obs.window(now, seconds)
            if not history or getattr(port, "node", 0) != obs.node:
                continue
            if obs.node in rows:
                conflicts.add(obs.node)
            rows[obs.node] = history
        for node in conflicts:
            rows.pop(node)
        ranges, angles = {}, {}
        for observer, history in rows.items():
            samples = defaultdict(lambda: ([], []))
            for pairs in history:
                for target, distance, angle in pairs:
                    nodes.add(target)
                    if distance is not None:
                        samples[target][0].append(distance)
                    if angle is not None:
                        samples[target][1].append(angle)
            for target, (distance, angle) in samples.items():
                for values, cells, circular in [(distance, ranges, False), (angle, angles, True)]:
                    summary = summarize(values, len(history), circular)
                    if summary:
                        value, deviation, rate = summary
                        color = SUCCESS_CELL if rate >= 95 else LOW_COVERAGE if rate < 50 else FIELD
                        digits = 1 if circular else 2
                        cells[observer, target] = (f"{value:.{digits}f}",
                                                   f"±{deviation:.{digits}f} · {rate:.0f}%", color)
        self.range_grid.draw(sorted(nodes), ranges, "等待 UWB 测量帧")
        self.angle_grid.draw(sorted(nodes), angles, "等待 UWB 测量帧")
        observed = "、".join(str(id_) for id_ in sorted(rows)) or "—"
        note = "有数据的观测行  " + observed
        if conflicts:
            note += "    重复 ID，已隐藏相应行  " + "、".join(map(str, sorted(conflicts)))
        self.matrix_note.configure(text=note)

    def render_measurements(self, port, now):
        seconds = int(self.trend_seconds.get())
        start = now - seconds
        node = getattr(port, "node", 0)
        links = defaultdict(lambda: ([], []))
        if port and node and node == port.observation.node:
            cutoff = max(start, port.measurement_start)
            for index, (stamp, pairs) in enumerate(port.observation.frames):
                if stamp < cutoff:
                    continue
                for peer, distance, angle in pairs:
                    if peer == node or (distance is None and angle is None):
                        continue
                    for points, value in zip(links[peer], (distance, angle)):
                        if value is not None:
                            points.append((index, stamp, value))

        self.trend_note.configure(text=f"本机 ID {node} · {len(links)} 条链路" if node
                                  else "选择已开启 UWB 测量上报的串口")
        rows = {}
        series = [{}, {}]
        styles, angle_centers = {}, {}
        for peer, measurements in sorted(links.items()):
            slot = port.link_styles.setdefault((node, peer), len(port.link_styles))
            color = LINK_COLORS[slot % len(LINK_COLORS)]
            dash = ((), (6, 3), (2, 3), (7, 3, 2, 3))[slot // len(LINK_COLORS) % 4]
            styles[peer] = color, dash
            stats = []
            for index, points in enumerate(measurements):
                if points:
                    series[index][peer] = points
                summary = measurement_summary([value for _, _, value in points], circular=index == 1)
                stats.extend("—" if value is None else f"{value:.{2 - index}f}" for value in summary)
                if index == 1:
                    angle_centers[peer] = summary[1]
            rows[str(peer)] = (f"{node} → {peer}", *stats)
            self.trend_stats.tag_configure(str(peer), foreground=color)
        for key in self.trend_stats.get_children():
            if key not in rows:
                self.trend_stats.delete(key)
        for index, (key, row) in enumerate(rows.items()):
            if self.trend_stats.exists(key):
                self.trend_stats.item(key, values=row)
                self.trend_stats.move(key, "", index)
            else:
                self.trend_stats.insert("", index, iid=key, values=row, tags=(key,))
        if self.trend_mode.get() == "subplots":
            shown = self.update_link_switches(port, node, sorted(links))
            for index, (heading, canvases) in enumerate(self.subplot_rows):
                visible = index < max(1, len(shown))
                self.subplot_plots.rowconfigure(2 + 2 * index, weight=int(visible))
                if not visible:
                    heading.grid_remove()
                    for canvas in canvases:
                        canvas.grid_remove()
                    continue
                peer = shown[index] if shown else None
                empty_note = "请开启要查看的链路" if links else "等待链路测量"
                heading.configure(text=f"{node} → {peer}" if peer else empty_note,
                                  foreground=styles[peer][0] if peer else MUTED)
                heading.grid()
                for metric, canvas in enumerate(canvases):
                    canvas.grid()
                    points = {peer: series[metric][peer]} if peer in series[metric] else {}
                    self.draw_measurement_trend(canvas, points, styles, start, seconds, angular=metric == 1,
                                                subplot=True, angle_center=angle_centers.get(peer))
        else:
            for index, canvas in enumerate(self.trend_canvases):
                self.draw_measurement_trend(canvas, series[index], styles, start, seconds, angular=index == 1)

    def draw_measurement_trend(self, canvas, series, styles, start, seconds, angular,
                               subplot=False, angle_center=None):
        canvas.delete("all")
        left, right = 63, canvas.winfo_width() - 18
        top, bottom = 10, canvas.winfo_height() - 25
        if right <= left or bottom <= top:
            return
        centered = angular and subplot and angle_center is not None
        if centered:
            series = {peer: [(i, stamp, (value - angle_center + 180) % 360 - 180)
                             for i, stamp, value in points] for peer, points in series.items()}
        if angular and (not subplot or not series):
            low, high = -180, 180
        elif series:
            values = [point[2] for points in series.values() for point in points]
            low, high = min(values), max(values)
            if subplot and self.trend_detail.get() and len(values) >= 10:
                cutoffs = statistics.quantiles(values, n=20, method="inclusive")
                low, high = cutoffs[0], cutoffs[-1]
            padding = max((1 if angular else 0.01) if subplot else 0.03, 0.08 * (high - low))
            low, high = low - padding, high + padding
            if angular:
                low, high = max(-180, low), min(180, high)
            else:
                low = max(0, low)
        else:
            low, high = 0, 1
        divisions = 2 if subplot and bottom - top < 80 else 4
        for tick in range(divisions + 1):
            fraction = tick / divisions
            x, y = left + (right - left) * fraction, bottom - (bottom - top) * fraction
            canvas.create_line(left, y, right, y, fill=LINE if tick == 0 else FIELD)
            canvas.create_line(x, top, x, bottom, fill=LINE if tick == 0 else FIELD)
            value = low + (high - low) * fraction
            if centered:
                value = (value + angle_center + 180) % 360 - 180
            digits = (1 if angular else 3) if subplot else (0 if angular else 2)
            canvas.create_text(left - 7, y, text=f"{value:.{digits}f}",
                               anchor="e", fill=MUTED, font=(FONT, 9))
            canvas.create_text(x, bottom + 11, text=f"{seconds * (fraction - 1):g} s",
                               fill=MUTED, font=(FONT, 9))
        if not series:
            canvas.create_text((left + right) / 2, (top + bottom) / 2,
                               text="等待有效测量值", fill=MUTED)
            return
        for peer, points in series.items():
            color, dash = styles[peer]
            segment = []
            previous_index, previous_value = -1, 0
            for index, stamp, value in points:
                x = left + (right - left) * (stamp - start) / seconds
                if value < low or value > high:
                    self.draw_measurement_segment(canvas, segment, color, dash)
                    segment = []
                    previous_index = -1
                    edge, direction = (top, 1) if value > high else (bottom, -1)
                    canvas.create_polygon(x, edge, x - 4, edge + 6 * direction,
                                          x + 4, edge + 6 * direction, fill=color, tags="clipped")
                    continue
                if index != previous_index + 1 or (angular and abs(value - previous_value) > 180):
                    self.draw_measurement_segment(canvas, segment, color, dash)
                    segment = []
                y = bottom - (bottom - top) * (value - low) / (high - low)
                segment.extend((x, y))
                previous_index, previous_value = index, value
            self.draw_measurement_segment(canvas, segment, color, dash)

    @staticmethod
    def draw_measurement_segment(canvas, segment, color, dash):
        if len(segment) == 2:
            x, y = segment
            canvas.create_oval(x - 2, y - 2, x + 2, y + 2, fill=color, outline="")
        elif segment:
            if all(x == segment[0] for x in segment[::2]) and all(y == segment[1] for y in segment[1::2]):
                x, y = segment[-2:]
                canvas.create_oval(x - 2, y - 2, x + 2, y + 2, fill=color, outline="")
            else:
                canvas.create_line(*segment, fill=color, width=2, dash=dash)

    def render_timestamps(self, port):
        frame = port.latest.get(0x3C) if port else None
        if not frame:
            self.stamp_note.configure(text="选择已开启 时间戳矩阵的节点")
            self.stamp_grid.draw([], {}, "等待 0x3C 时间戳帧")
            return
        nodes = range(1, len(frame.stamps) + 1)
        cells = {(i, j): (str(value), "", STAMP_TX if i == j else SUCCESS_CELL)
                 for i, row in enumerate(frame.stamps, 1) for j, value in enumerate(row, 1) if value}
        self.stamp_note.configure(text=f"观测节点 {frame.node} · 序号 {frame.seq} · 行 RX / 列 TX · 对角线 TX")
        self.stamp_grid.draw(nodes, cells, "", width=134)

    def render_console(self):
        source = self.source.get()
        blocks = tuple((reply.number, reply.clock, reply.command, tuple(reply.lines), reply.result)
                       for reply in self.console[source])
        if (source, blocks) == self.console_version:
            return
        self.console_version = (source, blocks)
        self.terminal.configure(state="normal")
        self.terminal.delete("1.0", "end")
        if not blocks:
            self.terminal.insert("end", "点击上方按钮查询。" if source else "连接串口后可查询节点配置。")
        for number, clock, command, lines, result in blocks:
            self.terminal.insert("end", f"  #{number:02d}   {clock}   {command}  ", "command")
            note = {"pending": "等待回复", "timeout": "超时", "disconnected": "连接中断"}.get(result)
            if command == "AT+LIST":
                if note:
                    self.terminal.insert("end", note, "pending" if result == "pending" else "failed")
                self.terminal.insert("end", "\n")
                for line in lines:
                    if line != "CMD LIST:":
                        self.terminal.insert("end", f"    {describe_command(line)}\n")
                continue
            if lines:
                self.terminal.insert("end", "  |  " + ", ".join(lines))
            if note:
                self.terminal.insert("end", ("  |  " if lines else "") + note,
                                     "pending" if result == "pending" else "failed")
            self.terminal.insert("end", "\n")
        self.terminal.see("end")
        self.terminal.configure(state="disabled")

    def render_frame(self, view, port, now):
        kind = view.kind
        source = self.source.get()
        frame = port.latest.get(kind) if port else None
        if source == view.source and view.freeze.get():
            return
        changed = source != view.source or frame is not view.frame
        view.source, view.frame = source, frame
        arrivals = [t for t in port.arrivals[kind] if now - t <= 3] if port else []
        if frame:
            rate = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if (
                len(arrivals) > 1 and arrivals[-1] - arrivals[0] >= 0.5
            ) else None
            speed = f" · 接收 {rate:.1f} Hz" if rate else ""
            view.note.configure(text=f"0x{kind:02X} · {len(frame.raw)} B · 序号 {frame.seq}{speed}")
        else:
            view.note.configure(text="等待当前类型的数据帧")

        if kind == 0x32:
            self.render_connectivity(view, now)
            return
        canvas = view.chart
        size = canvas.winfo_width(), canvas.winfo_height()
        if size == view.chart_size and not changed and kind != 0x37:
            return
        view.chart_size = size
        canvas.delete("all")
        history = port.history[kind] if port else ()
        if kind == 0x39:
            self.render_timing(view, history)
        elif kind == 0x38:
            self.render_diagnostic(view, history)
        else:
            self.render_imu(view, history, now)

    def draw_diagram(self):
        canvas = self.frame_diagram
        kind = tuple(FRAME_LABELS)[self.frame_type.current()]
        port = self.ports.get(self.source.get())
        frame = port.latest.get(kind) if port else None
        size = len(frame.raw) if frame else 0
        width = max(530, canvas.winfo_width())
        signature = width, kind, size
        if signature == self.frame_signature:
            return
        self.frame_signature = signature
        canvas.delete("all")
        parts = [
            ("帧头", "EB 90 · 2 B", STAMP_TX, 1.20),
            ("长度", f"{size - 4} · 2 B" if size else "小端 · 2 B", STAMP_TX, 1.10),
            ("有效载荷", f"{size - 8:,} B" if size else FRAME_TEMPLATES[kind], SUCCESS_CELL, 3.00),
            ("类型", f"0x{kind:02X} · 1 B", LOW_COVERAGE, 1.00),
            ("状态", "1 B", LOW_COVERAGE, 0.95),
            ("序号", "1 B", LOW_COVERAGE, 0.95),
            ("校验", "1 B", LOW_COVERAGE, 0.95),
        ]
        scale = (width - 6 * 4) / sum(p[-1] for p in parts)
        left = 0
        for label, detail, color, ratio in parts:
            right = left + scale * ratio
            center = (left + right) / 2
            canvas.create_rectangle(left + 1, 3, right - 1, 46, fill=color, outline=LINE)
            canvas.create_text(center, 15, text=label, font=(FONT, 10, "bold"), fill=INK)
            canvas.create_text(center, 34, text=detail, font=(FONT, 8), fill=MUTED)
            left = right + 4
        canvas.create_text(1, 57, anchor="w", fill=MUTED, font=(FONT, 9),
                           text="串口协议结构示意 · 长度字段包含帧尾")

    def draw_air_diagram(self):
        canvas = self.air_diagram
        port = self.ports.get(self.source.get())
        config = port.mac_config if port else {}
        width = max(520, canvas.winfo_width())
        signature = width, tuple(config.items())
        if signature == self.air_signature:
            return
        self.air_signature = signature
        canvas.delete("all")
        try:
            groups, frames, subframes, slots = (
                int(config[key]) for key in ("GRP_CNT", "FR_PER_GRP", "SF_PER_FR", "SLOTS_PER_SF")
            )
            slot_us = int(config["SLOT_US"])
            local_group, local_id = int(config["LOCAL_GRP"]), int(config["LOCAL_ID"])
            if min(groups, frames, subframes, slots, slot_us) < 1 or slots > 32:
                raise ValueError
        except (KeyError, ValueError):
            canvas.create_text(4, 25, anchor="w", text="等待板端 MAC 配置回读。", font=(FONT, 9), fill=MUTED)
            canvas.configure(height=60, scrollregion=(0, 0, width, 60))
            return
        row_count = min(groups * frames * subframes, 256)
        left_margin, slot_start, row_height = 10, 98, 42
        cell = max(46, (width - slot_start - 8) / slots)
        extent = int(slot_start + slots * cell + 8)
        legend = f"每子帧 {slots * slot_us / 1000:g} ms · 浅黄色为本机发射时隙"
        if row_count < groups * frames * subframes:
            legend += f" · 显示前 {row_count} 个子帧"
        canvas.create_text(left_margin, 11, anchor="w", text=legend, fill=MUTED, font=(FONT, 9))
        top = 25
        for row in range(row_count):
            group, remainder = divmod(row, frames * subframes)
            frame, subframe = divmod(remainder, subframes)
            if remainder == 0:
                if row:
                    top += 8
                canvas.create_rectangle(0, top, extent, top + 23, fill=FIELD, outline="")
                canvas.create_text(left_margin, top + 11, anchor="w", text=f"簇 {group + 1}",
                                   fill=INK, font=(FONT, 10, "bold"))
                top += 26
            if subframe == 0:
                canvas.create_text(left_margin, top + 10, anchor="w", text=f"帧 {frame + 1}",
                                   fill=INK, font=(FONT, 9, "bold"))
                top += 23
            canvas.create_text(left_margin, top + row_height / 2, anchor="w",
                               text=f"子帧 {subframe + 1}", fill=INK, font=(FONT, 9))
            for slot in range(slots):
                own = (group + 1 == local_group and slot + 1 == local_id and config.get("ROLE") == "ANCHOR")
                left = slot_start + slot * cell
                center = left + cell / 2
                canvas.create_rectangle(left + 1, top, left + cell - 2, top + row_height - 3,
                                        fill=LOW_COVERAGE if own else STAMP_TX,
                                        outline="#AB7A2B" if own else LINE,
                                        tags=("air_tx" if own else "air_slot",))
                canvas.create_text(center, top + 12, text=str(slot + 1),
                                   fill=INK, font=(FONT, 10, "bold" if own else "normal"))
                canvas.create_text(center, top + 28, text=f"{slot_us} µs",
                                   fill=MUTED, font=(FONT, 8))
            top += row_height
        canvas.configure(height=min(145, top + 5), scrollregion=(0, 0, extent, top + 5))

    def render_connectivity(self, view, now):
        view.title.configure(text="网络连通性")
        view.detail.configure(text="行是观测节点 · 列是目标节点 · 取各串口最新 UWB 帧（超 1 秒视为过期）")
        nodes, rows = set(), {}
        duplicates = set()
        for port in self.ports.values():
            node = getattr(port, "node", 0)
            if node:
                nodes.add(node)
            frame = port.latest.get(0x32)
            if frame and frame.node == node:
                nodes.update(peer for peer, _, _ in frame.pairs)
                if node in rows:
                    duplicates.add(node)
                rows[node] = (frame, now - port.arrivals[0x32][-1] > 1)
        cells = {}
        for observer, (frame, stale) in rows.items():
            observed = {peer for peer, _, _ in frame.pairs}
            for target in nodes - {observer}:
                if observer in duplicates:
                    label, color = "ID 冲突", LOW_COVERAGE
                elif stale:
                    label, color = "数据过期", FIELD
                elif target in observed:
                    label, color = "已观测", SUCCESS_CELL
                else:
                    label, color = "未出现", LOW_COVERAGE
                cells[observer, target] = (label, "", color)
        for observer in nodes - rows.keys():
            for target in nodes - {observer}:
                cells[observer, target] = ("无观测", "", PANEL)
        view.grid.draw(sorted(nodes), cells, "等待 UWB 测量帧", width=89)

    def render_timing(self, view, history):
        view.title.configure(text="各任务单次平均耗时")
        stats = timing_summary(history[-2][1].words, history[-1][1].words) if len(history) == 2 else None
        if stats is None:
            view.detail.configure(text="等候两帧同一次启动的任务计时快照（v2–v4）。")
            return
        seconds, rows, idle = stats
        view.detail.configure(text=f"快照间隔 {seconds:.2f} 秒 · " +
                                   (f"空闲 CPU {idle:.1f}% · " if idle is not None else "") +
                                   "条形长度为相邻两帧周期差 ÷ 调用次数差")
        self.draw_bars(view.chart, [(name, mean, f"{mean:.1f} µs · {calls} 次")
                        for name, mean, calls in rows], "此区间内没有任务调用")

    def render_diagnostic(self, view, history):
        view.title.configure(text="组网诊断事件")
        stats = diagnostic_summary(history[-2][1].words, history[-1][1].words) if len(history) == 2 else None
        if stats is None:
            view.detail.configure(text="等候两帧同一次启动的诊断快照。")
            return
        seconds, rows = stats
        view.detail.configure(text=f"最近 {seconds:.2f} 秒 · 各计数器相邻快照的增量")
        self.draw_bars(view.chart, [(name, count, f"{count} 次") for name, count in rows], "暂无诊断事件")

    def draw_bars(self, canvas, rows, empty):
        if not rows:
            canvas.create_text(6, 26, anchor="w", text=empty, fill=MUTED, font=(FONT, 10))
            return
        maximum = max(max(value for _, value, _ in rows), 1)
        start, width = 127, max(140, canvas.winfo_width() - 303)
        for index, (name, value, text) in enumerate(rows):
            y = 18 + index * 37
            canvas.create_text(6, y + 10, anchor="w", text=name, fill=INK, font=(FONT, 10))
            canvas.create_rectangle(start, y, start + width, y + 20, fill=FIELD, outline="")
            if value:
                canvas.create_rectangle(start, y, start + width * value / maximum, y + 20,
                                        fill=TEAL, outline="")
            canvas.create_text(start + width + 12, y + 10, anchor="w", text=text, fill=INK, font=(FONT, 9))

    def render_imu(self, view, history, now):
        view.title.configure(text="IMU 三轴趋势")
        view.detail.configure(text="最近 3 秒 · 原始计数单位 · 横轴为主机接收时间")
        samples = [(stamp, frame.imu) for stamp, frame in history if now - stamp <= 3]
        canvas = view.chart
        if len(samples) < 2:
            canvas.create_text(6, 26, anchor="w", text="等待 IMU 数据", fill=MUTED, font=(FONT, 10))
            return
        width = max(320, canvas.winfo_width())
        height = max(105, (canvas.winfo_height() - 38) / 2)
        colors = ("#2663A8", TEAL, "#AB531D")
        for chart, label in enumerate(("陀螺仪", "加速度")):
            top = 12 + chart * (height + 23)
            canvas.create_text(4, top, anchor="w", text=label, fill=INK, font=(FONT, 9, "bold"))
            bottom = top + height
            canvas.create_rectangle(4, top + 13, width - 12, bottom, fill=PANEL, outline=LINE)
            axes = range(chart * 3, chart * 3 + 3)
            values = [axes_data[axis] for _, axes_data in samples for axis in axes]
            low, high = min(values), max(values)
            if high == low:
                high += 1
            for axis, color, key in zip(axes, colors, "XYZ"):
                canvas.create_text(width - 110 + 32 * (axis % 3), top, text=key, fill=color,
                                   font=(FONT, 9, "bold"))
                points = [(4 + (width - 16) * (stamp - now + 3) / 3,
                           bottom - (bottom - top - 13) * (axes_data[axis] - low) / (high - low))
                          for stamp, axes_data in samples]
                canvas.create_line(*[point for xy in points for point in xy], fill=color, width=1.5)

    def close(self):
        for port in self.ports.values():
            port.shutdown()
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
