"""Local KSP launch window calculator. Start with python planner.pyw."""

import csv
import json
import threading
import queue
import tkinter as tk
from tkinter import ttk, filedialog
from launch import Planner, ROOT, load_bodies
import numpy as np


def stamp(s):
    return f"{s:.2f}"


def elapsed(t):
    seconds = round(t)
    days, seconds = divmod(seconds, 21600)
    hours, seconds = divmod(seconds, 3600)
    return f"{days}天 {hours:02}:{seconds // 60:02}:{seconds % 60:02}"


def calculate(c):
    p = Planner(c)
    with np.errstate(all="ignore"):
        rows = [r for via in (False, True) for r in p.solve(via)]
    return p, sorted(rows, key=lambda x: x["total"])


class Tool:
    def __init__(self, win):
        self.win = win
        win.title("青岚   /   发射与引力弹射窗口")
        win.geometry("1100x740")
        win.minsize(980, 665)
        self.results = queue.Queue()
        self.running = False
        self.rows = []
        self.p = None
        self.entries = {}
        self.choice = None
        bg = "#101e2a"
        fg = "#dff5fa"
        accent = "#5ce0cb"
        win.configure(bg=bg)
        win.option_add("*Font", "{Microsoft YaHei UI} 10")
        st = ttk.Style(win)
        st.theme_use("clam")
        st.configure(".", background=bg, foreground=fg, font=("Microsoft YaHei UI", 10))
        st.configure("TButton", background="#27536a", padding=5, borderwidth=0)
        st.map("TButton", background=[("active", "#276480")])
        st.configure(
            "Treeview", background="#162a38", fieldbackground="#162a38", rowheight=28
        )
        st.configure(
            "Treeview.Heading", background="#224253", font=("Microsoft YaHei UI", 10)
        )
        st.map("Treeview", background=[("selected", "#167469")])
        st.configure("TEntry", foreground="#101e2a")
        st.configure("TCombobox", foreground="#101e2a")
        st.map(
            "TCombobox",
            foreground=[("readonly", "#101e2a")],
            fieldbackground=[("readonly", "#ecf4fa")],
        )
        st.configure(
            "Title.TLabel", font=("Microsoft YaHei UI", 15, "bold"), foreground=accent
        )
        st.configure("Accent.TLabel", foreground=accent)
        outer = ttk.Frame(win, padding=16)
        outer.pack(fill="both", expand=True)
        left = ttk.Frame(outer)
        left.pack(side="left", fill="y", padx=(0, 18))
        ttk.Label(left, text="发射条件", style="Title.TLabel").pack(
            anchor="w", pady=(0, 8)
        )
        right = ttk.Frame(outer)
        right.pack(side="right", expand=True, fill="both")
        self.base = json.loads((ROOT / "ksc.json").read_text(encoding="utf-8-sig"))
        _, ut, _, _, lat, lon = load_bodies()
        self.base.update(start_ut=round(ut + 1), latitude_deg=lat, longitude_deg=lon)
        for key, name in [
            ("target", "目的地"),
            ("start_ut", "最早发射 UT（秒）"),
            ("launch_days", "搜索时长（坎星日）"),
            ("latitude_deg", "纬度（北正，°）"),
            ("longitude_deg", "经度（东正，°）"),
            ("ascent_s", "上升到圆轨道（秒）"),
            ("ascent_arc_deg", "上升惯性转角（°）"),
            ("inertial_heading_deg", "惯性方位角（东为 90°）"),
            ("parking_km", "停泊高度（km）"),
            ("setup_s", "最短滑行（秒）"),
            ("max_coast_s", "最长滑行（秒）"),
            ("min_flyby_km", "坎月最低飞掠（km）"),
            ("capture_km", "目标圆轨高度（km）"),
        ]:
            line = ttk.Frame(left)
            line.pack(fill="x", pady=3)
            ttk.Label(line, text=name).pack(side="left")
            var = tk.StringVar(value=str(self.base[key]))
            self.entries[key] = var
            box = (
                ttk.Combobox(
                    line,
                    textvariable=var,
                    values=["Duna", "Eve", "Dres", "Jool", "Moho", "Eeloo"],
                    width=12,
                    state="readonly",
                )
                if key == "target"
                else ttk.Entry(line, textvariable=var, width=14)
            )
            box.pack(side="right", padx=(8, 0))
            var.trace_add("write", self.invalidate)
        ttk.Button(left, text="联合搜索", command=self.search).pack(
            fill="x", pady=(10, 5)
        )
        ttk.Button(left, text="导出本次结果 CSV", command=self.export).pack(fill="x")
        ttk.Label(
            left,
            wraplength=285,
            text="默认上升参数为示例。滑行从入轨算起。预算包含离轨和圆化，不含地面上升及额外修正。",
        ).pack(anchor="w", pady=12)
        ttk.Label(
            right, text="坎星出发   /   直飞与坎月弹射", style="Title.TLabel"
        ).pack(anchor="w")
        self.msg = ttk.Label(
            right, text="加载示例中…", style="Accent.TLabel", wraplength=650
        )
        self.msg.pack(anchor="w", pady=6)
        bar = ttk.Frame(right)
        bar.pack(fill="x", pady=4)
        self.filter = tk.StringVar(value="全部")
        self.order = tk.StringVar(value="最省燃料")
        for var, items in [
            (self.filter, ["全部", "直飞", "坎月弹射"]),
            (self.order, ["最省燃料", "最早起飞", "最早抵达"]),
        ]:
            cb = ttk.Combobox(
                bar, textvariable=var, values=items, width=13, state="readonly"
            )
            cb.pack(side="left", padx=(0, 8))
            cb.bind("<<ComboboxSelected>>", self.show)
        tbl = ttk.Frame(right)
        tbl.pack(fill="both", expand=True, pady=6)
        self.grid = ttk.Treeview(
            tbl, columns=list("abcdef"), show="headings", height=7, selectmode="browse"
        )
        for col, title, w in zip(
            "abcdef",
            ["路线", "发射 UT", "完整圈", "离轨 Δv", "捕获 Δv", "合计 m/s"],
            [80, 145, 65, 86, 83, 95],
        ):
            self.grid.heading(col, text=title)
            self.grid.column(col, width=w, anchor="center")
        scroll = ttk.Scrollbar(tbl, command=self.grid.yview)
        scroll.pack(side="right", fill="y")
        self.grid.configure(yscrollcommand=scroll.set)
        self.grid.pack(fill="both", expand=True)
        self.grid.bind("<<TreeviewSelect>>", self.select)
        self.desc = ttk.Label(right, justify="left", text="", wraplength=630)
        self.desc.pack(anchor="w", pady=6)
        line = ttk.Frame(right)
        line.pack(fill="x", pady=5)
        ttk.Label(line, text="起飞推迟（秒，可为负）").pack(side="left")
        self.late = tk.StringVar(value="120")
        ttk.Entry(line, textvariable=self.late, width=9).pack(side="left", padx=8)
        ttk.Button(line, text="保持抵达时间，重新瞄准", command=self.retime).pack(
            side="left"
        )
        self.output = ttk.Label(
            right, foreground="#ffd192", wraplength=640, justify="left"
        )
        self.output.pack(anchor="w")
        ttk.Label(
            right,
            text="分段轨道计算预览  ·  不向游戏写入节点  ·  入轨后须用实测状态复算",
            style="Accent.TLabel",
        ).pack(anchor="w", pady=(8, 0))
        self.search()

    def invalidate(self, *_):
        self.choice = None
        self.rows = []
        self.grid.delete(*self.grid.get_children())
        self.msg.configure(text="条件已改变，请重新搜索。")
        self.output.configure(text="")
        self.desc.configure(text="")

    def current(self):
        return self.base | {
            k: (v.get() if k == "target" else float(v.get()))
            for k, v in self.entries.items()
        }

    def search(self):
        if self.running:
            return
        try:
            c = self.current()
            if not 1 <= c["launch_days"] <= 2000 or c["max_coast_s"] > 30000:
                raise ValueError()
        except ValueError:
            self.msg.configure(
                text="检查数值，搜索 1–2000 坎星日，最长滑行不超过 30000 秒。"
            )
            return
        self.invalidate()
        self.running = True
        self.msg.configure(text="正在计算发射相位、引力切换和捕获条件…")

        def worker():
            try:
                self.results.put(calculate(c))
            except Exception as ex:
                self.results.put(str(ex))

        threading.Thread(target=worker, daemon=True).start()
        self.win.after(120, lambda: self.poll(c))

    def poll(self, c):
        if self.results.empty():
            self.win.after(120, lambda: self.poll(c))
            return
        self.running = False
        res = self.results.get()
        try:
            if c != self.current():
                return
        except ValueError:
            return
        if isinstance(res, str):
            self.msg.configure(text="计算失败，请核对参数。" + res)
            return
        self.p, self.rows = res
        text = f"{len(self.rows)} 条候选   "
        for k, label in [("direct", "直飞"), ("Mun", "坎月弹射")]:
            best = next((r for r in self.rows if r["route"] == k), None)
            text += label + (
                "未找到   " if best is None else f"最低 {best['total']:.2f} m/s   "
            )
        self.msg.configure(text=text)
        self.show()

    def show(self, *_):
        self.grid.delete(*self.grid.get_children())
        self.choice = None
        self.output.configure(text="")
        self.desc.configure(text="")
        key = {"最省燃料": "total", "最早起飞": "launch", "最早抵达": "capture_ut"}[
            self.order.get()
        ]
        for i in sorted(range(len(self.rows)), key=lambda i: self.rows[i][key]):
            r = self.rows[i]
            label = "直飞" if r["route"] == "direct" else "坎月弹射"
            if self.filter.get() not in (label, "全部"):
                continue
            self.grid.insert(
                "",
                "end",
                iid=str(i),
                values=(
                    label,
                    stamp(r["launch"]),
                    r["laps"],
                    stamp(r["departure_dv"]),
                    stamp(r["capture"]),
                    stamp(r["total"]),
                ),
            )
        if self.grid.get_children():
            self.grid.selection_set(self.grid.get_children()[0])

    def select(self, *_):
        ids = self.grid.selection()
        if not ids:
            return
        r = self.choice = self.rows[int(ids[0])]
        moon = (
            f"坎月入界 UT {stamp(r['swing_in'])}    飞掠高度 {r['flyby_alt_km']:.2f} km"
            if r["route"] == "Mun"
            else "直飞，途中无需坎月飞掠"
        )
        self.desc.configure(
            text=f"距最早发射时刻  {elapsed(r['launch'] - self.p.start - self.p.epoch)}    发射 UT {stamp(r['launch'])}\n"
            f"入轨 UT {stamp(r['insertion'])}    滑行 {r['coast']:.1f} 秒    离轨 UT {stamp(r['depart'])}\n"
            f"离轨分量   顺行 {r['prograde']:.4f}    法向 {r['normal']:+.4f}    径向 0 m/s\n"
            f"{moon}\n离开坎星 UT {stamp(r['escape'])}    进入目标 UT {stamp(r['arrival_soi'])}\n"
            f"近点圆化 UT {stamp(r['capture_ut'])}    捕获 {r['capture']:.3f} m/s"
        )
        self.output.configure(text="")

    def retime(self):
        if self.choice is None:
            return
        try:
            dt = float(self.late.get())
            if not np.isfinite(dt):
                raise ValueError()
            r = self.p.retime(self.choice, [dt])[0]
        except (ValueError, OverflowError):
            self.output.configure(text="请填写有限的秒数。")
            return
        if not r["valid"]:
            self.output.configure(
                text="未在当前分支内找到可行解。请换一条候选或重新搜索。"
            )
            return
        self.output.configure(
            text=f"重算起飞 UT {stamp(r['launch'])}    滑行 {r['coast']:.1f} 秒    离轨 UT {stamp(r['depart'])}\n"
            f"顺行 {r['prograde']:.4f}    法向 {r['normal']:+.4f}    合计 {r['total']:.2f} m/s    变化 {r['total'] - self.choice['total']:+.2f} m/s"
        )

    def export(self):
        if not self.rows:
            return
        out = filedialog.asksaveasfilename(
            defaultextension=".csv", filetypes=[("CSV", "*.csv")]
        )
        if out:
            with open(out, "w", encoding="utf-8-sig", newline="") as f:
                w = csv.DictWriter(f, self.rows[0].keys())
                w.writeheader()
                w.writerows(self.rows)
            self.msg.configure(text=f"已导出 {len(self.rows)} 条原始方案。")


if __name__ == "__main__":
    win = tk.Tk()
    Tool(win)
    win.mainloop()
