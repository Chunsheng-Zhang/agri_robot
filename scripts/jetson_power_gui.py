#!/usr/bin/python3
"""以可读字号和滚动布局打开系统自带的 Jetson Power GUI。

在项目根目录执行 ./scripts/jetson_power_gui.py，默认10pt。
使用 --font-size 12 可进一步放大。读取系统传感器需要管理员权限，
普通用户启动时通过 sudo 请求授权，并保留当前桌面的显示认证环境。
"""

import argparse
import os
import sys
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--font-size", type=int, default=10, help="界面字号，8～24pt，默认10pt")
    args = parser.parse_args()
    if not 8 <= args.font_size <= 24:
        parser.error("字号范围为8～24pt")
    if not Path("/usr/share/jetsonpowergui/__main__.py").is_file():
        parser.error("请先安装与JetPack版本匹配的 nvidia-l4t-jetsonpower-gui-tools")
    if os.geteuid() != 0:
        os.execvp("sudo", ["sudo", "--preserve-env=DISPLAY,XAUTHORITY", "/usr/bin/python3",
                           "-B", str(Path(__file__).resolve()), *sys.argv[1:]])
    if not os.environ.get("DISPLAY"):
        parser.error("请在VNC/本机桌面的终端中启动，当前未设置DISPLAY")
    if not os.environ.get("XAUTHORITY"):
        user_id = os.environ.get("SUDO_UID", "1000")
        authority = Path(f"/run/user/{user_id}/gdm/Xauthority")
        if authority.is_file():
            os.environ["XAUTHORITY"] = str(authority)

    import tkinter as tk
    from tkinter import font, ttk

    sys.path.insert(0, "/usr/share")
    from jetsonpowergui.mainscreen import MainScreen
    from jetsonpowergui.thermalpowermonitor import ThermalPowerMonitor
    from jetsonpowergui.utils.common import update_period
    from jetsonpowergui.utils.datacenter import data_center
    from jetsonpowergui.utils import layoutmanager

    # 各系统组件共用这些字典，原地调整会使新建的组件使用一致间距。
    layoutmanager.RESOLUTION_RELATED_SIZES.update(font_size=args.font_size, padx=3, pady=3, borderwidth=2)
    layoutmanager.padding.update(padx=3, pady=3)
    layoutmanager.frame_style["borderwidth"] = 2

    window = tk.Tk(className="JetsonPowerLargeText")
    window.title(f"Jetson Power GUI - Large Text ({args.font_size}pt)")
    logo = tk.PhotoImage(file="/usr/share/jetsonpowergui/logo/nv_logo.png")
    window.iconphoto(True, logo)
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont", "TkTooltipFont"):
        if name in font.names(window):
            font.nametofont(name, root=window).configure(size=args.font_size)

    notebook = ttk.Notebook(window)
    notebook.pack(fill="both", expand=True)

    class ScrollableTab(ttk.Frame):
        def __init__(self, parent, component):
            super().__init__(parent)
            self.canvas = tk.Canvas(self, highlightthickness=0)
            vertical = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
            horizontal = ttk.Scrollbar(self, orient="horizontal", command=self.canvas.xview)
            self.canvas.configure(yscrollcommand=vertical.set, xscrollcommand=horizontal.set)
            self.canvas.grid(row=0, column=0, sticky="nsew")
            vertical.grid(row=0, column=1, sticky="ns")
            horizontal.grid(row=1, column=0, sticky="ew")
            self.rowconfigure(0, weight=1)
            self.columnconfigure(0, weight=1)
            self.body = ttk.Frame(self.canvas)
            self.item = self.canvas.create_window((0, 0), window=self.body, anchor="nw")
            self.component = component(self.body)
            self.component.pack(fill="both", expand=True)
            self.body.bind("<Configure>", self.resize)
            self.canvas.bind("<Configure>", self.resize)

        def resize(self, event):
            width = max(self.canvas.winfo_width(), self.body.winfo_reqwidth())
            self.canvas.itemconfigure(self.item, width=width)
            self.canvas.configure(scrollregion=self.canvas.bbox("all"))

        def wheel(self, event):
            # 窗口级绑定可响应标签上的滚轮，组合框等控件保留自身的滚轮行为。
            if not str(event.widget).startswith(str(self)):
                return
            if event.widget.winfo_class() in ("TCombobox", "Listbox", "Spinbox", "TSpinbox"):
                return
            if event.num == 4:
                steps = -3
            elif event.num == 5:
                steps = 3
            else:
                steps = -3 if event.delta > 0 else 3
            self.canvas.yview_scroll(steps, "units")

    for title, component in (("Main", MainScreen), ("Thermal / Power Monitor", ThermalPowerMonitor)):
        tab = ScrollableTab(notebook, component)
        notebook.add(tab, text=title)
        for sequence in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            window.bind(sequence, tab.wheel, add="+")

    width = min(1000, window.winfo_screenwidth() - 80)
    height = min(850, window.winfo_screenheight() - 100)
    window.geometry(f"{width}x{height}+20+40")
    window.minsize(min(640, width), min(320, height))

    def refresh():
        data_center.update_data()
        window.after(update_period, refresh)

    refresh()
    print(f"大字体GUI已启动，字号{args.font_size}pt，窗口{width}x{height}，两个页签均支持滚动。", flush=True)
    window.mainloop()


if __name__ == "__main__":
    main()
