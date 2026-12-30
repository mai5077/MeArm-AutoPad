"""Tkinter control for the four-angle MeArm UNO sketch on Windows."""

import csv
import ctypes
from pathlib import Path
import struct
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None


HOME_POSE = (90, 90, 70, 50)
AXES = ("底座", "大臂", "小臂", "夹爪")
CONTROLS = ("左摇杆左右 / A、D", "左摇杆上下 / S、W", "右摇杆上下 / F、R", "LT、RT / J、K")
KEYS = dict(zip("adswfrjk", ((0, -1), (0, 1), (1, -1), (1, 1),
                           (2, -1), (2, 1), (3, -1), (3, 1))))
COLUMNS = ("base", "rArm", "fArm", "claw")
DEAD_ZONE = 0.16
MIN_SEND_GAP = 0.065
MAX_HOLD_TIME = 1.5


class XInputPad:
    """The same input axes and buttons as the original MeArm console."""

    def __init__(self):
        self.slot = None
        self.read = None
        for dll in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
            try:
                self.read = ctypes.WinDLL(dll).XInputGetState
            except (AttributeError, OSError):
                continue
            self.read.argtypes = (ctypes.c_uint32, ctypes.c_void_p)
            self.read.restype = ctypes.c_uint32
            break

    def poll(self):
        if self.read is None:
            return None
        buffer = ctypes.create_string_buffer(16)
        slots = range(4) if self.slot is None else (self.slot,)
        for slot in slots:
            if self.read(slot, buffer) == 0:
                self.slot = slot
                _, buttons, lt, rt, lx, ly, _, ry = struct.unpack("<IHBBhhhh", buffer.raw)
                values = tuple(max(-1, min(1, item / 32767)) for item in (lx, ly, ry))
                return values + ((rt - lt) / 255,), bool(buttons & 0x2000), lt > 30 and rt > 30
        self.slot = None
        return None


class Motion:
    """Owns the last target, the serial connection, and input arbitration."""

    def __init__(self):
        self.port = None
        self.pose = HOME_POSE
        self.limits = [(angle - 5, angle + 5) for angle in HOME_POSE]
        self.mode = "manual"
        self.wait_neutral = True
        self.paused = False
        self.pending = None
        self.axis = None
        self.hold_started = None
        self.last_sent = float("-inf")
        self.ready_at = 0
        self.note = "模拟预览。选择串口后可连接 UNO。"

    def wait_for_release(self):
        self.wait_neutral = True
        self.pending = None
        self.axis = None
        self.hold_started = None

    def select(self, mode):
        self.mode = mode
        self.wait_for_release()
        self.note = "切换完成。请先松开按键、摇杆或扳机。"

    def pause(self, note="已暂停。松开动作输入后可点击继续。"):
        self.wait_for_release()
        self.paused = True
        self.note = note

    def resume(self):
        self.wait_for_release()
        self.paused = False
        self.note = "等待输入回中或松开。"

    def connect(self, port, now):
        self.port = port
        self.pose = HOME_POSE
        self.last_sent = float("-inf")
        self.ready_at = now + 2.0
        self.pause("串口已打开。请确认复位动作结束，再点击继续。")

    def disconnect(self, note="串口已断开。当前为模拟预览。"):
        port, self.port = self.port, None
        try:
            if port is not None:
                port.close()
        except OSError:
            pass
        self.ready_at = 0
        self.pause(note)

    def propose(self, axis, value, now):
        if self.paused or now < self.ready_at:
            return
        lower, upper = self.limits[axis] if self.port else (0, 180)
        bounded = max(lower, min(upper, value))
        if bounded != value:
            self.note = f"{AXES[axis]}允许范围 {lower}° 至 {upper}°。"
        self.pending = axis, bounded

    def flush(self, now):
        if self.pending is None or now - self.last_sent < MIN_SEND_GAP:
            return
        axis, value = self.pending
        self.pending = None
        if value == self.pose[axis] or self.paused or now < self.ready_at:
            return
        target = list(self.pose)
        target[axis] = value
        frame = (",".join(map(str, target)) + "\n").encode("ascii")
        if self.port is not None:
            try:
                if self.port.write(frame) != len(frame):
                    raise OSError("串口写入不完整")
            except OSError as exc:
                self.disconnect(f"串口写入失败，已暂停。{exc}")
                return
        self.pose = tuple(target)
        self.last_sent = now
        self.note = "已提交目标，主板无回报。" if self.port else "预览目标已更新。"

    def tick(self, now, keys, pad, focused, editing):
        if not focused or self.paused or now < self.ready_at:
            self.wait_for_release()
            return
        if self.mode == "pad":
            if pad is None:
                self.wait_for_release()
                self.note = "手柄未连接。可按 F2 切回滑块。"
                return
            values, stop, both_triggers = pad
            if stop:
                self.pause()
                return
            if both_triggers:
                self.wait_for_release()
                self.note = "请松开两个扳机。"
                return
        else:
            if editing:
                self.wait_neutral = True
                self.axis = self.hold_started = None
                return
            if len(keys) > 1:
                self.wait_for_release()
                self.note = "请松开动作键，每次只按一个。"
                return
            strengths = [0.0] * len(AXES)
            if keys:
                axis, direction = KEYS[next(iter(keys))]
                strengths[axis] = 0.55 * direction
            values = strengths

        magnitudes = [abs(value) for value in values]
        axis = magnitudes.index(max(magnitudes))
        if magnitudes[axis] <= DEAD_ZONE:
            self.wait_neutral = False
            self.axis = self.hold_started = None
            return
        if self.wait_neutral:
            return
        if self.axis is not None and magnitudes[self.axis] > DEAD_ZONE:
            if magnitudes[axis] - magnitudes[self.axis] < 0.05:
                axis = self.axis
        elif sorted(magnitudes)[-2] >= magnitudes[axis] - 0.04:
            return

        if self.hold_started is None:
            self.hold_started = now
        elif self.port and now - self.hold_started >= MAX_HOLD_TIME:
            self.wait_for_release()
            self.note = "达到连续操作时限。回中或松开后可继续。"
            return

        self.axis = axis
        interval = MIN_SEND_GAP + 0.22 * (1 - magnitudes[axis]) ** 2
        if self.pending is None and now - self.last_sent >= interval:
            step = 1 if values[axis] > 0 else -1
            self.propose(axis, self.pose[axis] + step, now)


def export_points(path, points, kind):
    if kind == "csv":
        with path.open("w", encoding="utf-8-sig", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(COLUMNS)
            writer.writerows(points)
    else:
        rows = ["  {" + ", ".join(map(str, point)) + "},\n" for point in points]
        path.write_text("int points[][4] = {\n" + "".join(rows) + "};\n", encoding="utf-8")


class ControlWindow:
    def __init__(self, root):
        self.root = root
        self.motion = Motion()
        self.pad = XInputPad()
        self.points = []
        self.keys = set()
        self.syncing = False
        self.showing_dialog = False
        self.active_window = False
        self.sliders = [tk.IntVar(root, value=angle) for angle in HOME_POSE]
        self.entries = [tk.StringVar(root) for _ in AXES]
        self.selected_port = tk.StringVar(root)
        self.connection = tk.StringVar(root)
        self.status = tk.StringVar(root)
        self.view_pose = tk.StringVar(root)
        self.pause_label = tk.StringVar(root)
        self.scales = []
        self.inputs = []
        self.jump_buttons = []
        self.build()
        self.refresh_ports()
        self.bind_pause_key(root)
        root.bind("<KeyPress>", self.key_down)
        root.bind("<KeyRelease>", self.key_up)
        root.bind("<FocusIn>", self.focus_changed, add="+")
        root.bind("<FocusOut>", self.focus_changed, add="+")
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(20, self.update)

    def bind_pause_key(self, widget):
        # A focused Tk button normally activates on Space. Reserve it for pause.
        widget.bind("<KeyPress-space>", self.pause_key)
        for child in widget.winfo_children():
            self.bind_pause_key(child)

    def pause_key(self, _event):
        self.motion.pause()
        self.redraw_sliders()
        return "break"

    def build(self):
        root = self.root
        root.title("MeArm 机械臂控制")
        root.geometry("790x695")
        root.minsize(680, 560)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(0, weight=1)
        style = ttk.Style(root)
        if "vista" in style.theme_names():
            style.theme_use("vista")
        style.configure("Heading.TLabel", font=("Microsoft YaHei UI", 19, "bold"))
        style.configure("Axis.TLabel", font=("Microsoft YaHei UI", 11, "bold"))

        panel = ttk.Frame(root, padding=18)
        panel.grid(sticky="nsew")
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(4, weight=1)
        ttk.Label(panel, text="MeArm 机械臂控制", style="Heading.TLabel").grid(sticky="w")
        ttk.Label(panel, textvariable=self.connection).grid(row=1, sticky="w", pady=(4, 10))

        toolbar = ttk.Frame(panel)
        toolbar.grid(row=2, sticky="ew", pady=(0, 12))
        self.port_picker = ttk.Combobox(toolbar, textvariable=self.selected_port, state="readonly", width=10)
        self.port_picker.pack(side="left")
        for name, handler in (("刷新", self.refresh_ports), ("连接 UNO", self.open_port),
                              ("断开", self.disconnect), ("行程限位", self.configure_limits)):
            ttk.Button(toolbar, text=name, command=handler, width=9).pack(side="left", padx=(5, 0))
        ttk.Button(toolbar, textvariable=self.pause_label, command=self.toggle_pause, width=11).pack(side="right")

        axes = ttk.LabelFrame(panel, text="F1 手柄操作  /  F2 滑块与键盘", padding=(12, 6))
        axes.grid(row=3, sticky="ew")
        axes.columnconfigure(1, weight=1)
        modes = ttk.Frame(axes)
        modes.grid(row=0, columnspan=4, sticky="w", pady=(0, 5))
        ttk.Button(modes, text="F1 手柄", command=lambda: self.set_mode("pad")).pack(side="left")
        ttk.Button(modes, text="F2 滑块与键盘", command=lambda: self.set_mode("manual")).pack(side="left", padx=5)

        for index, name in enumerate(AXES):
            row = index + 1
            axis_label = ttk.Frame(axes)
            axis_label.grid(row=row, column=0, sticky="w", padx=(0, 12), pady=3)
            ttk.Label(axis_label, text=name, style="Axis.TLabel").pack(anchor="w")
            ttk.Label(axis_label, text=CONTROLS[index]).pack(anchor="w")
            scale = tk.Scale(axes, variable=self.sliders[index], from_=0, to=180,
                             orient="horizontal", resolution=1, highlightthickness=0, takefocus=False)
            scale.grid(row=row, column=1, sticky="ew")
            self.scales.append(scale)
            entry = ttk.Entry(axes, textvariable=self.entries[index], width=6)
            entry.grid(row=row, column=2, padx=(8, 5))
            entry.bind("<Return>", lambda event, i=index: self.jump(i))
            self.inputs.append(entry)
            jump = ttk.Button(axes, text="跳转", width=5, command=lambda i=index: self.jump(i))
            jump.grid(row=row, column=3)
            self.jump_buttons.append(jump)
            self.sliders[index].trace_add("write", lambda *_, i=index: self.slide(i))

        points = ttk.LabelFrame(panel, text="点位记录", padding=10)
        points.grid(row=4, sticky="nsew", pady=(12, 0))
        points.columnconfigure(0, weight=1)
        points.rowconfigure(0, weight=1)
        self.point_view = ttk.Treeview(points, columns=COLUMNS, show="headings", height=5)
        for col, axis in zip(COLUMNS, AXES):
            self.point_view.heading(col, text=f"{axis} (°)")
            self.point_view.column(col, width=90, anchor="center")
        self.point_view.grid(sticky="nsew")
        scroll = ttk.Scrollbar(points, command=self.point_view.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self.point_view.configure(yscrollcommand=scroll.set)
        point_buttons = ttk.Frame(points)
        point_buttons.grid(row=1, columnspan=2, sticky="w", pady=(8, 0))
        for name, handler in (
            ("保存当前目标", self.save_point), ("导出 TXT", lambda: self.export("txt")),
            ("导出 CSV", lambda: self.export("csv")), ("清空点位", self.clear_points)
        ):
            ttk.Button(point_buttons, text=name, command=handler).pack(side="left", padx=(0, 6))
        ttk.Label(panel, textvariable=self.view_pose).grid(row=5, sticky="w", pady=(10, 2))
        ttk.Label(panel, textvariable=self.status, wraplength=650).grid(row=6, sticky="w")

    def refresh_ports(self):
        if list_ports is None:
            self.motion.note = "预览可用。连接 UNO 需要在 PyCharm 当前解释器安装 pyserial。"
            return
        try:
            ports = tuple(port.device for port in list_ports.comports())
        except OSError as exc:
            self.motion.note = f"串口列表读取失败。{exc}"
            return
        self.port_picker.configure(values=ports)
        if self.selected_port.get() not in ports:
            self.selected_port.set("COM7" if "COM7" in ports else (ports[0] if ports else ""))

    def ask(self, title, detail):
        self.motion.pause()
        self.showing_dialog = True
        try:
            return messagebox.askokcancel(title, detail, parent=self.root)
        finally:
            self.showing_dialog = False

    def open_port(self):
        if self.motion.port:
            return
        port = self.selected_port.get()
        if serial is None or not port:
            self.motion.note = "未找到串口。检查 USB 和 pyserial，再点击刷新。"
            return
        if not self.ask("连接 Arduino UNO",
                        f"将打开 {port}。UNO 可能复位，四轴会走向 90、90、70、50。\n\n"
                        "请先关闭其他控制程序，支撑机械臂，并确认复位路线无干涉。"):
            return
        try:
            connection = serial.Serial(port, 9600, timeout=0, write_timeout=0.15)
        except OSError as exc:
            self.motion.note = f"连接失败。检查是否有其他程序占用 {port}。{exc}"
            return
        self.keys.clear()
        self.motion.connect(connection, time.monotonic())
        self.redraw_sliders()

    def disconnect(self):
        self.motion.disconnect()
        self.keys.clear()
        self.refresh_ports()

    def configure_limits(self):
        self.motion.pause()
        dialog = tk.Toplevel(self.root)
        dialog.title("实机角度限位")
        dialog.transient(self.root)
        dialog.resizable(False, False)
        frame = ttk.Frame(dialog, padding=16)
        frame.pack()
        ttk.Label(frame, text="填写各轴已核对的行程，范围须包含主板的启动角度。").grid(
            row=0, columnspan=4, sticky="w", pady=(0, 10))
        for column, title in enumerate(("关节", "下限", "上限", "启动角度")):
            ttk.Label(frame, text=title).grid(row=1, column=column, padx=4)
        fields = []
        for index, (axis, limits, initial) in enumerate(zip(AXES, self.motion.limits, HOME_POSE), start=2):
            lo = tk.StringVar(dialog, value=limits[0])
            hi = tk.StringVar(dialog, value=limits[1])
            fields.append((lo, hi))
            ttk.Label(frame, text=axis).grid(row=index, column=0, pady=4)
            ttk.Entry(frame, textvariable=lo, width=8).grid(row=index, column=1, padx=4)
            ttk.Entry(frame, textvariable=hi, width=8).grid(row=index, column=2, padx=4)
            ttk.Label(frame, text=f"{initial}°").grid(row=index, column=3)
        error = tk.StringVar(dialog)
        ttk.Label(frame, textvariable=error, wraplength=350).grid(row=6, columnspan=4, sticky="w")

        def apply():
            try:
                limits = [(int(lo.get()), int(hi.get())) for lo, hi in fields]
            except ValueError:
                error.set("每个角度都需要填整数。")
                return
            for axis, (lo, hi), initial, angle in zip(AXES, limits, HOME_POSE, self.motion.pose):
                if not 0 <= lo <= initial <= hi <= 180:
                    error.set(f"{axis}的限位须在 0° 到 180°，并包含启动角度 {initial}°。")
                    return
                if self.motion.port and not lo <= angle <= hi:
                    error.set(f"{axis}的当前目标 {angle}° 必须仍在新限位内。")
                    return
            self.motion.limits = limits
            self.motion.note = "实机限位已应用。"
            dialog.destroy()

        ttk.Button(frame, text="应用", command=apply).grid(row=7, column=2, pady=(8, 0))
        ttk.Button(frame, text="取消", command=dialog.destroy).grid(row=7, column=3, pady=(8, 0))
        self.showing_dialog = True
        dialog.grab_set()
        try:
            self.root.wait_window(dialog)
        finally:
            self.showing_dialog = False
        self.redraw_sliders()

    def set_mode(self, mode):
        self.motion.select(mode)
        self.redraw_sliders()

    def focus_changed(self, _event):
        self.root.after_idle(self.check_focus)

    def check_focus(self):
        active = self.root.focus_displayof() is not None
        if not active and self.active_window:
            self.keys.clear()
            self.motion.pause("窗口失去焦点，已暂停。")
            self.redraw_sliders()
        self.active_window = active

    def toggle_pause(self):
        if self.motion.paused:
            self.motion.resume()
        else:
            self.motion.pause()
        self.redraw_sliders()

    def key_down(self, event):
        if self.showing_dialog:
            return
        key = event.keysym.lower()
        if key == "f1":
            self.set_mode("pad")
            return "break"
        if key == "f2":
            self.set_mode("manual")
            return "break"
        if event.widget in self.inputs or isinstance(event.widget, ttk.Combobox):
            if key in KEYS:
                self.keys.add(key)
            return
        if key in KEYS:
            self.keys.add(key)
            return "break"

    def key_up(self, event):
        self.keys.discard(event.keysym.lower())

    def slide(self, axis):
        if self.syncing or self.motion.mode != "manual" or self.showing_dialog:
            return
        self.motion.propose(axis, self.sliders[axis].get(), time.monotonic())

    def jump(self, axis):
        try:
            value = int(self.entries[axis].get().strip())
        except ValueError:
            self.motion.note = "请输入整数角度。"
            return "break"
        if self.motion.mode == "manual" and not self.showing_dialog:
            self.motion.propose(axis, value, time.monotonic())
        return "break"

    def redraw_sliders(self):
        self.syncing = True
        try:
            for variable, angle in zip(self.sliders, self.motion.pose):
                if variable.get() != angle:
                    variable.set(angle)
        finally:
            self.syncing = False

    def save_point(self):
        point = self.motion.pose
        self.points.append(point)
        self.point_view.see(self.point_view.insert("", "end", values=point))
        self.motion.note = f"已保存第 {len(self.points)} 个目标点位。"

    def clear_points(self):
        if self.points and self.ask("清空点位", "清空当前列表中的所有已保存点位？已导出的文件会保留。"):
            self.points.clear()
            self.point_view.delete(*self.point_view.get_children())
            self.motion.note = "点位列表已清空。"

    def export(self, kind):
        if not self.points:
            self.motion.note = "请先保存至少一个目标点位。"
            return
        self.motion.pause()
        self.showing_dialog = True
        try:
            name = filedialog.asksaveasfilename(
                parent=self.root, initialfile=f"arm_points.{kind}", defaultextension=f".{kind}",
                filetypes=((kind.upper(), f"*.{kind}"),))
            if name:
                path = Path(name)
                export_points(path, self.points, kind)
                self.motion.note = f"已导出 {len(self.points)} 个点位到 {path.name}。"
        except OSError as exc:
            self.motion.note = f"导出失败。{exc}"
        finally:
            self.showing_dialog = False

    def update(self):
        now = time.monotonic()
        pad = self.pad.poll()
        motion = self.motion
        focused = self.active_window and not self.showing_dialog
        focus = self.root.focus_get()
        motion.tick(now, self.keys, pad, focused, focus in self.inputs or focus is self.port_picker)
        if focused:
            motion.flush(now)
        if motion.pending is None:
            self.redraw_sliders()
        active_manual = focused and not motion.paused and now >= motion.ready_at and motion.mode == "manual"
        state = "normal" if active_manual else "disabled"
        self.syncing = True
        try:
            for axis, scale in enumerate(self.scales):
                lo, hi = motion.limits[axis] if motion.port else (0, 180)
                if int(float(scale.cget("from"))) != lo or int(float(scale.cget("to"))) != hi:
                    scale.configure(from_=lo, to=hi)
                if str(scale.cget("state")) != state:
                    scale.configure(state=state)
            for widget in (*self.inputs, *self.jump_buttons):
                widget.state(("!disabled",) if active_manual else ("disabled",))
        finally:
            self.syncing = False

        mode = "手柄" if motion.mode == "pad" else "滑块与键盘"
        port = f"UNO {motion.port.port}" if motion.port else "模拟预览"
        pad_text = "手柄已连接" if pad else "手柄未连接"
        self.connection.set(f"{port}    /    {mode}    /    {pad_text}")
        self.view_pose.set("目标角度   " + "   ".join(f"{name} {angle}°" for name, angle in zip(AXES, motion.pose)))
        self.pause_label.set("继续操作" if motion.paused else "暂停  B / 空格")
        self.status.set(motion.note)
        self.root.after(20, self.update)

    def close(self):
        if self.points and not self.ask("退出控制台", "当前列表仍有点位。确认已导出并退出？"):
            return
        self.motion.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    ControlWindow(root)
    root.mainloop()


if __name__ == "__main__":
    main()
