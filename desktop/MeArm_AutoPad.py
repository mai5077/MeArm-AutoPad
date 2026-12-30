"""PyCharm console for the MeArm_AutoPad Arduino sketch.

Keep this file alongside MeArm_PyCharm.py. The original window, hand input,
angle sliders, and point export are reused.
"""

import time
import tkinter as tk
from tkinter import simpledialog, ttk

import MeArm_PyCharm as original


HOME = (90, 64, 25, 20)
ROUTES = {"A": (90, 45, 90, 20), "B": (123, 64, 25, 20)}
BOARD_LIMITS = ((0, 180), (0, 150), (0, 150), (0, 60))
TELEMETRY_LIMITS = ((0, 180), (0, 180), (0, 150), (0, 100))
MODE_LABELS = {
    "IDLE": "待机", "AUTO": "自动抓取", "STEP": "逐点执行",
    "HAND": "人工控制", "RETURNING": "正在回位",
}
EVENT_LABELS = {
    "AUTO_START": "自动抓取开始。",
    "STEP_READY": "逐点模式已就绪。再点击一次「逐点」执行第一个点位。",
    "POINT_DONE": "已执行一个自动点位。",
    "AUTO_DONE": "28 个点位已执行完毕。",
    "RETURNING": "正在回位，请稍候。",
    "HOME_DONE": "回位流程结束。可点击「开始自动」。",
    "MOVE_DONE": "主板已输出该角度指令。",
    "HOLD": "已停止继续调整角度。",
    "HAND_TIMEOUT": "主板暂停人工动作，等待重新确认。",
    "ERR_MODE": "当前模式或动作状态不允许这条命令。",
    "ERR_START_POSE": "请先回到自动轨迹的启动姿势。",
    "ERR_RETURN_POSE": "当前角度不在所选回位路线的入口。",
    "ERR_USE_EMPTY_RETURN": "人工控制后请走已核对的空载回位路线。",
    "ERR_ANGLES": "主板拒绝了超范围或格式错误的角度。",
    "ERR_SINGLE_AXIS": "人工操作每次只允许调整一个轴。",
    "ERR_COMMAND": "主板未识别这条指令。",
}
ACKS = {
    "hello": {"STATUS", "MOVING"},
    "hand": {"HAND_READY"},
    "move": {"MOVE_DONE"},
    "hold": {"HOLD", "HAND_TIMEOUT"},
    "start": {"AUTO_START"},
    "step": {"STEP_READY", "POINT_DONE", "AUTO_DONE"},
    "home": {"HOME_DONE"},
    "stop": {"HOME_DONE"},
}


class IntegratedMotion(original.Motion):
    def __init__(self):
        super().__init__()
        self.pose = HOME
        self.limits = list(BOARD_LIMITS)
        self.board_mode = None
        self.waiting = None
        self.progress = 0
        self.total = 28
        self.buffer = bytearray()
        self.deadline = 0
        self.hello_at = 0
        self.keep_at = 0
        self.hand_requested_live = False

    @property
    def verified(self):
        return self.port is not None and self.board_mode is not None

    @property
    def hand_active(self):
        return self.verified and self.board_mode == "HAND"

    @property
    def can_start(self):
        return self.verified and self.waiting is None and (
            self.board_mode == "IDLE" and self.pose in (HOME, ROUTES["A"]) or
            self.board_mode == "HAND" and self.pose == HOME
        )

    @property
    def can_step(self):
        return self.verified and self.waiting is None and (
            self.board_mode == "STEP" or self.board_mode == "IDLE" and self.pose in (HOME, ROUTES["A"])
        )

    @property
    def can_stop_auto(self):
        return (self.verified and self.board_mode in ("AUTO", "STEP") and
                self.waiting in (None, "start", "step"))

    def connect(self, port, now):
        super().connect(port, now)
        self.pose = HOME
        self.board_mode = None
        self.waiting = "hello"
        self.buffer.clear()
        self.progress = 0
        self.deadline = now + 16
        self.hello_at = now + 0.75
        self.note = "串口已打开，等待识别 MeArm_AutoPad 固件。"

    def disconnect(self, note="串口已断开。当前是模拟预览。"):
        if self.hand_active and self.waiting == "move":
            try:
                self.port.write(b"@HOLD\n")
            except OSError:
                pass
        self.waiting = None
        self.board_mode = None
        self.buffer.clear()
        self.hand_requested_live = False
        super().disconnect(note)

    def write(self, command):
        if self.port is None:
            return False
        frame = (command + "\n").encode("ascii")
        try:
            if self.port.write(frame) != len(frame):
                raise OSError("串口写入不完整")
        except OSError as exc:
            self.disconnect(f"串口通信中断。板上可能仍在运行自动抓取。{exc}")
            return False
        return True

    def request(self, command, tag, now, note, timeout=26):
        if not self.write(command):
            return False
        self.waiting = tag
        self.deadline = now + timeout
        self.note = note
        return True

    def receive(self, now):
        if self.port is None:
            return
        try:
            data = self.port.read(min(self.port.in_waiting, 512))
        except OSError as exc:
            self.disconnect(f"串口连接中断。{exc}")
            return
        self.buffer.extend(data)
        while b"\n" in self.buffer:
            line, _, tail = self.buffer.partition(b"\n")
            self.buffer[:] = tail
            self.handle_line(line.decode("ascii", errors="replace").strip(), now)
        if len(self.buffer) > 512:
            self.buffer.clear()
        if self.waiting == "hello" and now >= self.hello_at:
            self.hello_at = now + 1.7
            self.write("@HELLO")
        if self.waiting and now >= self.deadline:
            if self.waiting == "hello":
                self.disconnect("没有识别到合并固件。检查 COM 口及是否烧录 MeArm_AutoPad.ino。")
            else:
                self.disconnect("主板未确认操作，已断开。已启动的自动抓取可能仍在运行。")

    def handle_line(self, line, now):
        fields = line.split(",")
        if len(fields) != 10 or fields[:2] != ["@MEARM", "1"] or fields[2] not in MODE_LABELS:
            return
        try:
            pose = tuple(map(int, fields[3:7]))
            progress, total = map(int, fields[7:9])
        except ValueError:
            return
        if not 0 <= progress <= total or total != 28 or any(
            not lo <= angle <= hi for angle, (lo, hi) in zip(pose, TELEMETRY_LIMITS)
        ):
            return
        event = fields[9]
        if event == "BOOT":
            self.board_mode = None
            self.waiting = "hello"
            self.deadline = now + 16
            self.hello_at = now
            self.hand_requested_live = False
            original.Motion.pause(self, "主板已复位。重新确认控制模式中。")
            return
        if self.waiting == "hello" and event not in ACKS["hello"]:
            return
        if self.board_mode is None and self.waiting != "hello":
            return
        self.board_mode = fields[2]
        self.pose = pose
        self.progress, self.total = progress, total
        if event.startswith("ERR_"):
            self.waiting = None
            self.hand_requested_live = False
            original.Motion.pause(self, EVENT_LABELS.get(event, "主板拒绝了操作。"))
            return
        waiting = self.waiting
        if waiting and event in ACKS[waiting]:
            self.waiting = None
            if waiting == "hello":
                self.ready_at = 0
                self.note = "已识别合并固件。可开始自动抓取，或按 F1 / F2 申请人工控制。"
                return
            if waiting == "hand":
                activate = self.hand_requested_live
                self.hand_requested_live = False
                self.wait_for_release()
                self.paused = not activate
                self.note = "主板已交给人工控制。先松开摇杆、扳机和动作键。"
                return
        if event in ("HAND_TIMEOUT", "HOLD", "HOME_DONE", "AUTO_DONE"):
            if event == "HAND_TIMEOUT" and self.waiting == "move":
                self.waiting = None
            self.wait_for_release()
            self.paused = True
        if event in EVENT_LABELS:
            self.note = EVENT_LABELS[event]

    def select(self, mode):
        if self.port is None:
            super().select(mode)
            return
        if not self.verified:
            self.note = "等待主板识别完成。"
            return
        if self.waiting == "hand":
            self.mode = mode
            return
        if self.waiting not in (None, "start", "step", "move", "hold"):
            self.note = "主板正在回位。请等完成后再切换。"
            return
        if self.hand_active:
            if self.waiting in ("move", "hold"):
                self.pause("正在停止人工动作。切换后点击继续。")
            elif not self.paused:
                super().select(mode)
            self.mode = mode
            self.wait_for_release()
            return
        self.mode = mode
        original.Motion.pause(self)
        self.hand_requested_live = True
        self.request("@HAND", "hand", time.monotonic(), "等主板交接。自动抓取会先走完当前点位并回位。")

    def pause(self, note="已暂停。松开动作输入后可点击继续。"):
        original.Motion.pause(self, note)
        self.hand_requested_live = False
        if self.hand_active and self.waiting == "move":
            self.request("@HOLD", "hold", time.monotonic(), "正在停止人工步进。", 2)
        elif self.verified and self.board_mode in ("AUTO", "STEP"):
            self.note = "主板在自动模式。如需终止，请点「终止并回位」。"
        elif self.verified and self.board_mode == "RETURNING":
            self.note = "主板正在回位，人工控制将在回位完成后开放。"

    def resume(self):
        if self.port and not (self.hand_active and self.waiting is None):
            self.note = "请按 F1 或 F2，或等待主板操作结束。"
            return
        super().resume()

    def propose(self, axis, value, now):
        if self.port is not None and (not self.hand_active or self.waiting not in (None, "move")):
            return
        if self.port is not None:
            low, high = self.limits[axis]
            if not low <= self.pose[axis] <= high:
                self.note = f"{original.AXES[axis]}当前角度超出人工限位。请先核对并设置行程。"
                return
        super().propose(axis, value, now)

    def flush(self, now):
        if self.port is None:
            super().flush(now)
            return
        if self.paused or not self.hand_active:
            self.pending = None
            return
        if self.waiting == "move":
            if now >= self.keep_at and self.write("@KEEP"):
                self.keep_at = now + 0.22
            return
        if self.waiting is not None or self.pending is None or now - self.last_sent < original.MIN_SEND_GAP:
            return
        axis, value = self.pending
        self.pending = None
        if value == self.pose[axis]:
            return
        target = list(self.pose)
        target[axis] = value
        command = "@MOVE," + ",".join(map(str, target))
        if self.request(command, "move", now, f"正在调整{original.AXES[axis]}目标。", 7):
            self.last_sent = now
            self.keep_at = now + 0.22

    def tick(self, now, keys, pad, focused, editing):
        if self.hand_active and not self.paused and self.mode == "pad" and pad is None:
            self.pause("手柄失联，暂停人工控制。")
            return
        super().tick(now, keys, pad, focused, editing)

    def return_route(self):
        if not self.hand_active or self.waiting is not None:
            return None
        return next((name for name, entry in ROUTES.items() if entry == self.pose), None)

    def automatic_command(self, command, tag, note):
        original.Motion.pause(self)
        self.hand_requested_live = False
        self.request(command, tag, time.monotonic(), note)


class IntegratedWindow(original.ControlWindow):
    def __init__(self, root):
        self.verified_routes = set()
        super().__init__(root)
        self.motion = IntegratedMotion()
        self.redraw_sliders()

    def build(self):
        super().build()
        self.root.title("MeArm 自动抓取与凌云手柄")
        self.root.geometry("840x800")
        self.root.minsize(735, 665)
        panel = ttk.LabelFrame(self.root, text="自动抓取与回位", padding=(10, 6))
        panel.grid(row=1, column=0, sticky="ew", padx=18, pady=(0, 12))
        buttons = ttk.Frame(panel)
        buttons.pack(anchor="w")
        self.start_button = ttk.Button(buttons, text="开始自动", command=self.start_auto)
        self.step_button = ttk.Button(buttons, text="逐点", command=self.step_auto)
        self.stop_button = ttk.Button(buttons, text="终止并回位", command=self.stop_auto)
        self.home_button = ttk.Button(buttons, text="空载自动回位", command=self.return_home)
        self.routes_button = ttk.Button(buttons, text="确认已验证路线", command=self.review_routes)
        for button in (self.start_button, self.step_button, self.stop_button, self.home_button, self.routes_button):
            button.pack(side="left", padx=(0, 6))
        self.automation_state = tk.StringVar(self.root, value="等待连接合并固件。")
        ttk.Label(panel, textvariable=self.automation_state, wraplength=695).pack(anchor="w", pady=(7, 0))

    def open_port(self):
        if self.motion.port:
            return
        port = self.selected_port.get()
        if original.serial is None or not port:
            self.motion.note = "检查 USB 和 pyserial，再点击刷新。"
            return
        if not self.ask("连接 Arduino UNO",
                        f"打开 {port} 可能使 UNO 复位。启动姿势为 90、64、25、20。\n\n"
                        "请关闭其他串口程序，先确认复位路径无干涉。初次连接可断开舵机电源。"):
            return
        try:
            connection = original.serial.Serial(port, 9600, timeout=0, write_timeout=0.15)
        except OSError as exc:
            self.motion.note = f"连接失败。{exc}"
            return
        self.keys.clear()
        self.verified_routes.clear()
        self.motion.connect(connection, time.monotonic())
        self.redraw_sliders()

    def configure_limits(self):
        self.motion.pause()
        limits = ", ".join(f"{low}-{high}" for low, high in self.motion.limits)
        self.showing_dialog = True
        try:
            answer = simpledialog.askstring(
                "人工行程限位",
                "按底座、大臂、小臂、夹爪顺序填写 4 个范围。\n"
                "人工控制上限分别为 180°、150°、150°、60°。\n"
                "人工限位不改变已调好的自动轨迹。",
                initialvalue=limits, parent=self.root)
        finally:
            self.showing_dialog = False
        if answer is None:
            return
        try:
            pairs = [tuple(map(int, part.strip().split("-"))) for part in answer.replace("，", ",").split(",")]
            if len(pairs) != 4:
                raise ValueError()
            for (lo, hi), (hard_lo, hard_hi), start, current in zip(pairs, BOARD_LIMITS, HOME, self.motion.pose):
                if not hard_lo <= lo <= start <= hi <= hard_hi or self.motion.hand_active and not lo <= current <= hi:
                    raise ValueError()
        except ValueError:
            self.motion.note = "范围格式不对，或未同时包含起始角度及当前人工目标。"
            return
        self.motion.limits = pairs
        self.motion.note = "人工行程限位已更新。"

    def start_auto(self):
        if self.motion.can_start:
            self.motion.automatic_command("@AUTO", "start", "等待主板启动自动抓取。")

    def step_auto(self):
        if self.motion.can_step:
            self.motion.automatic_command("@STEP", "step", "等待主板执行逐点操作。")

    def stop_auto(self):
        if self.motion.can_stop_auto:
            self.motion.automatic_command("@STOP_HOME", "stop", "将走完当前点位，再按原流程回位。")

    def review_routes(self):
        route_menu = tk.Toplevel(self.root)
        route_menu.title("确认空载回位路线")
        route_menu.transient(self.root)
        self.motion.pause()
        group = ttk.Frame(route_menu, padding=16)
        group.grid()
        ttk.Label(group, text="仅勾选已在当前装配和台面上空载验证过的路线。\n"
                  "四个角度顺序为底座、大臂、小臂、夹爪。终点为 90、64、25、20。").pack(anchor="w")
        selected = {}
        for name, entry in ROUTES.items():
            var = tk.BooleanVar(route_menu, value=name in self.verified_routes)
            selected[name] = var
            ttk.Checkbutton(group, text=f"路线 {name}   从 {', '.join(map(str, entry))} 出发",
                            variable=var).pack(anchor="w", pady=(9, 0))
        def apply():
            self.verified_routes = {name for name, var in selected.items() if var.get()}
            route_menu.destroy()
        ttk.Button(group, text="应用", command=apply).pack(anchor="e", pady=(9, 0))
        self.showing_dialog = True
        route_menu.grab_set()
        try:
            self.root.wait_window(route_menu)
        finally:
            self.showing_dialog = False

    def return_home(self):
        route = self.motion.return_route()
        if route not in self.verified_routes:
            self.motion.note = "请先用手柄放下物块，并移到一条已验证路线的入口。"
            return
        if self.ask("确认空载回位", f"请目视确认夹爪已经放下物块，且处于路线 {route} 的入口。\n"
                    "确认后主板将执行已验证路线。"):
            if self.motion.return_route() == route:
                self.motion.automatic_command(f"@HOME,{route}", "home", "等待主板完成空载回位。")

    def save_point(self):
        if self.motion.port and (not self.motion.hand_active or self.motion.waiting is not None):
            self.motion.note = "请在人工模式下，等当前动作的主板回报后再记录。"
            return
        super().save_point()

    def update(self):
        self.motion.receive(time.monotonic())
        super().update()
        motion = self.motion
        route = motion.return_route()
        for widget, enabled in (
            (self.start_button, motion.can_start),
            (self.step_button, motion.can_step),
            (self.stop_button, motion.can_stop_auto),
            (self.home_button, route in self.verified_routes),
            (self.routes_button, motion.board_mode in ("HAND", "IDLE") and motion.waiting is None),
        ):
            widget.state(("!disabled",) if enabled else ("disabled",))
        if not motion.verified:
            self.automation_state.set("连接并识别合并固件后显示主板状态。")
        elif motion.waiting in ("home", "stop", "hand") or motion.board_mode == "RETURNING":
            self.automation_state.set("等待主板完成交接或回位。当前不接受手柄指令。")
        elif motion.board_mode in ("AUTO", "STEP"):
            self.automation_state.set(f"主板{MODE_LABELS[motion.board_mode]}   已执行 {motion.progress} / {motion.total} 点")
        elif motion.hand_active:
            result = f"入口 {route} 已确认" if route in self.verified_routes else "需先到已验证回位入口"
            self.automation_state.set(f"主板人工控制   /   {result}   /   回位前用手柄放下物块")
        else:
            self.automation_state.set("主板待机。可启动自动抓取，或按 F1 / F2 申请人工接管。")


def main():
    root = tk.Tk()
    IntegratedWindow(root)
    root.mainloop()


if __name__ == "__main__":
    main()
