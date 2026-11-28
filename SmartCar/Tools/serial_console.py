"""SmartCar USART2 monitor. The firmware retains control and authorization of outputs."""

from __future__ import annotations

import csv
import math
from collections import deque
from datetime import datetime
from pathlib import Path

TERMINAL_LINES = 500
SESSION_LINES = 100_000
CURVE_POINTS = 240
SCAN_POINTS = 96
POLL_MS = 25
REDRAW_MS = 300
PORT_BAUD = 115200


class LineReceiver:
    """Assemble lines without interpreting a partial or overlong frame."""

    def __init__(self) -> None:
        self.pending = bytearray()
        self.discard = False

    def feed(self, chunk: bytes) -> list[str]:
        lines = []
        for byte in chunk:
            if byte == 10:
                if self.pending and not self.discard:
                    lines.append(bytes(self.pending).decode("ascii", errors="replace").rstrip("\r"))
                self.pending.clear()
                self.discard = False
            elif not self.discard:
                if len(self.pending) < 512:
                    self.pending.append(byte)
                else:
                    self.pending.clear()
                    self.discard = True
        return lines


def parse_record(line: str) -> tuple[str, dict[str, str]]:
    tokens = line.split()
    if not tokens:
        return "", {}
    return tokens[0], dict(token.split("=", 1) for token in tokens[1:] if "=" in token)


def write_csv(path: Path, records: list[dict[str, str]]) -> None:
    standard = ["host_time", "type", "raw_line"]
    extra = sorted({key for record in records for key in record if key not in standard})
    with path.open("w", newline="", encoding="utf-8-sig") as output:
        writer = csv.DictWriter(output, fieldnames=standard+extra)
        writer.writeheader()
        writer.writerows(records)


def rectangle(model: dict[str, str]) -> tuple[list[float], list[float]]:
    x, y = float(model["x_mm"]), float(model["y_mm"])
    yaw = float(model["yaw_mrad"]) / 1000
    corners = [(75, 25), (-75, 25), (-75, -25), (75, -25), (75, 25)]
    return (
        [x+u*math.cos(yaw)-v*math.sin(yaw) for u,v in corners],
        [y+u*math.sin(yaw)+v*math.cos(yaw) for u,v in corners],
    )


class Monitor:
    def __init__(self, root) -> None:
        import tkinter as tk
        from tkinter import ttk, filedialog, messagebox
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure
        from serial import Serial, SerialException
        from serial.tools import list_ports

        self.root = root
        self.ttk, self.filedialog, self.messagebox = ttk, filedialog, messagebox
        self.serial_class, self.serial_error, self.list_ports = Serial, SerialException, list_ports
        self.serial_port = None
        self.receiver = LineReceiver()
        self.records: deque[dict[str, str]] = deque(maxlen=SESSION_LINES)
        self.logged_count = 0
        self.data: deque[tuple] = deque(maxlen=CURVE_POINTS)
        self.samples: deque[tuple] = deque(maxlen=SCAN_POINTS)
        self.model: dict[str, str] = {}
        self.plot_dirty = True
        self.last_ms = None
        self.plot_seconds = 0.0

        root.title("SmartCar 串口调试")
        root.geometry("1050x790")
        root.minsize(800, 620)
        root.grid_columnconfigure(0, weight=1)
        root.grid_rowconfigure(3, weight=1)
        controls = ttk.Frame(root, padding=(10, 8))
        controls.grid(row=0, column=0, sticky="ew")
        self.port_name = tk.StringVar()
        self.port_choice = ttk.Combobox(controls, textvariable=self.port_name, state="readonly", width=20)
        self.port_choice.pack(side="left")
        ttk.Button(controls, text="刷新串口", command=self.refresh_ports).pack(side="left", padx=4)
        self.connect_button = ttk.Button(controls, text="连接", command=self.toggle_port)
        self.connect_button.pack(side="left", padx=4)
        ttk.Button(controls, text="导出 CSV", command=self.export).pack(side="left", padx=4)
        ttk.Button(controls, text="停车 Ctrl+C", command=self.stop).pack(side="left", padx=4)
        self.link_label = ttk.Label(controls, text="未连接")
        self.link_label.pack(side="right")

        ir_panel = ttk.Frame(root, padding=(10, 3))
        ir_panel.grid(row=1, column=0, sticky="ew")
        names = ("L1", "L2", "L3", "L4", "R4", "R3", "R2", "R1")
        self.ir_cells = []
        for name in names:
            cell = tk.Label(ir_panel, text=f"{name}  ·", width=8, relief="groove")
            cell.pack(side="left", padx=3)
            self.ir_cells.append(cell)
        self.range_label = ttk.Label(ir_panel, text="距离 ·")
        self.range_label.pack(side="right")

        commands = ttk.Frame(root, padding=(10, 6))
        commands.grid(row=2, column=0, sticky="ew")
        self.command = ttk.Entry(commands)
        self.command.pack(side="left", fill="x", expand=True)
        self.command.bind("<Return>", lambda _event: self.send_command())
        ttk.Button(commands, text="发送", command=self.send_command).pack(side="left", padx=5)
        ttk.Button(commands, text="开始遥测", command=lambda: self.send("stream on")).pack(side="left")
        ttk.Button(commands, text="暂停遥测", command=lambda: self.send("stream off")).pack(side="left", padx=5)

        figure = Figure(figsize=(10, 5), layout="constrained")
        self.duty = figure.add_subplot(221)
        self.speed = figure.add_subplot(222)
        self.polar = figure.add_subplot(223, projection="polar")
        self.plan = figure.add_subplot(224)
        self.canvas = FigureCanvasTkAgg(figure, master=root)
        self.canvas.get_tk_widget().grid(row=3, column=0, sticky="nsew", padx=8)

        self.terminal = tk.Text(root, height=8, wrap="none", state="disabled")
        self.terminal.grid(row=4, column=0, sticky="ew", padx=10, pady=(3, 8))
        self.refresh_ports()
        self.poll()
        self.redraw()
        root.protocol("WM_DELETE_WINDOW", self.close)

    def refresh_ports(self) -> None:
        port_names = [port.device for port in self.list_ports.comports()]
        self.port_choice.configure(values=port_names)
        if self.port_name.get() not in port_names:
            self.port_name.set(port_names[0] if port_names else "")

    def toggle_port(self) -> None:
        if self.serial_port is not None:
            self.disconnect()
            return
        name = self.port_name.get()
        if not name:
            self.link_label.configure(text="请选择串口")
            return
        try:
            self.serial_port = self.serial_class(name, PORT_BAUD, timeout=0, write_timeout=0.2)
        except (OSError, self.serial_error) as error:
            self.link_label.configure(text=str(error))
            return
        self.receiver = LineReceiver()
        self.last_ms, self.plot_seconds = None, 0.0
        self.data.clear()
        self.samples.clear()
        self.model.clear()
        self.plot_dirty = True
        self.connect_button.configure(text="断开")
        self.link_label.configure(text=f"{name} · {PORT_BAUD} · 8N1")

    def disconnect(self) -> None:
        if self.serial_port is not None:
            self.serial_port.close()
            self.serial_port = None
        self.connect_button.configure(text="连接")
        self.link_label.configure(text="未连接")

    def close(self) -> None:
        self.disconnect()
        self.root.destroy()

    def stop(self) -> None:
        self.send_bytes(b"\x03")

    def send_bytes(self, payload: bytes) -> bool:
        if self.serial_port is None:
            self.link_label.configure(text="未连接串口")
            return False
        try:
            self.serial_port.write(payload)
        except (OSError, self.serial_error) as error:
            self.disconnect()
            self.link_label.configure(text=str(error))
            return False
        return True

    def send(self, command: str) -> bool:
        try:
            payload = command.encode("ascii")
        except UnicodeEncodeError:
            self.append_log("命令只接受 ASCII 字符")
            return False
        if self.send_bytes(payload + b"\r\n"):
            self.append_log("> " + command)
            return True
        return False

    def send_command(self) -> None:
        command = self.command.get().strip()
        if command and self.send(command):
            self.command.delete(0, "end")

    def append_log(self, text: str) -> None:
        self.terminal.configure(state="normal")
        self.terminal.insert("end", text + "\n")
        line_count = int(self.terminal.index("end-1c").split(".")[0])
        if line_count > TERMINAL_LINES:
            self.terminal.delete("1.0", f"{line_count-TERMINAL_LINES+1}.0")
        self.terminal.see("end")
        self.terminal.configure(state="disabled")

    def handle(self, line: str) -> None:
        kind, fields = parse_record(line)
        self.records.append({**fields, "host_time":datetime.now().isoformat(timespec="milliseconds"),
                             "type":kind, "raw_line":line})
        self.logged_count += 1
        try:
            if kind == "TEL":
                self.update_telemetry(fields)
            elif kind == "SCAN":
                if fields.get("state") == "VALID":
                    self.samples.append((math.radians(int(fields["deg"])), int(fields["mm"])))
                    self.plot_dirty = True
            elif kind == "MODEL" and fields.get("valid") == "1":
                self.model = fields
                self.plot_dirty = True
            else:
                self.append_log(line)
        except (KeyError, ValueError):
            self.append_log("遥测字段无法解析 " + line)

    def update_telemetry(self, fields: dict[str, str]) -> None:
        tick = int(fields["ms"])
        if self.last_ms is not None:
            delta_ms = (tick-self.last_ms) & 0xFFFFFFFF
            if delta_ms > 5000:
                self.data.clear()
                self.samples.clear()
                self.model.clear()
                self.plot_seconds = 0.0
            else:
                self.plot_seconds += delta_ms / 1000
        self.last_ms = tick
        self.data.append((self.plot_seconds, int(fields["err"])/100,
                          int(fields["lp"])/10, int(fields["rp"])/10,
                          int(fields["lv"]), int(fields["rv"])))
        for cell, bit in zip(self.ir_cells, fields["ir"]):
            label = cell.cget("text").split()[0]
            cell.configure(text=f"{label}  {bit}", background="#20262c" if bit=="1" else "#f0f1ef",
                           foreground="white" if bit=="1" else "#20262c")
        state = fields["range_state"]
        distance = fields["range"] + " mm" if state == "VALID" else "·"
        self.range_label.configure(text=f"{fields['state']} · {state} · {distance}")
        self.plot_dirty = True

    def poll(self) -> None:
        if self.serial_port is not None:
            try:
                pending = min(self.serial_port.in_waiting, 4096)
                if pending:
                    for line in self.receiver.feed(self.serial_port.read(pending)):
                        self.handle(line)
            except (OSError, self.serial_error) as error:
                self.disconnect()
                self.link_label.configure(text=str(error))
        self.root.after(POLL_MS, self.poll)

    def redraw(self) -> None:
        if self.plot_dirty:
            for axis in (self.duty, self.speed, self.polar, self.plan):
                axis.clear()
            self.duty.set_title("Line error and motor request")
            self.duty.set_xlabel("Time [s]")
            self.duty.set_ylabel("Duty [%] / IR error × 5")
            self.speed.set_title("Encoder speed")
            self.speed.set_xlabel("Time [s]")
            self.speed.set_ylabel("Speed [mm/s]")
            self.polar.set_title("Ultrasonic sweep [mm]")
            self.polar.set_theta_zero_location("N")
            self.polar.set_thetamin(-75)
            self.polar.set_thetamax(75)
            self.plan.set_title("Estimated rectangle")
            self.plan.set_aspect("equal", adjustable="datalim")
            self.plan.set_xlabel("x [mm]")
            self.plan.set_ylabel("y [mm]")
            if self.data:
                seconds, error, left, right, left_speed, right_speed = zip(*self.data)
                self.duty.plot(seconds, left, label="Left")
                self.duty.plot(seconds, right, label="Right")
                self.duty.plot(seconds, [x*5 for x in error], label="IR × 5", alpha=0.75)
                self.duty.legend(loc="upper left", fontsize="small")
                self.speed.plot(seconds, left_speed, label="Left")
                self.speed.plot(seconds, right_speed, label="Right")
                self.speed.legend(loc="upper left", fontsize="small")
            if self.samples:
                angle, distance = zip(*self.samples)
                self.polar.scatter(angle, distance, s=12)
            if self.model:
                try:
                    x, y = rectangle(self.model)
                    self.plan.plot(x, y, "o-")
                    self.plan.annotate(f"{self.model['inliers']} inliers", (x[0], y[0]))
                except (KeyError, ValueError):
                    self.model.clear()
            self.canvas.draw_idle()
            self.plot_dirty = False
        self.root.after(REDRAW_MS, self.redraw)

    def export(self) -> None:
        if not self.records:
            self.messagebox.showinfo("导出 CSV", "当前没有串口数据。")
            return
        file_name = self.filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")])
        if not file_name:
            return
        try:
            write_csv(Path(file_name), list(self.records))
            self.link_label.configure(text=f"已导出 {len(self.records)} 行，共接收 {self.logged_count} 行")
        except OSError as error:
            self.messagebox.showerror("导出失败", str(error))


def main() -> None:
    import tkinter as tk

    root = tk.Tk()
    Monitor(root)
    root.mainloop()


if __name__ == "__main__":
    main()
