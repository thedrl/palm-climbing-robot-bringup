"""Tk view for passive actuator observation. No robot or serial commands."""
from collections import deque
import math
import time
import tkinter as tk
from tkinter import ttk, messagebox


class MonitorPanel:
    def __init__(self, parent, *, on_mark, on_recording, on_configure):
        self.on_configure = on_configure
        self.history = {u: deque(maxlen=300) for u in range(4)}
        self.keys = {}
        self.generations = {}
        self.variables = {}
        self.canvases = {}
        self.inputs = {}
        parent.columnconfigure(0, weight=1)
        ttk.Label(parent, text="Observe manual gripping — no automatic movement or Hold",
                  font=("Segoe UI", 11, "bold")).grid(row=0, column=0, sticky="w")
        bar = ttk.Frame(parent)
        bar.grid(row=1, column=0, sticky="ew", pady=5)
        self.recording = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="Record monitor samples", variable=self.recording,
                        command=lambda: on_recording(self.recording.get())).pack(side="left")
        ttk.Button(bar, text="Mark all positions / new trial", command=on_mark).pack(side="left", padx=8)
        ttk.Button(bar, text="Contact hint settings", command=self.toggle_settings).pack(side="left")
        self.log_status = tk.StringVar(value="Waiting for logger")
        self.log_label = ttk.Label(parent, textvariable=self.log_status, wraplength=1000)
        self.log_label.grid(row=2, column=0, sticky="w", pady=(0, 4))

        table = ttk.Frame(parent)
        table.grid(row=3, column=0, sticky="ew")
        headings = ("Actuator", "Motor A", "Encoder counts", "Δ since mark", "Counts / s", "Observation")
        for col, heading in enumerate(headings):
            ttk.Label(table, text=heading, font=("Segoe UI", 9, "bold")).grid(row=0, column=col, sticky="w", padx=8, pady=2)
        table.columnconfigure(5, weight=1)
        for unit in range(4):
            ttk.Label(table, text=f"u{unit}").grid(row=unit+1, column=0, padx=8, sticky="w")
            values = [tk.StringVar(value="—") for _ in range(5)]
            self.variables[unit] = values
            for col, variable in enumerate(values, 1):
                ttk.Label(table, textvariable=variable).grid(row=unit+1, column=col, sticky="w", padx=8, pady=3)

        plots = ttk.Frame(parent)
        plots.grid(row=4, column=0, sticky="ew", pady=5)
        for col in range(2):
            plots.columnconfigure(col, weight=1)
        for unit in range(4):
            canvas = tk.Canvas(plots, width=420, height=118, background="#f7f9fc", highlightthickness=1,
                               highlightbackground="#d4dce6")
            canvas.grid(row=unit//2, column=unit%2, sticky="ew", padx=3, pady=3)
            canvas.bind("<Configure>", lambda event, u=unit: self.draw(u, time.monotonic()))
            self.canvases[unit] = canvas
        ttk.Label(parent, text="Plots: last 60 s, current (blue) and encoder movement (orange). Gaps mean missing data. "
                  "Counts are not yet calibrated to measured travel. Contact candidates do not prove secure grip.",
                  wraplength=1000).grid(row=5, column=0, sticky="w")

        self.settings = ttk.LabelFrame(parent, text="Optional contact hints — display only", padding=8)
        ttk.Label(self.settings, text="Disabled until all four fields are set for an arm. Uses 0.5 s of low movement after observed approach. "
                  "Settings do not change motor power or current limits.", wraplength=950).grid(row=0, column=0, columnspan=7, sticky="w")
        for col, label in enumerate(("Arm", "Contact current A", "Inward command", "Min contact count", "Max contact count")):
            ttk.Label(self.settings, text=label).grid(row=1, column=col, padx=4, pady=3, sticky="w")
        for unit in range(4):
            values = [tk.StringVar() for _ in range(4)]
            values[1].set("Unset")
            self.inputs[unit] = values
            ttk.Label(self.settings, text=f"u{unit}").grid(row=unit+2, column=0)
            ttk.Entry(self.settings, textvariable=values[0], width=12).grid(row=unit+2, column=1, padx=4)
            ttk.Combobox(self.settings, textvariable=values[1], values=("Unset", "Forward", "Reverse"),
                         state="readonly", width=12).grid(row=unit+2, column=2, padx=4)
            for col in (2, 3):
                ttk.Entry(self.settings, textvariable=values[col], width=15).grid(row=unit+2, column=col+1, padx=4)
            ttk.Button(self.settings, text="Apply", command=lambda u=unit: self.apply(u)).grid(row=unit+2, column=5, padx=3, pady=2)
            ttk.Button(self.settings, text="Disable", command=lambda u=unit: self.disable(u)).grid(row=unit+2, column=6, padx=3)

    def toggle_settings(self):
        if self.settings.winfo_manager():
            self.settings.grid_remove()
        else:
            self.settings.grid(row=6, column=0, sticky="ew", pady=8)

    def apply(self, unit):
        values = [v.get().strip() for v in self.inputs[unit]]
        try:
            current = float(values[0])
            direction = {"Forward": 1, "Reverse": -1}[values[1]]
            low, high = int(values[2]), int(values[3])
            if not math.isfinite(current) or not 0 < current < 8 or not -(2**31) <= low <= high < 2**31:
                raise ValueError("Use a current threshold between 0 and 8 A and an ordered signed encoder-count range.")
            self.on_configure(unit, current_threshold_A=current, inward_direction=direction,
                              contact_encoder_min=low, contact_encoder_max=high)
        except (ValueError, KeyError) as exc:
            messagebox.showerror("Contact hint settings", str(exc) if isinstance(exc, ValueError) else "Choose the inward command direction.")

    def disable(self, unit):
        self.on_configure(unit)
        for i, variable in enumerate(self.inputs[unit]):
            variable.set("Unset" if i == 1 else "")

    def clear(self, unit=None):
        for u in range(4) if unit is None else (unit,):
            self.history[u].clear()
            self.keys.pop(u, None)
            self.generations.pop(u, None)

    @staticmethod
    def number(value, places=0):
        return "—" if value is None else f"{value:.{places}f}"

    def render(self, rows, log_status, logging_ok=True):
        now = time.monotonic()
        self.log_status.set(log_status)
        self.log_label.configure(foreground="#41536a" if logging_ok else "#b42318")
        for unit, row in rows.items():
            state = str(row.get("state", "WAITING"))
            reason = str(row.get("reason", ""))
            labels = {"MOVING": "Moving", "IDLE": "Idle", "COMMANDED_STILL": "Commanded, no movement",
                      "CONTACT_CANDIDATE": "Contact candidate", "AT_LIMIT": "Limit switch active",
                      "ENCODER_UNAVAILABLE": "Encoder unavailable", "FAULT": "Fault", "STALE": "Stale"}
            reasons = {"encoder_moving": "", "idle": "", "command_without_movement": "",
                       "waiting_for_telemetry": "waiting for readings", "encoder_unavailable": "needs new telemetry firmware",
                       "awaiting_verified_movement": "waiting for movement", "inward_movement_then_still_with_current_in_window": "check actual contact",
                       "telemetry_stale": "readings stopped", "startup_or_paused": "telemetry paused",
                       "encoder_status_invalid": "check encoder", "controller_status_fault": "controller warning",
                       "telemetry_read_fault": "read failed", "stop_not_confirmed": "Stop not confirmed"}
            label = labels.get(state, state.replace("_", " ").title())
            reason = reasons.get(reason, reason.replace("_", " "))
            if reason:
                label += " · " + reason
            fields = (self.number(row.get("current_A"), 2), self.number(row.get("encoder_ticks")),
                      self.number(row.get("from_start_ticks")), self.number(row.get("speed_ticks_s"), 1), label)
            for variable, value in zip(self.variables[unit], fields):
                variable.set(value)
            generation = row.get("generation")
            if not hasattr(self, "generations"):
                self.generations = {}
            if unit in self.generations and generation != self.generations[unit]:
                self.history[unit].clear()
                self.keys.pop(unit, None)
            self.generations[unit] = generation
            key = (row.get("sequence"), row.get("source_ms"), row.get("channel"))
            if key != self.keys.get(unit) and key[0] is not None:
                self.keys[unit] = key
                self.history[unit].append((now, row.get("current_A"), row.get("from_start_ticks")))
            while self.history[unit] and now-self.history[unit][0][0] > 60:
                self.history[unit].popleft()
            self.draw(unit, now)

    def draw(self, unit, now):
        canvas = self.canvases[unit]
        canvas.delete("all")
        width = max(200, canvas.winfo_width())
        left, right = 76, width-12
        canvas.create_text(8, 9, text=f"u{unit}", anchor="w", fill="#26364a", font=("TkDefaultFont", 9, "bold"))
        canvas.create_text(left, 9, text="−60 s", anchor="w", fill="#65758a")
        canvas.create_text(right, 9, text="now", anchor="e", fill="#65758a")
        points = list(self.history[unit])
        for index, (top, bottom, name, color) in enumerate(((24, 59, "A", "#2463b3"), (77, 111, "Δ counts", "#b65e16")), 1):
            values = [p[index] for p in points if p[index] is not None and math.isfinite(p[index])]
            lower, upper = min([0]+values), max([0]+values)
            minimum = .5 if index == 1 else 10
            if upper-lower < minimum:
                upper = lower+minimum
            canvas.create_text(6, top, text=f"{name} {upper:.1f}", anchor="nw", fill=color)
            canvas.create_text(6, bottom, text=f"{lower:.1f}", anchor="sw", fill=color)
            canvas.create_line(left, bottom, right, bottom, fill="#d4dce6")
            segment = []
            previous = None
            def finish():
                if len(segment) >= 4:
                    canvas.create_line(*segment, fill=color, width=2)
                elif len(segment) == 2:
                    x, y = segment
                    canvas.create_oval(x-1.5, y-1.5, x+1.5, y+1.5, fill=color, outline=color)
            for point in points:
                value = point[index]
                if value is None or not math.isfinite(value) or (previous is not None and point[0]-previous > 1.2):
                    finish()
                    segment = []
                if value is not None and math.isfinite(value):
                    x = left+(right-left)*max(0, 1-(now-point[0])/60)
                    y = bottom-(bottom-top)*(value-lower)/(upper-lower)
                    segment.extend((x, y))
                previous = point[0]
            finish()
