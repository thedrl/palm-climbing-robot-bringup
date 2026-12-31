"""Unit and integration tests for Latch-Hold Climbing Mode (no hardware access)."""

import copy
import importlib.util
from pathlib import Path
import queue
import sys
import threading
import types
import unittest
from unittest.mock import Mock, patch


GUI_DIR = Path(__file__).resolve().parent
if str(GUI_DIR) not in sys.path:
    sys.path.insert(0, str(GUI_DIR))

import actuator_hold_live as hold_live  # noqa: E402

spec = importlib.util.spec_from_file_location("hold_gui_test", GUI_DIR / "climber_gui.py")
gui = importlib.util.module_from_spec(spec)
with patch("serial.Serial", side_effect=AssertionError("Hardware access forbidden in tests")):
    spec.loader.exec_module(gui)


class Var:
    def __init__(self, value=None):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


def hold_record(
    unit=0,
    seq=12,
    state=1,
    mode=1,
    reason=0,
    origin=500,
    target=500,
    slip=0,
    target_cA=200,
    pwm=30,
    hold_ms=5000,
    peak_cA=240,
    enc_sign=1,
):
    return ",".join(
        map(
            str,
            (
                "HOLD_LIVE",
                1,
                unit,
                seq,
                state,
                mode,
                reason,
                origin,
                target,
                slip,
                target_cA,
                pwm,
                hold_ms,
                peak_cA,
                enc_sign,
            ),
        )
    )


def hold_pieces(text, unit=0, seq=12, age=0):
    frags = [text[i : i + 24] for i in range(0, len(text), 24)]
    return [
        f"HOLD_PART,1,{unit},{seq},{i},{len(frags)},{age},{part}"
        for i, part in enumerate(frags)
    ]


class HoldTelemetryTests(unittest.TestCase):
    def setUp(self):
        self.store = hold_live.TelemetryStore()

    def feed(self, lines, now=100.0, unit=0):
        with patch.object(hold_live.time, "monotonic", return_value=now):
            for line in lines:
                self.assertTrue(self.store.feed(unit, line))

    def test_fragment_reassembly_and_display(self):
        self.feed(hold_pieces(hold_record(unit=2, mode=1, pwm=30, peak_cA=245, slip=3, hold_ms=65000), unit=2), unit=2)
        rows = self.store.rows({2}, now=100.0)
        self.assertEqual(rows[2], ("Hold (Pos)", "23.6%", "2.45 A", "+3", "1:05", False))
        self.assertEqual(rows[0][0], "Disconnected")
        self.assertEqual(self.store.active_units({0, 2}, now=100.0), [2])

    def test_thermal_warning_and_fault_display(self):
        self.feed(hold_pieces(hold_record(unit=1, mode=2, target_cA=400, peak_cA=390, hold_ms=35000), unit=1), unit=1)
        row = self.store.rows({1}, now=100.0)[1]
        self.assertTrue(row[5])
        self.assertIn("Hold (4.00 A)", row[0])

        self.feed(hold_pieces(hold_record(unit=1, seq=13, state=2, reason=6, pwm=0, peak_cA=610), unit=1, seq=13), unit=1)
        fault_row = self.store.rows({1}, now=100.0)[1]
        self.assertEqual(fault_row[0], "FAULT: current_trip")
        self.assertEqual(self.store.active_units({1}, now=100.0), [])

    def test_stale_and_invalid_rejected(self):
        self.feed(hold_pieces(hold_record()))
        self.assertEqual(self.store.rows({0}, now=101.0)[0][0], "Stale")
        self.assertEqual(self.store.active_units({0}, now=101.0), [])

        for bad in (
            hold_record(unit=1),
            hold_record(state=9),
            hold_record(mode=3),
            hold_record(pwm=61),
            hold_record(target_cA=800),
            hold_record(enc_sign=0),
        ):
            self.store.clear()
            self.feed(hold_pieces(bad))
            self.assertIsNone(self.store.sample(0))


class SupervisorHoldRoutingTests(unittest.TestCase):
    def setUp(self):
        self.units = [types.SimpleNamespace(index=i, label=f"u{i}", send=Mock()) for i in range(4)]

    def test_wstop_and_hold_routing(self):
        gui.sup.handle_supervisor_command(self.units, "wstop")
        for u in self.units:
            u.send.assert_called_once_with("wstop")
            u.send.reset_mock()

        gui.sup.handle_supervisor_command(self.units, "act1 hold pos 60 600 250")
        self.units[1].send.assert_called_once_with("act hold pos 60 600 250")
        for i in (0, 2, 3):
            self.units[i].send.assert_not_called()

        self.units[1].send.reset_mock()
        gui.sup.handle_supervisor_command(self.units, "act hold stop")
        for u in self.units:
            u.send.assert_called_once_with("act hold stop")


class LatchHoldControllerTests(unittest.TestCase):
    def setUp(self):
        guard = patch.object(gui.sup.serial, "Serial", side_effect=AssertionError("Hardware access forbidden in tests"))
        guard.start()
        self.addCleanup(guard.stop)
        available = patch.object(gui, "PYGAME_AVAILABLE", True)
        available.start()
        self.addCleanup(available.stop)

        self.app = a = gui.ClimberGUI.__new__(gui.ClimberGUI)
        a.root = Mock()
        a.root.after.return_value = "test-timer"
        a.units = [
            gui.sup.Unit(
                index=i,
                port=f"mock:{i}",
                serial_port=types.SimpleNamespace(is_open=True),
                stop_reader=threading.Event(),
                reader_thread=Mock(),
                identified=True,
            )
            for i in range(4)
        ]
        a.output_queue = queue.Queue()
        a.controller = Mock(joystick=object())
        a.controller_enabled = Var(True)
        a.control_notice_var = Var("")
        a.controller_status_var = Var("Connected")
        a.selected_actuator_var = Var("None selected")
        a.telemetry_var = Var()
        a.current_speed_var = Var()
        a.speed_increment_var = Var("50")
        a.max_wheel_speed_var = Var("600")
        a.current_wheel_speed = 500.0
        a.mapping = copy.deepcopy(gui.DEFAULT_MAPPING)
        for button, action in enumerate(gui.controls.ACTIONS):
            gui.controls.set_binding(a.mapping, action, button)
        a.selected_actuator = None
        a.selected_actuators = ()
        a.awaiting_learn = None
        a._learner = None
        a.prev_buttons = []
        a._previous_actions = {}
        a._input_snapshot = ([0.0, 0.0, -1.0, 0.0, 0.0, -1.0], [False] * 16, [(0, 0)])
        a.last_wheel_rpm_sent = 0.0
        a._active_actuator_pulse = None
        a._controller_wait_for_release = False
        a._closing = False
        a._controller_after_id = None
        a._run_silent = Mock(return_value=True)
        a._log_event = Mock()
        a.map_value_vars = {}
        a.live_store = gui.live.TelemetryStore()
        a.act_store = gui.act_live.TelemetryStore()
        a.hold_store = hold_live.TelemetryStore()
        a.status_var = Var("Connected")
        a.connect_btn = Mock()
        a.disconnect_btn = Mock()
        a.latch_hold_mode = Var(True)
        a.hold_mode_var = Var("pos")
        a.hold_target_a_var = Var("2.00")
        a.hold_trip_a_var = Var("6.00")
        a.hold_max_power_var = Var("60")
        a.hold_max_travel_var = Var("250")

    def tick(self, *pressed, axes=None, hat=(0, 0)):
        if axes is None:
            axes = [0.0, 0.0, -1.0, 0.0, 0.0, -1.0]
        self.app.controller.poll.return_value = (axes, [i in pressed for i in range(16)], [hat])
        self.app._controller_tick()

    def commands(self):
        return [call.args[0] for call in self.app._run_silent.call_args_list]

    def test_latch_hold_pair_by_pair_without_zero_drop_and_wheel_wstop(self):
        # Select pair 0+2 (button 11), clamp FWD (button 4), release -> latches hold!
        self.tick(11)
        self.tick()
        self.tick(4)
        self.tick(4)
        self.tick()
        self.assertEqual(
            self.commands(),
            ["act0 fwd", "act2 fwd", "act0 hold pos 60 600 250", "act2 hold pos 60 600 250"],
        )

        # Switch to pair 1+3 (button 12) -> must NOT send stop; clamp & latch in Current Hold.
        self.app._run_silent.reset_mock()
        self.app.hold_mode_var.set("cur")
        self.app.hold_target_a_var.set("2.50")
        self.tick(12)
        self.tick()
        self.assertEqual(self.commands(), [])
        self.tick(4)
        self.tick()
        self.assertEqual(
            self.commands(),
            ["act1 fwd", "act3 fwd", "act1 hold cur 250 60 600 250", "act3 hold cur 250 60 600 250"],
        )

        # Drive wheels FWD (button 6), release -> sends ONLY wstop (never stop)!
        self.app._run_silent.reset_mock()
        self.tick(6)
        self.tick()
        self.assertEqual(self.commands(), ["all 500.0", "wstop"])

        # Retract REV (button 5) on pair 1+3, release -> stops only pair 1+3, leaving 0+2 holding!
        self.app._run_silent.reset_mock()
        self.tick(5)
        self.tick()
        self.assertEqual(self.commands(), ["act1 rev", "act3 rev", "act1 stop", "act3 stop"])

        # Dedicated Stop button (button 10) still sends global stop!
        self.app._run_silent.reset_mock()
        self.tick(10)
        self.assertEqual(self.commands(), ["stop"])
        self.assertFalse(self.app.controller_enabled.get())

    def test_off_mode_preserves_legacy_stop_behavior(self):
        self.app.latch_hold_mode.set(False)
        self.tick(11)
        self.tick()
        self.tick(4)
        self.tick()
        self.assertEqual(self.commands(), ["act0 fwd", "act2 fwd", "stop"])

    def test_disconnect_prompt_when_holding(self):
        with patch.object(hold_live.time, "monotonic", return_value=100.0):
            for line in hold_pieces(hold_record(unit=0, state=1), unit=0):
                self.app.hold_store.feed(0, line)
        with patch.object(hold_live.time, "monotonic", return_value=100.0):
            # Cancel keeps ports open and sends nothing.
            with patch.object(gui.messagebox, "askyesnocancel", return_value=None):
                self.assertFalse(self.app._disconnect(prompt_if_holding=True))
                self.assertEqual(len(self.app.units), 4)
                self.assertEqual(self.commands(), [])

            # No disconnects USB while keeping holds alive locally (no "stop" sent!).
            with patch.object(gui.messagebox, "askyesnocancel", return_value=False):
                self.assertTrue(self.app._disconnect(prompt_if_holding=True))
                self.assertEqual(self.app.units, [])
                self.assertEqual(self.commands(), [])


if __name__ == "__main__":
    unittest.main()
