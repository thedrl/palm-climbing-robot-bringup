"""Monitor integration uses synthetic packets; never opens a serial port."""
import queue
import threading
import time
import unittest
from unittest.mock import Mock, patch
from collections import deque

import climber_gui5 as gui


def fragments(unit, sequence, source, encoder, current=100, command=40):
    text = ','.join(map(str, ('ACT_LIVE', 2, unit, sequence, 1, 2,
        0, 0, 0, 0, 0, 240, current, 0, 10000, 0, 799, 0x03000000, command, 60,
        source, 0, encoder, 0, 0)))
    parts = [text[i:i+24] for i in range(0, len(text), 24)]
    return [f'ACT_PART,1,{unit},{sequence},{i},{len(parts)},0,{part}' for i, part in enumerate(parts)]


class MonitorGuiTests(unittest.TestCase):
    def app(self):
        app = gui.ClimberGUI.__new__(gui.ClimberGUI)
        app.act_store = gui.act_live.TelemetryStore()
        app.live_store = Mock()
        app.act_monitor = gui.act_monitor.Monitor()
        app._monitor_dispatch_lock = threading.RLock()
        app._monitor_recording = True
        app._monitor_trial = 0
        app._monitor_error_units = set()
        app.session_log = Mock()
        app.monitor_panel = Mock()
        app.output_queue = queue.Queue()
        app._run_silent = Mock()
        app._run = Mock()
        return app

    def feed(self, app, unit, seq, source, encoder):
        for line in fragments(unit, seq, source, encoder):
            self.assertTrue(app._feed_live(unit, line))

    def monitor_records(self, app):
        return [call.kwargs for call in app.session_log.record.call_args_list
                if call.args == ('actuator_monitor',)]

    def test_four_units_each_publish_once_per_snapshot_with_source_time(self):
        app = self.app()
        for unit in range(4):
            self.feed(app, unit, 1, 1000, unit*100)
            self.feed(app, unit, 2, 1200, unit*100+10)
        records = self.monitor_records(app)
        self.assertEqual(len(records), 8)
        self.assertEqual({r['unit'] for r in records}, set(range(4)))
        for record in records:
            self.assertIn('sample_sequence', record)
            self.assertNotIn('sequence', record)  # logger owns the outer sequence
            self.assertEqual(record['trial'], 0)
            self.assertEqual(record['current_A'], 1.0)
        moving = [r for r in records if r['sample_sequence'] == 2]
        self.assertTrue(all(r['encoder_ticks'] == r['unit']*100+10 for r in moving))
        self.assertTrue(all(r['speed_ticks_s'] == 50 for r in moving))
        app._run.assert_not_called()
        app._run_silent.assert_not_called()
        app.live_store.feed.assert_not_called()

    def test_replayed_frame_is_not_logged_as_new_movement(self):
        app = self.app()
        self.feed(app, 0, 1, 1000, 10)
        self.feed(app, 0, 1, 1000, 10)
        self.assertEqual(len(self.monitor_records(app)), 1)

    def test_paused_monitor_recording_keeps_raw_history_and_live_processing(self):
        app = self.app()
        app._set_monitor_recording(False)
        self.feed(app, 2, 1, 1000, 10)
        self.assertFalse(self.monitor_records(app))
        self.assertTrue(any(c.args == ('serial_receive',) for c in app.session_log.record.call_args_list))
        self.assertEqual(app.act_monitor.snapshot(2, True, time.monotonic())['encoder_ticks'], 10)
        app._run_silent.assert_not_called()

    def test_mark_and_hint_settings_only_change_host_observation(self):
        app = self.app()
        self.feed(app, 0, 1, 1000, 10)
        app._mark_actuator_monitor()
        self.assertEqual(app._monitor_trial, 1)
        app.monitor_panel.clear.assert_called_with()
        self.feed(app, 0, 2, 1200, 20)
        self.assertEqual(self.monitor_records(app)[-1]['from_start_ticks'], 0)
        app._configure_actuator_monitor(0, current_threshold_A=2.0, inward_direction=-1,
                                       contact_encoder_min=-100, contact_encoder_max=100)
        app._configure_actuator_monitor(0)
        app._run.assert_not_called()
        app._run_silent.assert_not_called()

    def test_mark_does_not_consume_cached_sample_from_partial_frame(self):
        app = self.app()
        self.feed(app, 0, 1, 1000, 10)
        app._mark_actuator_monitor()
        packet = fragments(0, 2, 1200, 90)
        app._feed_live(0, packet[0])
        self.assertEqual(len(self.monitor_records(app)), 1)
        for line in packet[1:]:
            app._feed_live(0, line)
        self.assertEqual(self.monitor_records(app)[-1]['from_start_ticks'], 0)
        self.assertEqual(self.monitor_records(app)[-1]['encoder_ticks'], 90)

    def test_counter_changing_commands_invalidate_only_targeted_contact_windows(self):
        from types import SimpleNamespace
        cases = [('act enc reset', [0,1,2,3]), ('act1 encoder reset', [1]),
                 ('u2 act center', [2]), ('start3', [3]), ('start u1', [1]),
                 ('broadcast act use m2', [0,1,2,3]), ('act 2 center', [2]),
                 ('act all center', [0,1,2,3]), ('act fwd', []), ('w1 100', [])]
        for command, expected in cases:
            app = self.app()
            app.units = [SimpleNamespace(index=u) for u in range(4)]
            app._configure_actuator_monitor = Mock()
            app._invalidate_monitor_for_command(command)
            self.assertEqual([c.args[0] for c in app._configure_actuator_monitor.call_args_list], expected, command)
            app._run_silent.assert_not_called()

    def test_reference_bookkeeping_failure_does_not_block_stop_dispatch(self):
        from types import SimpleNamespace
        app = self.app()
        app.units = [SimpleNamespace(index=0), SimpleNamespace(index=1)]
        app._invalidate_monitor_for_command = Mock(side_effect=ValueError('synthetic failure'))
        with patch.object(gui.sup, 'handle_supervisor_command') as dispatch:
            self.assertTrue(gui.ClimberGUI._run_silent(app, 'stop'))
            self.assertEqual(dispatch.call_count, 2)

    def test_failed_observer_cannot_interrupt_serial_reader(self):
        app = self.app()
        app.act_monitor.observe = Mock(side_effect=ValueError('synthetic failure'))
        self.feed(app, 0, 1, 1000, 10)
        self.feed(app, 0, 2, 1200, 20)
        self.assertEqual(app.output_queue.qsize(), 1)
        app._run_silent.assert_not_called()

    def test_plot_history_is_bounded_and_missing_values_display_as_missing(self):
        panel = gui.monitor_view.MonitorPanel.__new__(gui.monitor_view.MonitorPanel)
        panel.history = {u: deque(maxlen=300) for u in range(4)}
        panel.keys = {}
        panel.variables = {u: [Mock() for _ in range(5)] for u in range(4)}
        panel.log_status = Mock()
        panel.log_label = Mock()
        panel.draw = Mock()
        with patch.object(gui.monitor_view.time, 'monotonic', return_value=100):
            for seq in range(400):
                panel.render({0: {'sequence':seq, 'source_ms':seq*200, 'channel':1,
                                  'current_A':1.25, 'encoder_ticks':seq, 'from_start_ticks':seq,
                                  'speed_ticks_s':5.0, 'state':'MOVING'}}, 'recording')
            self.assertEqual(len(panel.history[0]), 300)
            panel.render({0: {'sequence':400, 'source_ms':80000, 'channel':1, 'state':'STALE'}}, 'failed', False)
        panel.variables[0][0].set.assert_called_with('—')
        panel.variables[0][-1].set.assert_called_with('Stale')
        panel.log_label.configure.assert_called_with(foreground='#b42318')


if __name__ == '__main__':
    unittest.main()
