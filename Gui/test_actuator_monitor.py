import json
import unittest
from dataclasses import replace
from unittest.mock import patch

import actuator_live as live
from actuator_monitor import Config, Monitor


def frame(unit=0, seq=1, source=1000, ticks=100, enc_age=0, enc_status=0,
          limits=0, command=0, current=200, channel=1, state=1, ages=(0, 0, 0, 0, 0),
          error=0, received=10.0, version=2):
    values = (240, current, 300, 0, 0, 799, error, command, 60)
    suffix = (source, enc_age, ticks, enc_status, limits) if version == 2 else ()
    text = ','.join(map(str, ('ACT_LIVE', version, unit, seq, channel, state, *ages, *values, *suffix)))
    result = live.parse_sample(text, unit, received)
    assert result is not None, text
    return result


class ParserTests(unittest.TestCase):
    def test_v1_unchanged_and_v2_selected_metadata(self):
        one, two = frame(version=1), frame(ticks=-123, enc_age=99, limits=3)
        self.assertEqual(one.values, two.values)
        self.assertEqual(one.version, 1)
        self.assertIsNone(one.encoder_ticks)
        self.assertEqual((two.version, two.uptime_ms, two.encoder_age_ms, two.encoder_ticks,
                          two.encoder_status, two.limit_bits), (2, 1000, 99, -123, 0, 3))
        self.assertEqual(live.display_row(one, True, 10), live.display_row(two, True, 10))

    def test_v2_strict_ranges_and_field_count(self):
        base = 'ACT_LIVE,2,0,1,1,1,0,0,0,0,0,240,200,300,0,0,799,0,0,60,1000,0,100,0,0'
        self.assertIsNotNone(live.parse_sample(base, 0, 10))
        for index, invalid in ((20, -1), (20, 2**32), (21, -2), (22, 2**31),
                               (22, -2**31-1), (23, 256), (24, 4)):
            fields = base.split(','); fields[index] = str(invalid)
            self.assertIsNone(live.parse_sample(','.join(fields), 0, 10))
        for bad in (base+',0', ','.join(base.split(',')[:-1]), base.replace('ACT_LIVE,2,', 'ACT_LIVE,3,')):
            self.assertIsNone(live.parse_sample(bad, 0, 10))

    def test_fragmented_v2_reassembles_without_changing_v1_protocol(self):
        text = 'ACT_LIVE,2,0,1,1,1,0,0,0,0,0,240,200,300,0,0,799,0,0,60,1000,0,-100,2,0'
        pieces = [text[i:i+24] for i in range(0, len(text), 24)]
        store = live.TelemetryStore()
        with patch.object(live.time, 'monotonic', return_value=10):
            for i, part in enumerate(pieces):
                self.assertTrue(store.feed(0, f'ACT_PART,1,0,1,{i},{len(pieces)},0,{part}'))
        self.assertEqual(store.sample(0).encoder_ticks, -100)
        self.assertEqual(store.sample(0).started, 10)


class MonitorTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.monitor = Monitor(clock=lambda: self.now)

    def observe(self, **kwargs):
        kwargs.setdefault('received', self.now)
        return self.monitor.observe(frame(**kwargs))

    def contact(self, unit=0, **kwargs):
        settings = dict(current_threshold_A=2.5, inward_direction=1,
                        contact_encoder_min=90, contact_encoder_max=130)
        settings.update(kwargs)
        self.monitor.configure(unit, Config(**settings))

    def approach(self, **kwargs):
        self.observe(seq=1, source=1000, ticks=100, command=60, state=2, current=300, **kwargs)
        self.observe(seq=2, source=1200, ticks=110, command=60, state=2, current=300, **kwargs)
        self.observe(seq=3, source=1400, ticks=110, command=60, state=2, current=300, **kwargs)
        self.observe(seq=4, source=1600, ticks=110, command=60, state=2, current=300, **kwargs)
        return self.observe(seq=5, source=1800, ticks=110, command=60, state=2, current=300, **kwargs)

    def test_independent_four_arm_baselines_and_selected_current(self):
        for unit in range(4):
            row = self.observe(unit=unit, ticks=100*unit, channel=2 if unit==3 else 1)
            self.assertEqual(row['from_start_ticks'], 0)
        for unit in range(4):
            row = self.observe(unit=unit, seq=2, source=1200, ticks=100*unit+unit+1,
                               channel=2 if unit==3 else 1)
            self.assertEqual(row['from_start_ticks'], unit+1)
            self.assertEqual(row['current_A'], 3 if unit==3 else 2)
        self.assertEqual(set(self.monitor.rows({0,1,2,3}, self.now)), {0,1,2,3})

    def test_speed_uses_encoder_time_not_arrival_or_snapshot_time(self):
        self.observe(source=1000, enc_age=100, ticks=100)
        self.now += .01
        row = self.observe(seq=2, source=1400, enc_age=200, ticks=130)
        self.assertEqual(row['source_encoder_ms'], 1200)
        self.assertEqual(row['delta_ticks'], 30)
        self.assertAlmostEqual(row['speed_ticks_s'], 100)

    def test_duplicate_and_out_of_order_rejected(self):
        self.observe(seq=20, source=4000)
        for seq, source in ((20,4000), (19,3800), (21,3900)):
            self.assertIsNone(self.observe(seq=seq, source=source, ticks=900))
        row = self.observe(seq=21, source=4200, ticks=101)
        self.assertEqual(row['delta_ticks'], 1)

    def test_source_and_sequence_rollover(self):
        self.observe(seq=0xffffffff, source=0xffffff9b, ticks=100)
        row = self.observe(seq=0, source=99, ticks=110)
        self.assertEqual(row['source_ms'], 0x100000063)
        self.assertAlmostEqual(row['speed_ticks_s'], 50)
        self.assertEqual(row['generation'], 0)

    def test_reboot_reconnect_channel_and_mark_reset_baseline(self):
        self.observe(seq=20, source=9000, ticks=500)
        row = self.observe(seq=1, source=100, ticks=10)
        self.assertEqual(row['reset_reason'], 'firmware_reboot')
        self.assertEqual(row['generation'], 1)
        self.assertIsNone(row['speed_ticks_s'])
        row = self.observe(seq=2, source=300, ticks=200, channel=2)
        self.assertEqual((row['reset_reason'],row['from_start_ticks'],row['generation']), ('channel_changed',0,2))
        self.monitor.reset(0)
        row = self.observe(seq=1, source=500, ticks=500)
        self.assertEqual((row['from_start_ticks'],row['generation']), (0,3))
        self.monitor.reset()
        self.assertEqual(self.monitor.snapshot(0)['generation'], 4)

    def test_discontinuity_and_source_gap_do_not_create_false_speed(self):
        self.observe(ticks=100)
        row = self.observe(seq=2, source=1200, ticks=100000)
        self.assertEqual(row['reset_reason'], 'encoder_discontinuity')
        self.assertEqual((row['from_start_ticks'],row['generation']), (0,1))
        self.assertIsNone(row['speed_ticks_s'])
        row = self.observe(seq=3, source=5000, ticks=100001)
        self.assertEqual(row['reset_reason'], 'source_gap')
        self.assertIsNone(row['speed_ticks_s'])

    def test_same_encoder_sample_has_no_fabricated_velocity(self):
        self.observe(source=1000, enc_age=0, ticks=100)
        row = self.observe(seq=2, source=1100, enc_age=100, ticks=100)
        self.assertIsNone(row['delta_ticks'])
        self.assertIsNone(row['speed_ticks_s'])
        row = self.observe(seq=3, source=1200, enc_age=200, ticks=101)
        self.assertEqual(row['reset_reason'], 'encoder_discontinuity')

    def test_encoder_sample_out_of_order(self):
        self.observe(source=1000, enc_age=0, ticks=100)
        row = self.observe(seq=2, source=1100, enc_age=200, ticks=101)
        self.assertEqual(row['state'], 'STALE')
        self.assertIsNone(row['speed_ticks_s'])

    def test_v1_encoder_unavailable_still_displays_fresh_current(self):
        row = self.observe(version=1)
        self.assertEqual(row['state'], 'ENCODER_UNAVAILABLE')
        self.assertEqual(row['current_A'], 2)
        self.assertIsNone(row['encoder_ticks'])

    def test_stale_and_disconnect_hide_sensor_values(self):
        self.observe()
        for row in (self.monitor.snapshot(0, True, 10.601), self.monitor.snapshot(0, False, 10)):
            self.assertEqual(row['state'], 'STALE')
            for key in ('current_A','encoder_ticks','speed_ticks_s','delta_ticks','from_start_ticks'):
                self.assertIsNone(row[key])
            self.assertEqual(row['source_ms'],1000)

    def test_snapshot_includes_sensor_age_and_status_age(self):
        for overrides in ({'ages':(0,500,0,0,0)}, {'enc_age':500}, {'ages':(0,0,0,0,500)}):
            self.monitor.reset()
            self.observe(**overrides)
            row = self.monitor.snapshot(0, True, 10.2)
            self.assertEqual(row['state'], 'STALE')
            self.assertIsNone(row['current_A'])
            self.assertIsNone(row['encoder_ticks'])

    def test_all_four_can_become_stale_independently(self):
        for unit in range(4): self.observe(unit=unit, received=10+unit*.1)
        rows = self.monitor.rows({0,1,2,3}, 10.75)
        self.assertEqual([rows[u]['state'] for u in range(4)], ['STALE','STALE','IDLE','IDLE'])

    def test_state_faults_warnings_and_encoder_transport_failure(self):
        cases = [({'state':4},'FAULT'), ({'state':5},'FAULT'), ({'error':0x10},'FAULT'),
                 ({'error':0x03000000},'IDLE'), ({'enc_status':0x80,'enc_age':-1},'FAULT'),
                 ({'enc_status':1,'enc_age':-1},'FAULT'), ({'enc_status':255,'enc_age':-1},'ENCODER_UNAVAILABLE'),
                 ({'ages':(0,0,0,0,-1)},'STALE'), ({'state':0},'STALE'), ({'state':3},'STALE')]
        for kwargs, state in cases:
            self.monitor.reset()
            self.assertEqual(self.observe(**kwargs)['state'], state, kwargs)

    def test_moving_commanded_still_and_idle(self):
        self.assertEqual(self.observe()['state'], 'IDLE')
        self.assertEqual(self.observe(seq=2, source=1200,ticks=110)['state'], 'MOVING')
        self.assertEqual(self.observe(seq=3, source=1400,ticks=110,command=60,state=2)['state'], 'COMMANDED_STILL')
        self.assertEqual(self.observe(seq=4, source=1600,ticks=110)['state'], 'IDLE')

    def test_contact_disabled_by_default_and_partial_config(self):
        self.assertEqual(self.approach()['state'], 'COMMANDED_STILL')
        self.monitor.configure(0,Config(current_threshold_A=2.5,inward_direction=1))
        self.assertEqual(self.approach()['state'], 'COMMANDED_STILL')

    def test_contact_requires_prior_movement_then_dwell(self):
        self.contact()
        row = self.approach()
        self.assertEqual(row['state'],'CONTACT_CANDIDATE')
        self.monitor.reset()
        for seq in range(1,8):
            row = self.observe(seq=seq,source=seq*200,ticks=110,command=60,state=2,current=300)
        self.assertEqual(row['state'],'COMMANDED_STILL')

    def test_contact_window_limits_direction_current_and_startup_gate(self):
        cases=[{'contact_encoder_min':111}, {'contact_encoder_max':109},
               {'inward_direction':-1}, {'current_threshold_A':3.1}]
        for config in cases:
            self.monitor.reset();self.contact(**config)
            self.assertNotEqual(self.approach()['state'],'CONTACT_CANDIDATE')
        for overrides in ({'limits':1},{'limits':2},{'limits':3}):
            self.monitor.reset();self.contact()
            self.assertNotEqual(self.approach(**overrides)['state'],'CONTACT_CANDIDATE')
        self.monitor.reset();self.contact()
        self.approach()
        row=self.observe(seq=6,source=2000,ticks=110,command=60,state=0,current=300)
        self.assertEqual(row['state'],'STALE')

    def test_contact_current_and_error_freshness(self):
        for kwargs in ({'ages':(0,601,0,0,0)}, {'ages':(0,0,0,0,601)},
                       {'error':0x10}, {'enc_status':4}, {'enc_age':601}):
            self.monitor.reset();self.contact();self.approach()
            row=self.observe(seq=6,source=2000,ticks=110,command=60,state=2,current=300,**kwargs)
            self.assertNotEqual(row['state'],'CONTACT_CANDIDATE')

    def test_contact_does_not_continue_across_stale_gap_or_direction_reversal(self):
        self.contact();self.approach()
        row=self.observe(seq=6,source=2600,ticks=110,command=60,state=2,current=300)
        self.assertEqual(row['state'],'COMMANDED_STILL')
        row=self.observe(seq=7,source=2800,ticks=110,command=-60,state=2,current=300)
        self.assertEqual(row['state'],'COMMANDED_STILL')
        row=self.observe(seq=8,source=3000,ticks=110,command=60,state=2,current=300)
        self.assertEqual(row['state'],'COMMANDED_STILL')

    def test_encoder_sign_reversal_cancels_contact_evidence(self):
        self.contact()
        self.observe(seq=1,source=1000,ticks=100,command=60,state=2,current=300)
        self.observe(seq=2,source=1200,ticks=110,command=60,state=2,current=300)
        self.observe(seq=3,source=1400,ticks=109,command=60,state=2,current=300)
        for seq in range(4,8):
            row=self.observe(seq=seq,source=800+seq*200,ticks=109,command=60,state=2,current=300)
        self.assertEqual(row['state'],'COMMANDED_STILL')

    def test_negative_encoder_sign_can_be_learned_without_assuming_wiring(self):
        self.contact()
        self.observe(seq=1,source=1000,ticks=120,command=60,state=2,current=300)
        self.observe(seq=2,source=1200,ticks=110,command=60,state=2,current=300)
        for seq in range(3,6):
            row=self.observe(seq=seq,source=800+seq*200,ticks=110,command=60,state=2,current=300)
        self.assertEqual(row['state'],'CONTACT_CANDIDATE')

    def test_one_high_current_spike_after_long_stall_is_not_contact(self):
        self.contact()
        for seq, source, ticks in ((1,1000,100),(2,1200,110),(3,1400,110),(4,1600,110),(5,1800,110)):
            self.observe(seq=seq, source=source, ticks=ticks, command=60, state=2, current=100)
        row=self.observe(seq=6,source=2000,ticks=110,command=60,state=2,current=300)
        self.assertEqual(row['state'],'COMMANDED_STILL')
        self.assertEqual(row['current_source_ms'],2000)
        for seq in (7,8):
            row=self.observe(seq=seq,source=800+seq*200,ticks=110,command=60,state=2,current=300)
            self.assertNotEqual(row['state'],'CONTACT_CANDIDATE')
        row=self.observe(seq=9,source=2600,ticks=110,command=60,state=2,current=300)
        self.assertEqual(row['state'],'CONTACT_CANDIDATE')

    def test_cached_current_read_does_not_accumulate_contact_time(self):
        self.contact()
        self.observe(seq=1,source=1000,ticks=100,command=60,state=2,current=300)
        self.observe(seq=2,source=1200,ticks=110,command=60,state=2,current=300)
        for seq, source in ((3,1400),(4,1600),(5,1800)):
            row=self.observe(seq=seq,source=source,ticks=110,command=60,state=2,current=300,
                             ages=(0,source-1200,0,0,0))
            self.assertNotEqual(row['state'],'CONTACT_CANDIDATE')

    def test_low_current_resets_persistence_window(self):
        self.contact();self.approach()
        self.observe(seq=6,source=2000,ticks=110,command=60,state=2,current=100)
        row=self.observe(seq=7,source=2200,ticks=110,command=60,state=2,current=300)
        self.assertEqual(row['state'],'COMMANDED_STILL')

    def test_current_and_still_intervals_must_overlap(self):
        self.contact()
        for seq, source, ticks in ((1,1000,100),(2,1200,105),(3,1400,110),(4,1600,115)):
            self.observe(seq=seq,source=source,ticks=ticks,command=60,state=2,current=300)
        for seq, source in ((5,1800),(6,2000),(7,2200)):
            row=self.observe(seq=seq,source=source,ticks=115,command=60,state=2,current=300,
                             ages=(0,source-1600,0,0,0))
            self.assertNotEqual(row['state'],'CONTACT_CANDIDATE')

    def test_current_out_of_order_does_not_preserve_candidate(self):
        self.contact();self.approach()
        row=self.observe(seq=6,source=1900,ticks=110,command=60,state=2,current=300,ages=(0,200,0,0,0))
        self.assertEqual(row['state'],'STALE')
        self.assertEqual(row['reason'],'current_sample_out_of_order')
        self.assertIsNone(row['current_A'])

    def test_limit_and_stale_observations_are_explicit(self):
        for bit, reason in ((1,'forward_limit'),(2,'reverse_limit'),(3,'both_limits')):
            self.monitor.reset()
            row=self.observe(limits=bit)
            self.assertEqual((row['state'],row['reason']),('AT_LIMIT',reason))
        self.monitor.reset()
        row=self.observe(ages=(0,0,0,0,601))
        self.assertEqual(row['state'],'STALE')
        self.assertIsNone(row['current_A'])
        self.assertIsNone(row['encoder_ticks'])
        self.assertFalse(row['current_fresh'])
        self.assertFalse(row['encoder_fresh'])

    def test_first_command_interval_cannot_supply_approach_evidence(self):
        self.contact()
        self.observe(seq=1,source=1000,ticks=100,command=0,state=1,current=300)
        self.observe(seq=2,source=1200,ticks=110,command=60,state=2,current=300)
        for seq in range(3,8):
            row=self.observe(seq=seq,source=800+seq*200,ticks=110,command=60,state=2,current=300)
        self.assertEqual(row['state'],'COMMANDED_STILL')
        # Movement between two already-inward samples supplies valid evidence.
        self.observe(seq=8,source=2400,ticks=115,command=60,state=2,current=300)
        for seq in range(9,12):
            row=self.observe(seq=seq,source=800+seq*200,ticks=115,command=60,state=2,current=300)
        self.assertEqual(row['state'],'CONTACT_CANDIDATE')

    def test_reentry_after_limit_cannot_count_transition_interval(self):
        self.contact()
        self.observe(seq=1,source=1000,ticks=100,command=60,state=2,current=300,limits=1)
        self.observe(seq=2,source=1200,ticks=110,command=60,state=2,current=300)
        for seq in range(3,8):
            row=self.observe(seq=seq,source=800+seq*200,ticks=110,command=60,state=2,current=300)
        self.assertEqual(row['state'],'COMMANDED_STILL')

    def test_known_encoder_frame_changes_invalidate_contact_until_reconfigured(self):
        changes=[({'seq':21,'source':4200,'ticks':110,'channel':2},'channel_changed'),
                 ({'seq':1,'source':100,'ticks':110},'firmware_reboot'),
                 ({'seq':21,'source':4200,'ticks':100000},'encoder_discontinuity')]
        for changed, reason in changes:
            self.contact()
            self.observe(seq=20,source=4000,ticks=100,command=60,state=2,current=300)
            row=self.observe(command=60,state=2,current=300,**changed)
            self.assertFalse(row['contact_enabled'])
            self.assertEqual(row['contact_disabled_reason'],reason)
            for n in range(1,5):
                row=self.observe(seq=changed['seq']+n,source=changed['source']+200*n,
                                 ticks=changed['ticks'],channel=changed.get('channel',1),
                                 command=60,state=2,current=300)
                self.assertFalse(row['contact_enabled'])
            self.monitor.reset()  # Marking positions cannot re-enable an invalid window.
            self.assertFalse(self.observe()['contact_enabled'])
            self.contact()
            self.assertTrue(self.observe()['contact_enabled'])

    def test_rows_are_json_safe_and_detached(self):
        row=self.observe()
        json.dumps(row, allow_nan=False)
        row['state']='BAD'
        self.assertEqual(self.monitor.snapshot(0)['state'],'IDLE')
        snapshot=self.monitor.snapshot(0);snapshot['current_A']=900
        self.assertEqual(self.monitor.snapshot(0)['current_A'],2)

    def test_config_rejects_invalid_thresholds_windows_and_bounds(self):
        for kwargs in ({'current_threshold_A':0},{'current_threshold_A':float('nan')},
                       {'inward_direction':0},{'contact_encoder_min':3,'contact_encoder_max':2},
                       {'contact_encoder_max':2**31},{'still_ms':0},{'fresh_ms':-1},
                       {'max_speed_ticks_s':float('inf')},{'min_progress_ticks':1.5}):
            with self.assertRaises(ValueError): Config(**kwargs)


if __name__ == '__main__':
    unittest.main()
