"""Unit tests for the shared FragmentedTelemetryStore module."""
from dataclasses import dataclass, replace
import unittest

from telemetry_store import FragmentedTelemetryStore


@dataclass(frozen=True)
class DummySample:
    unit: int
    sequence: int
    payload: str
    received: float
    started: float = 0.0


def parse_dummy(text: str, unit: int, received: float) -> DummySample | None:
    marker = text.find("DUMMY,")
    if marker < 0:
        return None
    parts = text[marker:].split(",", 3)
    if len(parts) != 4:
        return None
    board, seq = int(parts[1]), int(parts[2])
    if board != unit:
        return None
    return DummySample(board, seq, parts[3], received)


def make_parts(prefix: str, payload: str, unit: int = 0, seq: int = 1, age_ms: int = 0):
    chunks = [payload[i : i + 24] for i in range(0, len(payload), 24)]
    return [
        f"{prefix},1,{unit},{seq},{i},{len(chunks)},{age_ms},{chunk}"
        for i, chunk in enumerate(chunks)
    ]


class FragmentedTelemetryStoreTests(unittest.TestCase):
    def _make_store(self, *, raw_prefix=None, on_publish=None, now_ref=None):
        now_ref = now_ref if now_ref is not None else [100.0]
        return (
            FragmentedTelemetryStore(
                part_prefix="TST_PART",
                raw_prefix=raw_prefix,
                parse_sample=parse_dummy,
                display_row=lambda s, conn, now: (s.payload if s and conn else None,),
                on_publish=on_publish,
                clock=lambda: now_ref[0],
            ),
            now_ref,
        )

    def test_ignores_unrelated_prefixes(self):
        store, _ = self._make_store()
        self.assertFalse(store.feed(0, "normal console line"))
        self.assertFalse(store.feed(0, "OTHER_PART,1,0,1,0,1,0,abc"))
        self.assertFalse(store.feed(0, "DUMMY,0,1,hello"))

    def test_raw_prefix_publishes_directly_and_clears_pending_parts(self):
        store, now_ref = self._make_store(raw_prefix="DUMMY")
        payload = "DUMMY,0,1," + "x" * 30
        parts = make_parts("TST_PART", payload, seq=1)
        self.assertTrue(store.feed(0, parts[0]))
        self.assertIsNone(store.sample(0))
        now_ref[0] = 100.2
        self.assertTrue(store.feed(0, "bringup> DUMMY,0,2,direct"))
        self.assertEqual(store.sample(0).sequence, 2)
        self.assertEqual(store.sample(0).payload, "direct")
        self.assertAlmostEqual(store.sample(0).received, 100.2)
        # Trailing fragment from seq 1 must be ignored because pending was cleared.
        self.assertTrue(store.feed(0, parts[1]))
        self.assertEqual(store.sample(0).sequence, 2)

    def test_on_publish_receives_first_fragment_timestamp(self):
        store, now_ref = self._make_store(
            on_publish=lambda sample, started: replace(sample, started=started)
        )
        payload = "DUMMY,0,7," + "a" * 30
        parts = make_parts("TST_PART", payload, seq=7, age_ms=50)
        now_ref[0] = 100.0
        self.assertTrue(store.feed(0, parts[0]))
        now_ref[0] = 100.1
        self.assertTrue(store.feed(0, parts[1]))
        sample = store.sample(0)
        self.assertIsNotNone(sample)
        self.assertAlmostEqual(sample.started, 100.0)
        self.assertAlmostEqual(sample.received, 100.05)

    def test_rejects_bad_order_mixed_seq_decreasing_age_and_stale_parts(self):
        store, now_ref = self._make_store()
        payload = "DUMMY,0,10," + "b" * 30
        p0, p1 = make_parts("TST_PART", payload, seq=10, age_ms=10)
        # Out of order
        store.feed(0, p1)
        self.assertIsNone(store.sample(0))
        # Mixed sequence
        other_p1 = make_parts("TST_PART", "DUMMY,0,11," + "c" * 30, seq=11, age_ms=10)[1]
        store.feed(0, p0)
        store.feed(0, other_p1)
        self.assertIsNone(store.sample(0))
        # Decreasing age
        p0_age = make_parts("TST_PART", payload, seq=10, age_ms=20)[0]
        p1_age = make_parts("TST_PART", payload, seq=10, age_ms=10)[1]
        store.feed(0, p0_age)
        store.feed(0, p1_age)
        self.assertIsNone(store.sample(0))
        # Stale pending
        now_ref[0] = 100.0
        store.feed(0, p0)
        now_ref[0] = 101.0
        store.feed(0, p1)
        self.assertIsNone(store.sample(0))

    def test_rejects_wrong_unit_and_malformed_envelopes_without_console_leak(self):
        store, _ = self._make_store()
        self.assertTrue(store.feed(0, "TST_PART,1,1,1,0,1,0,abc"))  # wrong unit
        self.assertTrue(store.feed(0, "TST_PART,2,0,1,0,1,0,abc"))  # bad version
        self.assertTrue(store.feed(0, "TST_PART,1,0,1,0,1,200,abc"))  # age >= 200
        self.assertTrue(store.feed(0, "TST_PART,1,0,1,0,2,0,short"))  # non-final < 24
        self.assertTrue(store.feed(0, "TST_PART,1,0,1,0,1,0," + "x" * 25))  # > 24
        self.assertIsNone(store.sample(0))

    def test_clear_and_rows(self):
        store, _ = self._make_store()
        parts = make_parts("TST_PART", "DUMMY,0,3,ok", seq=3)
        store.feed(0, parts[0])
        self.assertEqual(store.rows({0})[0], ("ok",))
        self.assertEqual(store.rows(set())[0], (None,))
        store.clear()
        self.assertIsNone(store.sample(0))
        self.assertEqual(store.rows({0})[0], (None,))


if __name__ == "__main__":
    unittest.main()
