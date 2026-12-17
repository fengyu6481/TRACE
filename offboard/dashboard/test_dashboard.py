import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from unittest.mock import patch

from search import CLEAR, UNKNOWN, VISIBLE, EvidenceStore, Observation, Region, SearchManager, View


PHOTO = b"\xff\xd8test fixture"
REGIONS = (
    Region("P1", View("P1A", "P1", (0, 0, 0)), View("P1B", "P1", (0, 1, 0))),
    Region("P2", View("P2A", "P2", (1, 0, 0)), View("P2B", "P2", (1, 1, 0))),
)


class Adapter:
    map_version = "current-map"
    regions = REGIONS

    def __init__(self, states):
        self.states = states
        self.visited = []
        self.stopped = threading.Event()

    def readiness(self):
        return None

    def navigate(self, view, task, cancel, deadline):
        self.visited.append(view.id)
        if self.states[view.id] == "wait":
            cancel.wait(max(0, deadline - time.monotonic()))
            self.stopped.set()
            return {"passed": False, "reason": "interrupted fixture"}
        return {"passed": self.states[view.id] != "fail"}

    def capture(self, view, target, cancel, deadline):
        return Observation(self.states[view.id], time.time(), PHOTO, view.pose)


class SearchTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.store = EvidenceStore(Path(self.temp.name) / "db.sqlite3")

    def seed(self, region, version=Adapter.map_version, key="1" * 32):
        event = dict(id=key, target="red", map_version=version, stamp=1, state=VISIBLE,
                     region_id=region)
        self.store.append(event, PHOTO)
        self.store.append(event, PHOTO)
        return event

    def run_case(self, states, result, timeout=3):
        adapter = Adapter(states)
        manager = SearchManager(self.store, adapter, timeout)
        initial = manager.start("red")
        manager.worker.join(4)
        self.assertFalse(manager.worker.is_alive())
        task = manager.task
        self.assertEqual(task["id"], initial["id"])
        self.assertEqual(task["status"], result)
        self.assertEqual(self.store.last_task(), task)
        return adapter.visited, task

    def test_target_stays_in_remembered_region(self):
        old = self.seed("P2")
        visits, task = self.run_case({"P2A": VISIBLE}, "found")
        self.assertEqual(visits, ["P2A"])
        self.assertEqual(self.store.photo(old["id"]), PHOTO)
        self.assertEqual(self.store.latest("red")["id"], task["evidence_id"])
        self.assertEqual(self.store.photo(task["evidence_id"]), PHOTO)

    def test_displaced_target_updates_after_clear_old_view(self):
        self.seed("P1")
        visits, _ = self.run_case({"P1A": CLEAR, "P2A": VISIBLE}, "found")
        self.assertEqual(visits, ["P1A", "P2A"])
        self.assertEqual(self.store.latest("red")["region_id"], "P2")

    def test_backup_recovers_occluded_target(self):
        self.seed("P2")
        visits, task = self.run_case({"P2A": UNKNOWN, "P2B": VISIBLE}, "found")
        self.assertEqual(visits, ["P2A", "P2B"])
        self.assertEqual([v["state"] for v in task["visits"]], [UNKNOWN, VISIBLE])

    def test_unsupported_old_map_does_not_rank_current_views(self):
        old = self.seed("P2", "archived-map")
        visits, task = self.run_case({"P1A": CLEAR, "P2A": CLEAR}, "not_found")
        self.assertEqual(visits, ["P1A", "P2A"])
        self.assertIsNone(task["memory_event_id"])
        self.assertEqual(self.store.latest("red"), old)

    def test_unknown_backup_preserves_last_confirmation(self):
        old = self.seed("P1")
        visits, task = self.run_case({"P1A": UNKNOWN, "P1B": UNKNOWN, "P2A": CLEAR}, "unconfirmed")
        self.assertEqual(visits, ["P1A", "P1B", "P2A"])
        self.assertEqual(task["unknown_regions"], ["P1"])
        self.assertEqual(self.store.latest("red"), old)

    def test_navigation_failure_terminates(self):
        _, task = self.run_case({"P1A": "fail"}, "navigation_failed")
        self.assertEqual(task["visits"][0]["state"], "NAVIGATION_FAILED")
        self.assertIsNone(self.store.latest("red"))

    def test_cancel_and_reject_concurrent_request(self):
        adapter = Adapter({"P1A": "wait"})
        manager = SearchManager(self.store, adapter)
        task = manager.start("red")
        try:
            while not adapter.visited and manager.worker.is_alive():
                time.sleep(0.005)
            with self.assertRaises(ValueError):
                manager.start("red")
            self.assertTrue(manager.cancel(task["id"]))
        finally:
            manager.shutdown()
        self.assertTrue(adapter.stopped.is_set())
        self.assertEqual(manager.task["status"], "cancelled")
        self.assertIsNone(self.store.latest("red"))

    def test_timeout_preserves_memory(self):
        self.run_case({"P1A": "wait"}, "timeout", timeout=0.1)
        self.assertIsNone(self.store.latest("red"))

    def test_database_failure_cannot_report_found(self):
        original = self.store.append

        def fail_confirmation(event, jpeg=None, task=None):
            if event and event["state"] == VISIBLE:
                import sqlite3
                raise sqlite3.OperationalError("simulated commit failure")
            return original(event, jpeg, task)

        with patch.object(self.store, "append", side_effect=fail_confirmation):
            with self.assertLogs(level="ERROR"):
                self.run_case({"P1A": VISIBLE}, "failed")
        self.assertIsNone(self.store.latest("red"))


if __name__ == "__main__":
    unittest.main()
