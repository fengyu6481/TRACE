"""SQLite evidence and a fixed-observation-point strategy C task runner."""
import json
import logging
import sqlite3
import threading
import time
import uuid
from contextlib import closing
from dataclasses import dataclass
from pathlib import Path

COLORS = ("red", "green", "blue")
INITIAL_TARGET_LOCATIONS = {"red": "P3", "green": "P2", "blue": "P3"}
VISIBLE = "VISIBLE_TARGET"
CLEAR = "CLEAR_NO_TARGET"
UNKNOWN = "UNOBSERVABLE"
NAV_FAILED = "NAVIGATION_FAILED"


@dataclass(frozen=True)
class View:
    id: str
    region: str
    pose: tuple


@dataclass(frozen=True)
class Region:
    id: str
    main: View
    backup: View | None = None


@dataclass(frozen=True)
class Observation:
    state: str
    stamp: float | None = None
    jpeg: bytes | None = None
    pose: tuple | None = None
    reason: str = ""
    object_xy: tuple | None = None


class EvidenceStore:
    def __init__(self, path, recover=True):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with closing(self.connect()) as db, db:
            db.executescript("""
                CREATE TABLE IF NOT EXISTS observations (
                    event_id TEXT PRIMARY KEY, target TEXT NOT NULL,
                    map_version TEXT NOT NULL, stamp REAL NOT NULL,
                    state TEXT NOT NULL, details TEXT NOT NULL, jpeg BLOB
                );
                CREATE INDEX IF NOT EXISTS last_target_observation
                  ON observations(target, map_version, state, stamp DESC);
                CREATE TABLE IF NOT EXISTS initial_target_locations (
                    map_version TEXT NOT NULL, target TEXT NOT NULL, region_id TEXT NOT NULL,
                    PRIMARY KEY (map_version, target)
                );
                CREATE TABLE IF NOT EXISTS search_tasks (
                    task_id TEXT PRIMARY KEY, started REAL NOT NULL, data TEXT NOT NULL
                );
            """)
            if not recover:
                return
            for task_id, raw in db.execute("SELECT task_id, data FROM search_tasks").fetchall():
                task = json.loads(raw)
                if task["status"] == "running":
                    task.update(status="interrupted", stage="REPORT", ended_at=time.time())
                    db.execute("UPDATE search_tasks SET data=? WHERE task_id=?",
                               (json.dumps(task), task_id))

    def connect(self):
        return sqlite3.connect(self.path, timeout=5)

    def last_task(self):
        with closing(self.connect()) as db:
            row = db.execute("SELECT data FROM search_tasks ORDER BY started DESC LIMIT 1").fetchone()
        return json.loads(row[0]) if row else None

    def append(self, event, jpeg=None, task=None):
        with closing(self.connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            if event is not None:
                fields = (event["target"], event["map_version"], event["stamp"], event["state"],
                          json.dumps(event, sort_keys=True), jpeg)
                row = db.execute(
                    "SELECT target,map_version,stamp,state,details,jpeg FROM observations WHERE event_id=?",
                    (event["id"],),
                ).fetchone()
                if row is None:
                    db.execute("INSERT INTO observations VALUES (?,?,?,?,?,?,?)", (event["id"], *fields))
                elif row != fields:
                    raise ValueError("observation ID conflicts with a different event")
            if task is not None:
                db.execute("""
                    INSERT INTO search_tasks VALUES (?,?,?)
                    ON CONFLICT(task_id) DO UPDATE SET data=excluded.data
                """, (task["id"], task["started_at"], json.dumps(task)))

    def latest(self, target, version=None):
        with closing(self.connect()) as db:
            row = db.execute("""
                SELECT details FROM observations WHERE target=? AND state=? AND jpeg IS NOT NULL
                  AND (? IS NULL OR map_version=?)
                ORDER BY stamp DESC, event_id DESC LIMIT 1
            """, (target, VISIBLE, version, version)).fetchone()
        return json.loads(row[0]) if row else None

    def initialize_locations(self, version, locations):
        with closing(self.connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            db.executemany("""
                INSERT OR IGNORE INTO initial_target_locations
                    (map_version, target, region_id)
                VALUES (?,?,?)
            """, ((version, target, region) for target, region in locations.items()))

    def initial_location(self, target, version):
        with closing(self.connect()) as db:
            row = db.execute(
                "SELECT region_id FROM initial_target_locations WHERE map_version=? AND target=?",
                (version, target),
            ).fetchone()
        return row[0] if row else None

    def photo(self, event_id):
        with closing(self.connect()) as db:
            row = db.execute("SELECT jpeg FROM observations WHERE event_id=?", (event_id,)).fetchone()
        return row[0] if row else None


class SearchManager:
    """Owns one task. The adapter owns motion readiness, guarded visits and capture."""
    def __init__(self, store, adapter=None, timeout=300):
        self.store = store
        self.adapter = adapter
        self.timeout = timeout
        self.lock = threading.Lock()
        self.task = self.store.last_task()
        self.worker = None
        self.cancel_event = None

    def readiness(self, target):
        if self.task and self.task["status"] == "running":
            return "已有搜索任务在运行"
        return self.adapter.readiness() if self.adapter else "等待地图、观察点与现场搜索验收"

    def start(self, target):
        with self.lock:
            reason = self.readiness(target)
            if reason:
                raise ValueError(reason)
            self.store.initialize_locations(self.adapter.map_version, INITIAL_TARGET_LOCATIONS)
            task = dict(id=uuid.uuid4().hex, target=target, map_version=self.adapter.map_version,
                        strategy="C", started_at=time.time(), status="running", stage="LOAD_MEMORY",
                        point=None, visits=[], unknown_regions=[r.id for r in self.adapter.regions],
                        memory_event_id=None, evidence_id=None)
            self.store.append(None, task=task)
            self.task = task
            self.cancel_event = threading.Event()
            self.worker = threading.Thread(target=self._run, args=(task, self.cancel_event))
            self.worker.start()
            return dict(task)

    def cancel(self, task_id):
        with self.lock:
            if self.task and self.task["id"] == task_id and self.task["status"] == "running":
                self.cancel_event.set()
                return True
            return False

    def shutdown(self):
        if self.worker:
            self.cancel(self.task["id"])
            self.worker.join()

    def update(self, task, *, event=None, jpeg=None, **fields):
        with self.lock:
            updated = dict(task, **fields)
            self.store.append(event, jpeg, updated)
            task.update(updated)

    def start_snapshot(self):
        with self.lock:
            return dict(self.task) if self.task else None, {
                target: self.readiness(target) for target in COLORS
            }

    def _run(self, task, cancel):
        deadline = time.monotonic() + self.timeout
        regions = self.adapter.regions
        unresolved = {region.id for region in regions}
        try:
            old = self.store.latest(task["target"], task["map_version"])
            initial_region = self.store.initial_location(task["target"], task["map_version"])
            preferred = old.get("region_id") if old else initial_region
            ordered = sorted(regions, key=lambda region: region.id != preferred)
            memory_used = dict(source="observed", region=preferred, event_id=old["id"]) if old else dict(
                source="manual_initialization" if initial_region else "none", region=initial_region)
            self.update(task, stage="PLAN_VISITS", memory_event_id=old["id"] if old else None,
                        memory_used=memory_used)
            for region in ordered:
                for view in (region.main, region.backup):
                    if view is None:
                        break
                    failure = self._interrupted(cancel, deadline)
                    if failure:
                        return self._finish(task, failure, unresolved)
                    self.update(task, stage="NAVIGATE", point=view.id, backup=view is region.backup)
                    arrival = self.adapter.navigate(view, task["id"], cancel, deadline)
                    failure = self._interrupted(cancel, deadline)
                    if arrival.get("passed") and not failure:
                        self.update(task, stage="SETTLE_AND_CAPTURE")
                        observation = self.adapter.capture(view, task["target"], cancel, deadline)
                        self.update(task, stage="ASSESS_VISIBILITY")
                    else:
                        observation = Observation(UNKNOWN if failure else NAV_FAILED,
                                                  reason=arrival.get("reason") or failure or "navigation_failed")
                    failure = self._interrupted(cancel, deadline)
                    if failure and observation.state == VISIBLE:
                        observation = Observation(UNKNOWN, reason=failure)
                    event, visits = self._event(task, view, observation, arrival)
                    if observation.state == VISIBLE:
                        self.update(task, stage="UPDATE_MEMORY")
                        return self._confirm(task, event, observation.jpeg, visits, unresolved, deadline)
                    self.update(task, event=event, jpeg=observation.jpeg, visits=visits)
                    if failure:
                        return self._finish(task, failure, unresolved)
                    if observation.state == NAV_FAILED:
                        return self._finish(task, "navigation_failed", unresolved)
                    if observation.state == CLEAR:
                        unresolved.discard(region.id)
                        break
                    self.update(task, stage="CONFIRM_OR_REVISIT")
            self._finish(task, "unconfirmed" if unresolved else "not_found", unresolved)
        except Exception:
            logging.exception("TRACE search %s failed", task["id"])
            self._finish(task, self._interrupted(cancel, deadline) or "failed", unresolved)

    @staticmethod
    def _interrupted(cancel, deadline):
        if cancel.is_set():
            return "cancelled"
        return "timeout" if time.monotonic() >= deadline else None

    def _event(self, task, view, observation, arrival):
        event = dict(id=uuid.uuid4().hex, task_id=task["id"], target=task["target"],
                     map_version=task["map_version"], point_id=view.id, region_id=view.region,
                     stamp=observation.stamp or time.time(), state=observation.state,
                     robot_pose=observation.pose, object_xy=observation.object_xy,
                     reason=observation.reason, navigation=arrival)
        visits = [*task["visits"], dict(point=view.id, region=view.region, backup=task.get("backup", False),
                                      state=observation.state, reason=observation.reason,
                                      event_id=event["id"])]
        return event, visits

    def _confirm(self, task, event, jpeg, visits, unresolved, deadline):
        if not jpeg or not jpeg.startswith(b"\xff\xd8"):
            raise ValueError("visible target requires JPEG evidence")
        with self.lock:
            interrupted = self._interrupted(self.cancel_event, deadline)
            if interrupted:
                event.update(state=UNKNOWN, reason=interrupted)
                visits[-1].update(state=UNKNOWN, reason=interrupted)
                evidence_id = None
            else:
                evidence_id = event["id"]
                unresolved.discard(event["region_id"])
            updated = dict(task, status=interrupted or "found", stage="REPORT", visits=visits,
                           ended_at=time.time(), unknown_regions=sorted(unresolved), evidence_id=evidence_id)
            self.store.append(event, jpeg, updated)
            task.update(updated)

    def _finish(self, task, status, unresolved):
        with self.lock:
            if self.cancel_event.is_set():
                status = "cancelled"
            updated = dict(task, status=status, stage="REPORT", ended_at=time.time(),
                           unknown_regions=sorted(unresolved))
            try:
                self.store.append(None, task=updated)
            except sqlite3.Error:
                logging.exception("Could not persist terminal search status")
                updated["status"] = "failed"
            task.update(updated)
