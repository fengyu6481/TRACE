"""Import a teammate-reviewed, real TRACE confirmation from the shared observation contract."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

import cv2

from search import COLORS, VISIBLE, EvidenceStore


def import_observation(store, record_path):
    record = json.loads(record_path.read_text(encoding="utf-8-sig"))
    target = record["target_id"].removesuffix("_target")
    visibility = record["visibility_evidence"]
    if (target not in COLORS or record["observation_status"] != VISIBLE
            or record["producer"]["data_kind"] not in ("real_image", "robot_run")
            or record["detection"]["target_detected"] is not True
            or visibility["image_valid"] is not True
            or not all(record[key] for key in ("task_id", "event_id", "point_id", "map_version", "region_id"))):
        raise ValueError("Import requires a validated real observation of a registered target and region")
    capture = datetime.fromisoformat(record["capture_timestamp"].replace("Z", "+00:00"))
    if capture.utcoffset() is None:
        raise ValueError("Capture timestamp requires a timezone")
    photo = cv2.imread(str(record_path.parent / record["image_path"]))
    if photo is None:
        raise ValueError("Evidence image could not be read")
    ok, encoded = cv2.imencode(".jpg", photo)
    if not ok:
        raise ValueError("Evidence image could not be encoded")
    pose = record.get("robot_pose")
    event = dict(
        id=hashlib.sha256(record["event_id"].encode()).hexdigest()[:32],
        source_event_id=record["event_id"], task_id=record["task_id"], target=target,
        map_version=record["map_version"], stamp=capture.timestamp(), state=VISIBLE,
        point_id=record["point_id"], region_id=record["region_id"],
        robot_pose=[pose["x_m"], pose["y_m"], pose["yaw_rad"]] if pose else None,
        object_xy=None, producer=record["producer"],
    )
    store.append(event, encoded.tobytes())
    return event["id"]


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("record", type=Path)
    cli.add_argument("--db", type=Path,
                     default=Path(__file__).resolve().parent.parent / "data/trace_dashboard.sqlite3")
    args = cli.parse_args()
    print(import_observation(EvidenceStore(args.db, recover=False), args.record))
