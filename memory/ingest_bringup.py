#!/usr/bin/env python3
"""Import real TRACE chassis bringup evidence on the local computer."""
import argparse
import hashlib
import json
import sqlite3
from pathlib import Path


def ingest(run_dir, db_path):
    run_dir = Path(run_dir).resolve()
    summary = json.loads((run_dir / 'summary.json').read_text(encoding='utf-8'))
    confirmation = json.loads((run_dir / 'operator_confirmation.json').read_text(encoding='utf-8'))
    images = []
    for phase in ('before', 'after'):
        path = run_dir / (phase + '.jpg')
        data = path.read_bytes()
        if not (data.startswith(bytes.fromhex('ffd8')) and data.endswith(bytes.fromhex('ffd9'))):
            raise ValueError('Invalid JPEG signature: ' + str(path))
        images.append((phase, path, hashlib.sha256(data).hexdigest()))
    db_path = Path(db_path).resolve()
    db_path.parent.mkdir(parents=True, exist_ok=True)
    with sqlite3.connect(db_path) as connection:
        connection.execute('PRAGMA foreign_keys=ON')
        connection.execute('''CREATE TABLE IF NOT EXISTS bringup_runs (
            run_id TEXT PRIMARY KEY, backend TEXT NOT NULL, summary_json TEXT NOT NULL,
            operator_confirmation_json TEXT NOT NULL)''')
        connection.execute('''CREATE TABLE IF NOT EXISTS observation_events (
            event_id TEXT PRIMARY KEY, run_id TEXT NOT NULL REFERENCES bringup_runs(run_id),
            phase TEXT NOT NULL, image_path TEXT NOT NULL, image_sha256 TEXT NOT NULL,
            capture_unix REAL, capture_time_source TEXT NOT NULL,
            region_id TEXT, viewpoint_id TEXT, evidence_kind TEXT NOT NULL)''')
        connection.execute('INSERT OR IGNORE INTO bringup_runs VALUES (?,?,?,?)',
            (run_dir.name, summary['backend'], json.dumps(summary, ensure_ascii=False), json.dumps(confirmation, ensure_ascii=False)))
        for phase, path, digest in images:
            event_id = run_dir.name + ':' + phase
            stamp = summary.get('after_image_stamp') if phase == 'after' else None
            stamp_source = 'camera_header' if phase == 'after' else 'not_recorded'
            connection.execute('INSERT OR IGNORE INTO observation_events VALUES (?,?,?,?,?,?,?,?,?,?)',
                (event_id, run_dir.name, phase, str(path), digest, stamp, stamp_source, None, None, 'chassis_bringup_image'))
            row = connection.execute('SELECT image_sha256 FROM observation_events WHERE event_id=?', (event_id,)).fetchone()
            if row[0] != digest:
                raise ValueError('Event ID reused with a different image: ' + event_id)
        rows = connection.execute('SELECT event_id,phase,image_path,capture_unix FROM observation_events WHERE run_id=? ORDER BY phase', (run_dir.name,)).fetchall()
        assert len(rows) == 2
    return {'database': str(db_path), 'run_id': run_dir.name, 'observation_count': len(rows),
        'events': rows, 'scope': 'real motion evidence only; no semantic object detection or object association'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('run_dir')
    parser.add_argument('--database', required=True)
    args = parser.parse_args()
    print(json.dumps(ingest(args.run_dir, args.database), ensure_ascii=False, indent=2))
