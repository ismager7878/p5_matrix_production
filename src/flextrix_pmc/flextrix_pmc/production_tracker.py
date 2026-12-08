"""Store order and station telemetry and calculate production KPIs."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import json
import os
from pathlib import Path
import sqlite3
import threading
import time


STATION_STATES = {
    0: 'Offline',
    1: 'Idle',
    2: 'Busy',
    3: 'Maintenance',
    4: 'Fault',
}


class ProductionTracker:
    """Persist production events and expose read-only KPI endpoints."""

    def __init__(self, logger, db_path=None, http_port=None, start_http=True):
        """Open the persistent database and optionally start the local API."""
        self.logger = logger
        self.lock = threading.RLock()
        self.db_path = Path(db_path or os.environ.get(
            'FLEXTRIX_KPI_DB',
            Path.home() / '.local' / 'share' / 'flextrix' / 'production.sqlite3',
        ))
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(self.db_path, check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.db.execute('PRAGMA foreign_keys = ON')
        self._create_schema()

        self.http_server = None
        self.http_thread = None
        if start_http:
            port = int(
                http_port if http_port is not None
                else os.environ.get('FLEXTRIX_KPI_PORT', '9010')
            )
            self.http_server = ThreadingHTTPServer(('127.0.0.1', port), self._handler())
            self.http_server.daemon_threads = True
            self.http_thread = threading.Thread(target=self.http_server.serve_forever, daemon=True)
            self.http_thread.start()
            self.logger.info(
                f'Production KPI API listening on http://127.0.0.1:{self.http_server.server_port}'
            )

    def _create_schema(self):
        with self.lock:
            self.db.executescript("""
                CREATE TABLE IF NOT EXISTS orders (
                    id TEXT PRIMARY KEY,
                    order_nr INTEGER NOT NULL,
                    status TEXT NOT NULL,
                    submitted_at REAL NOT NULL,
                    started_at REAL,
                    completed_at REAL,
                    phone_count INTEGER NOT NULL,
                    message TEXT NOT NULL DEFAULT ''
                );
                CREATE TABLE IF NOT EXISTS phones (
                    order_id TEXT NOT NULL REFERENCES orders(id),
                    serial TEXT NOT NULL,
                    variant TEXT NOT NULL,
                    status TEXT NOT NULL DEFAULT 'queued',
                    started_at REAL,
                    completed_at REAL,
                    PRIMARY KEY (order_id, serial)
                );
                CREATE TABLE IF NOT EXISTS operations (
                    id INTEGER PRIMARY KEY,
                    order_id TEXT NOT NULL REFERENCES orders(id),
                    phone_serial TEXT NOT NULL,
                    station_id TEXT NOT NULL,
                    operation_id TEXT NOT NULL,
                    operation_name TEXT NOT NULL,
                    status TEXT NOT NULL,
                    started_at REAL NOT NULL,
                    completed_at REAL,
                    message TEXT NOT NULL DEFAULT ''
                );
                CREATE TABLE IF NOT EXISTS station_events (
                    id INTEGER PRIMARY KEY,
                    station_id TEXT NOT NULL,
                    state INTEGER NOT NULL,
                    event_at REAL NOT NULL,
                    cycle_time REAL NOT NULL
                );
                CREATE TABLE IF NOT EXISTS station_latest (
                    station_id TEXT PRIMARY KEY,
                    state INTEGER NOT NULL,
                    cycle_time REAL NOT NULL,
                    last_seen REAL NOT NULL
                );
                CREATE INDEX IF NOT EXISTS operations_order_idx
                    ON operations(order_id, started_at);
                CREATE INDEX IF NOT EXISTS station_events_station_idx
                    ON station_events(station_id, event_at);
            """)
            self.db.commit()

    def start_order(self, order_nr, phones, production_id):
        """Persist a new order and its submitted phone configurations."""
        now = time.time()
        with self.lock, self.db:
            self.db.execute(
                """INSERT INTO orders
                   (id, order_nr, status, submitted_at, phone_count)
                   VALUES (?, ?, 'planning', ?, ?)""",
                (production_id, order_nr, now, len(phones)),
            )
            self.db.executemany(
                'INSERT INTO phones (order_id, serial, variant) VALUES (?, ?, ?)',
                [(production_id, phone.serial_nr, phone.variant_identifier) for phone in phones],
            )
        return production_id

    def set_order_queued(self, production_id):
        """Mark an order queued after planning succeeds."""
        with self.lock, self.db:
            self.db.execute(
                "UPDATE orders SET status = 'queued' WHERE id = ? AND status = 'planning'",
                (production_id,),
            )

    def start_order_execution(self, production_id):
        """Record the first transition of an order into production."""
        now = time.time()
        with self.lock, self.db:
            self.db.execute(
                """UPDATE orders
                   SET status = 'running', started_at = COALESCE(started_at, ?)
                   WHERE id = ? AND status IN ('planning', 'queued')""",
                (now, production_id),
            )

    def finish_order(self, production_id, success, message=''):
        """Record a terminal order result and update unfinished phone records."""
        now = time.time()
        status = 'completed' if success else 'failed'
        with self.lock, self.db:
            self.db.execute(
                """UPDATE orders
                   SET status = ?, completed_at = ?, message = ?
                   WHERE id = ? AND status NOT IN ('completed', 'failed')""",
                (status, now, message, production_id),
            )
            if success:
                self.db.execute(
                    """UPDATE phones SET status = 'completed', completed_at = ?,
                       started_at = COALESCE(started_at, ?)
                       WHERE order_id = ?""",
                    (now, now, production_id),
                )
            else:
                self.db.execute(
                    """UPDATE phones SET status = 'failed', completed_at = ?
                       WHERE order_id = ? AND status != 'completed'""",
                    (now, production_id),
                )

    def start_operation(
        self, production_id, phone_serial, station_id, operation_id, operation_name
    ):
        """Create a timestamped station-operation record."""
        now = time.time()
        with self.lock, self.db:
            phone = self.db.execute(
                'SELECT started_at FROM phones WHERE order_id = ? AND serial = ?',
                (production_id, phone_serial),
            ).fetchone()
            if phone is not None and phone['started_at'] is None:
                self.db.execute(
                    """UPDATE phones SET status = 'running', started_at = ?
                       WHERE order_id = ? AND serial = ?""",
                    (now, production_id, phone_serial),
                )
            cursor = self.db.execute(
                """INSERT INTO operations
                   (order_id, phone_serial, station_id, operation_id,
                    operation_name, status, started_at)
                   VALUES (?, ?, ?, ?, ?, 'running', ?)""",
                (production_id, phone_serial, station_id, operation_id, operation_name, now),
            )
            return cursor.lastrowid

    def finish_operation(self, operation_record_id, success, message=''):
        """Store the operation result and completion timestamp."""
        now = time.time()
        with self.lock, self.db:
            self.db.execute(
                """UPDATE operations SET status = ?, completed_at = ?, message = ?
                   WHERE id = ? AND status = 'running'""",
                ('completed' if success else 'failed', now, message, operation_record_id),
            )

    def finish_phone(self, production_id, phone_serial):
        """Mark a phone complete when its unload operation finishes."""
        now = time.time()
        with self.lock, self.db:
            self.db.execute(
                """UPDATE phones SET status = 'completed', completed_at = ?
                   WHERE order_id = ? AND serial = ?""",
                (now, production_id, phone_serial),
            )

    def record_station_status(self, station_id, state, cycle_time):
        """Record state transitions and refresh the station heartbeat."""
        now = time.time()
        with self.lock, self.db:
            latest = self.db.execute(
                'SELECT state, last_seen FROM station_latest WHERE station_id = ?',
                (station_id,),
            ).fetchone()
            if latest is not None and now - latest['last_seen'] > 5.0 and latest['state'] != 0:
                self.db.execute(
                    """INSERT INTO station_events
                       (station_id, state, event_at, cycle_time) VALUES (?, 0, ?, ?)""",
                    (station_id, latest['last_seen'] + 5.0, cycle_time),
                )
            self.db.execute(
                """INSERT INTO station_latest (station_id, state, cycle_time, last_seen)
                   VALUES (?, ?, ?, ?)
                   ON CONFLICT(station_id) DO UPDATE SET
                   state = excluded.state, cycle_time = excluded.cycle_time,
                   last_seen = excluded.last_seen""",
                (station_id, state, cycle_time, now),
            )
            if latest is None or latest['state'] != state or now - latest['last_seen'] > 5.0:
                self.db.execute(
                    """INSERT INTO station_events
                       (station_id, state, event_at, cycle_time) VALUES (?, ?, ?, ?)""",
                    (station_id, state, now, cycle_time),
                )

    def summary(self):
        """Return aggregate order, phone, and operation metrics."""
        now = time.time()
        with self.lock:
            order_stats = self.db.execute("""
                SELECT COUNT(*) AS total,
                       SUM(status = 'completed') AS completed,
                       SUM(status = 'failed') AS failed,
                       SUM(status IN ('planning', 'queued', 'running')) AS active,
                       AVG(CASE WHEN status = 'completed' AND started_at IS NOT NULL
                                THEN completed_at - started_at END) AS avg_lead_time,
                       MIN(CASE WHEN status IN ('completed', 'failed')
                                THEN submitted_at END) AS first_submitted,
                       MAX(CASE WHEN status IN ('completed', 'failed')
                                THEN completed_at END) AS last_completed
                FROM orders
            """).fetchone()
            phone_stats = self.db.execute("""
                SELECT COUNT(*) AS total, SUM(status = 'completed') AS completed
                FROM phones
            """).fetchone()
            operations = self.db.execute("""
                SELECT COUNT(*) AS total, SUM(status = 'completed') AS completed,
                       SUM(status = 'failed') AS failed,
                       AVG(CASE WHEN status = 'completed'
                                THEN completed_at - started_at END) AS avg_cycle_time
                FROM operations
            """).fetchone()

        terminal_orders = (order_stats['completed'] or 0) + (order_stats['failed'] or 0)
        completed_orders = order_stats['completed'] or 0
        first_submitted = order_stats['first_submitted']
        last_completed = order_stats['last_completed']
        return {
            'orders_total': order_stats['total'] or 0,
            'orders_active': order_stats['active'] or 0,
            'orders_completed': completed_orders,
            'orders_failed': order_stats['failed'] or 0,
            'success_rate_percent': (
                completed_orders / terminal_orders * 100 if terminal_orders else None
            ),
            'average_lead_time_seconds': order_stats['avg_lead_time'],
            'makespan_seconds': (
                last_completed - first_submitted
                if first_submitted is not None and last_completed is not None else None
            ),
            'phones_total': phone_stats['total'] or 0,
            'phones_completed': phone_stats['completed'] or 0,
            'operations_total': operations['total'] or 0,
            'operations_completed': operations['completed'] or 0,
            'operations_failed': operations['failed'] or 0,
            'average_operation_cycle_time_seconds': operations['avg_cycle_time'],
            'updated_at': now,
        }

    def stations(self):
        """Return per-station cycle time, availability, performance, and quality."""
        now = time.time()
        with self.lock:
            stations = self.db.execute(
                'SELECT * FROM station_latest ORDER BY station_id'
            ).fetchall()
            events_by_station = {
                row['station_id']: self.db.execute(
                    """SELECT state, event_at, cycle_time FROM station_events
                       WHERE station_id = ? ORDER BY event_at""",
                    (row['station_id'],),
                ).fetchall()
                for row in stations
            }
            operation_stats = self.db.execute("""
                SELECT station_id, COUNT(*) AS total, SUM(status = 'completed') AS completed,
                       SUM(status = 'failed') AS failed,
                       AVG(CASE WHEN status = 'completed'
                                THEN completed_at - started_at END) AS avg_cycle_time
                FROM operations GROUP BY station_id
            """).fetchall()
        operation_by_station = {row['station_id']: row for row in operation_stats}

        results = []
        for station in stations:
            station_id = station['station_id']
            events = events_by_station[station_id]
            state_seconds = {}
            for index, event in enumerate(events):
                next_at = events[index + 1]['event_at'] if index + 1 < len(events) else min(
                    now, station['last_seen'] + 5.0
                )
                duration = max(0.0, next_at - event['event_at'])
                state_seconds[event['state']] = state_seconds.get(event['state'], 0.0) + duration
            observed = (
                max(0.0, min(now, station['last_seen'] + 5.0) - events[0]['event_at'])
                if events else 0.0
            )
            busy = state_seconds.get(2, 0.0)
            idle = state_seconds.get(1, 0.0)
            stats = operation_by_station.get(station_id)
            total_ops = stats['total'] if stats else 0
            completed_ops = (stats['completed'] or 0) if stats else 0
            failed_ops = (stats['failed'] or 0) if stats else 0
            avg_cycle = stats['avg_cycle_time'] if stats else None
            ideal_cycle = station['cycle_time']
            availability = (busy + idle) / observed if observed else None
            performance = (
                min(ideal_cycle * completed_ops / busy, 1.0) if busy > 0 else None
            )
            quality = (
                completed_ops / (completed_ops + failed_ops)
                if completed_ops + failed_ops else None
            )
            oee = (
                availability * performance * quality
                if availability is not None and performance is not None and quality is not None
                else None
            )
            results.append({
                'station_id': station_id,
                'state': STATION_STATES.get(station['state'], 'Unknown'),
                'last_seen': station['last_seen'],
                'cycle_time_seconds': ideal_cycle,
                'average_cycle_time_seconds': avg_cycle,
                'operations_total': total_ops,
                'operations_completed': completed_ops,
                'operations_failed': failed_ops,
                'availability_percent': availability * 100 if availability is not None else None,
                'performance_percent': performance * 100 if performance is not None else None,
                'quality_percent': quality * 100 if quality is not None else None,
                'oee_percent': oee * 100 if oee is not None else None,
            })
        return results

    def orders(self, limit=100):
        """Return recent orders with phone records and operation history."""
        limit = max(1, min(int(limit), 500))
        with self.lock:
            orders = self.db.execute(
                'SELECT * FROM orders ORDER BY submitted_at DESC LIMIT ?',
                (limit,),
            ).fetchall()
            result = []
            for order in orders:
                phones = self.db.execute(
                    'SELECT * FROM phones WHERE order_id = ? ORDER BY serial',
                    (order['id'],),
                ).fetchall()
                operations = self.db.execute(
                    """SELECT * FROM operations
                       WHERE order_id = ? ORDER BY started_at, id""",
                    (order['id'],),
                ).fetchall()
                result.append({
                    **dict(order),
                    'lead_time_seconds': (
                        order['completed_at'] - order['started_at']
                        if order['completed_at'] is not None and order['started_at'] is not None
                        else None
                    ),
                    'phones': [dict(phone) for phone in phones],
                    'operations': [
                        {
                            **dict(operation),
                            'duration_seconds': (
                                operation['completed_at'] - operation['started_at']
                                if operation['completed_at'] is not None else None
                            ),
                        }
                        for operation in operations
                    ],
                })
        return result

    def _handler(self):
        tracker = self

        class ApiHandler(BaseHTTPRequestHandler):
            def do_GET(self):
                paths = {
                    '/api/production/summary': tracker.summary,
                    '/api/production/orders': tracker.orders,
                    '/api/production/stations': tracker.stations,
                }
                path = self.path.split('?', 1)[0]
                callback = paths.get(path)
                if callback is None:
                    self.send_error(404, 'Not found')
                    return
                try:
                    payload = callback()
                    body = json.dumps(payload, allow_nan=False).encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    self.wfile.write(body)
                except (OSError, sqlite3.Error, ValueError) as error:
                    tracker.logger.error(f'Production KPI API request failed: {error}')
                    self.send_error(500, 'Production data unavailable')

            def log_message(self, format_string, *args):
                return

        return ApiHandler

    def close(self):
        """Stop the HTTP server and close the database."""
        if self.http_server is not None:
            self.http_server.shutdown()
            self.http_server.server_close()
        with self.lock:
            self.db.close()
