"""Tests for persisted production KPI records and the HTTP API."""

from pathlib import Path

import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.request import urlopen

from flextrix_pmc.production_tracker import ProductionTracker


class ProductionTrackerTest(unittest.TestCase):
    """Exercise tracker calculations and its read-only API."""

    def setUp(self):
        """Create an isolated tracker database for each test."""
        self.temp_dir = tempfile.TemporaryDirectory()
        self.tracker = ProductionTracker(
            SimpleNamespace(info=lambda message: None, error=lambda message: None),
            db_path=Path(self.temp_dir.name) / 'production.sqlite3',
            start_http=False,
        )

    def tearDown(self):
        """Close the tracker and remove the temporary database."""
        self.tracker.close()
        self.temp_dir.cleanup()

    def test_completed_order_and_operation_are_in_summary_and_history(self):
        """Completed orders and operations appear in aggregates and details."""
        phone = SimpleNamespace(serial_nr='phone-1', variant_identifier='blue-white')
        production_id = self.tracker.start_order(12, [phone], 'order-1')
        self.tracker.set_order_queued(production_id)
        self.tracker.start_order_execution(production_id)
        operation_id = self.tracker.start_operation(
            production_id, phone.serial_nr, 'laser_station', 'phone-1-laser', 'Laser drilling'
        )
        self.tracker.finish_operation(operation_id, True, 'OK')
        self.tracker.finish_phone(production_id, phone.serial_nr)
        self.tracker.finish_order(production_id, True, 'Completed')
        self.tracker.record_station_status('laser_station', 1, 3.0)
        time.sleep(0.01)
        self.tracker.record_station_status('laser_station', 2, 3.0)
        time.sleep(0.01)
        self.tracker.record_station_status('laser_station', 1, 3.0)

        summary = self.tracker.summary()
        order = self.tracker.orders()[0]
        station = self.tracker.stations()[0]

        self.assertEqual(summary['orders_completed'], 1)
        self.assertEqual(summary['success_rate_percent'], 100.0)
        self.assertEqual(summary['phones_completed'], 1)
        self.assertEqual(summary['operations_completed'], 1)
        self.assertGreaterEqual(summary['average_lead_time_seconds'], 0)
        self.assertEqual(order['status'], 'completed')
        self.assertEqual(order['phones'][0]['status'], 'completed')
        self.assertEqual(order['operations'][0]['operation_name'], 'Laser drilling')
        self.assertEqual(station['state'], 'Idle')
        self.assertEqual(station['operations_completed'], 1)
        self.assertIsNotNone(station['oee_percent'])
        self.assertGreaterEqual(station['oee_percent'], 0)

    def test_order_lead_time_excludes_time_before_production_starts(self):
        """Lead time begins at production execution, not order submission."""
        phone = SimpleNamespace(serial_nr='phone-queued', variant_identifier='blue-white')
        with patch(
            'flextrix_pmc.production_tracker.time.time', side_effect=[100.0, 200.0, 300.0]
        ):
            production_id = self.tracker.start_order(15, [phone], 'order-queued')
            self.tracker.set_order_queued(production_id)
            self.tracker.start_order_execution(production_id)
            self.tracker.finish_order(production_id, True)

        order = self.tracker.orders()[0]
        summary = self.tracker.summary()
        self.assertEqual(order['lead_time_seconds'], 100.0)
        self.assertEqual(summary['average_lead_time_seconds'], 100.0)

    def test_failed_orders_are_counted_in_success_rate(self):
        """Failed orders reduce success rate and remain in operation history."""
        phone = SimpleNamespace(serial_nr='phone-2', variant_identifier='black-black')
        production_id = self.tracker.start_order(13, [phone], 'order-2')
        operation_id = self.tracker.start_operation(
            production_id, phone.serial_nr, 'pcb_station', 'phone-2-pcb', 'Mount PCB'
        )
        self.tracker.finish_operation(operation_id, False, 'Station fault')
        self.tracker.finish_order(production_id, False, 'Station fault')

        summary = self.tracker.summary()
        order = self.tracker.orders()[0]

        self.assertEqual(summary['orders_failed'], 1)
        self.assertEqual(summary['success_rate_percent'], 0.0)
        self.assertEqual(summary['operations_failed'], 1)
        self.assertEqual(order['phones'][0]['status'], 'failed')
        self.assertEqual(order['operations'][0]['status'], 'failed')

    def test_http_api_serves_persisted_orders(self):
        """The local HTTP endpoint returns persisted order and phone data."""
        tracker = ProductionTracker(
            SimpleNamespace(info=lambda message: None, error=lambda message: None),
            db_path=Path(self.temp_dir.name) / 'api.sqlite3',
            http_port=0,
        )
        try:
            phone = SimpleNamespace(serial_nr='phone-3', variant_identifier='white-blue')
            tracker.start_order(14, [phone], 'order-3')
            url = (
                f'http://127.0.0.1:{tracker.http_server.server_port}'
                '/api/production/orders'
            )
            with urlopen(url) as response:
                body = response.read().decode('utf-8')
            self.assertIn('"order_nr": 14', body)
            self.assertIn('"serial": "phone-3"', body)
        finally:
            tracker.close()


if __name__ == '__main__':
    unittest.main()
