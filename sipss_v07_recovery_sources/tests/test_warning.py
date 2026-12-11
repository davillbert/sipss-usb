import csv
import queue
import sys
import tempfile
import threading
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from sipss_live_telemetry import WarningHistory, gui

class HistoryTests(unittest.TestCase):
    def test_lifecycle(self):
        h=WarningHistory()
        self.assertIsNone(h.observe(None,'t0'))
        self.assertEqual(h.observe('warning A 1.1','t1',123)[0],'WARNING_OBSERVED')
        self.assertIsNone(h.observe('warning A 2.2','t2',124))
        self.assertEqual(h.last_at,'t1')
        self.assertEqual(h.acknowledge('t3')[0],'WARNING_ACK_PC')
        self.assertIsNone(h.acknowledge('t4'))
        self.assertEqual(h.observe('warning B','t5')[0],'WARNING_OBSERVED')
        self.assertIsNone(h.ack_at)
        self.assertEqual(h.observe(None,'t6')[0],'WARNING_DISPLAY_CLEARED')
        self.assertEqual(h.last_at,'t5')
        self.assertIsNone(h.acknowledge('t7'))
        self.assertEqual(h.observe('warning B','t8')[0],'WARNING_OBSERVED')
        self.assertEqual(h.count,3)

    def test_gui(self):
        messages=queue.Queue(); acknowledgements=queue.Queue(); closed=threading.Event(); stop=threading.Event()
        row=dict(pc_received_at='2026-12-11T12:00:00.000+03:00',uptime_ms=1000,m5=True,m5_reason=2,ax_g=0.,ay_g=0.,az_g=1.)
        messages.put(dict(type='sample',seq=1,elapsed=0,row=row))
        acknowledgements.put(True)
        timer=threading.Timer(.7,stop.set); timer.start()
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'test.warnings.csv'
            try:gui(messages,closed,stop,5,path,acknowledgements)
            finally:timer.cancel()
            with path.open(encoding='utf-8') as f: rows=list(csv.DictReader(f))
            self.assertEqual([r['code'] for r in rows],['WARNING_OBSERVED','WARNING_ACK_PC'])
            self.assertEqual(rows[0]['observed_uptime_ms'],'1000')
            self.assertTrue(closed.is_set())

if __name__=='__main__':unittest.main()
