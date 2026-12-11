import queue, threading, tempfile, unittest, sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from sipss_live_telemetry import gui

class DisplayTest(unittest.TestCase):
    def test_ack_keeps_active_state_and_normal_rows(self):
        import tkinter as tk
        from tkinter import ttk
        real=tk.Tk; errors=[]; checked=[]
        messages=queue.Queue(); acks=queue.Queue(); closed=threading.Event(); stop=threading.Event()
        row=dict(pc_received_at='2026-12-11T13:00:00+03:00',uptime_ms=1000,m5=True,m5_reason=2,tilt_deg=7.8,vz_down_mps=.33,h_rel_m=.99,descent_ms=0)
        messages.put(dict(type='sample',seq=1,elapsed=0,row=row)); acks.put(True)
        def descendants(w):
            for c in w.winfo_children():
                yield c; yield from descendants(c)
        def factory(*args,**kw):
            root=real(*args,**kw)
            def check():
                try:
                    table=next(w for w in descendants(root) if isinstance(w,ttk.Treeview))
                    for key in ('tilt_deg','vz_down_mps','h_rel_m','descent_ms'):
                        self.assertFalse(table.item(key,'tags'))
                    self.assertIn('warn',table.item('m5','tags'))
                    self.assertIn('warn',table.item('m5_reason','tags'))
                    label=next(w for w in descendants(root) if isinstance(w,tk.Label) and w.cget('textvariable'))
                    self.assertIn('ПРОСМОТРЕНО (активно)',str(root.getvar(label.cget('textvariable'))))
                    self.assertEqual(label.cget('bg'),'#ffd6d6')
                    checked.append(True)
                except Exception as exc: errors.append(repr(exc))
                finally: stop.set()
            root.after(350,check);return root
        with tempfile.TemporaryDirectory() as td,patch('tkinter.Tk',factory):
            gui(messages,closed,stop,5,Path(td)/'test.csv',acks)
        self.assertEqual(errors,[]); self.assertEqual(checked,[True])
