import queue
import threading
import tempfile
import unittest
import sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from sipss_live_telemetry import gui, GROUPS

class MultiGraphTest(unittest.TestCase):
    def test_select_all_clear_and_reselect(self):
        import tkinter as tk
        from tkinter import ttk
        errors=[]; checks=[]
        root_factory=tk.Tk
        messages=queue.Queue();acks=queue.Queue();closed=threading.Event();stop=threading.Event()
        row={k:1.0 for group in GROUPS.values() for k in group}
        row.update(pc_received_at='2026-12-11T13:00:00+03:00',uptime_ms=100,m5=True,m5_reason=2)
        for i in range(5):messages.put(dict(type='sample',seq=i,elapsed=i*.2,row=row))
        def descend(w):
            for c in w.winfo_children():
                yield c
                yield from descend(c)
        def factory(*args,**kw):
            root=root_factory(*args,**kw)
            root.report_callback_exception=lambda *exc:errors.append(str(exc))
            def action(text,expected):
                try:
                    button=next(w for w in descend(root) if isinstance(w,ttk.Button) and w.cget('text')==text)
                    button.invoke();root.update_idletasks()
                    checks.append(sum(isinstance(w,tk.Canvas) for w in descend(root))-1)
                    self.assertEqual(checks[-1],expected)
                    if text=='Все':
                        combo=next(w for w in descend(root) if isinstance(w,ttk.Combobox))
                        combo.set('1');combo.event_generate('<<ComboboxSelected>>');root.update_idletasks()
                except Exception as e:errors.append(repr(e))
            root.after(100,lambda:action('Все',len(GROUPS)))
            root.after(450,lambda:action('Снять все',0))
            root.after(700,lambda:action('Все',len(GROUPS)))
            root.after(1100,stop.set)
            return root
        with tempfile.TemporaryDirectory() as td,patch('tkinter.Tk',factory):
            gui(messages,closed,stop,5,Path(td)/'warn.csv',acks)
        self.assertEqual(errors,[])
        self.assertEqual(checks,[len(GROUPS),0,len(GROUPS)])
        self.assertTrue(closed.is_set())
if __name__=='__main__':unittest.main()
