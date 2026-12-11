"""Read-only desktop telemetry for the isolated SIPSS v0.7 sensor bench.
No actuator commands. Cached snapshots are not exact Flash journal records.
"""
import csv
import math
import multiprocessing as mp
import queue
import re
import uuid
import threading
import time
from collections import deque
from pathlib import Path
from contextlib import ExitStack
from sensor_decode import decode
from log_metadata import now_iso

SENSOR_GROUPS = {
    'Ускорения, g': ('ax_g','ay_g','az_g'),
    'Угловые скорости, °/с': ('gx_dps','gy_dps','gz_dps'),
    'Температура, °C': ('imu_temp_c','baro_temp_c'),
    'Давление, Па': ('pressure_pa',),
}
FUSION = ('h_rel_m','vz_down_mps','h_sigma_m','vz_sigma_mps','tilt_deg','tilt_sigma_deg','descent_ms','m5','m5_reason','m5_mode')
TRACE_COLORS = ('#0047e0','#e85d04','#0a8f3c','#c4006a','#6d28d9','#b45309')
GROUPS = {**SENSOR_GROUPS,
          'Скорость снижения': ('vz_down_mps','vz_sigma_mps'),
          'Высота': ('h_rel_m','h_sigma_m'),
          'Наклон': ('tilt_deg','tilt_sigma_deg')}
CHANNELS = tuple(k for group in SENSOR_GROUPS.values() for k in group)
FIELDS = ('pc_received_at','uptime_ms','imu_id','baro_id','baro_addr',
          'imu_init','baro_init','imu_valid','baro_valid',*CHANNELS,
          'log_active','log_records','log_capacity','log_rate_hz','log_dirty',
          'log_layout_ok','log_io_error','log_full',*FUSION)


def status_fields(info):
    flags,count,capacity,rate=info
    return dict(log_active=bool(flags&1),log_dirty=bool(flags&2),
                log_full=bool(flags&4),log_layout_ok=bool(flags&8),
                log_io_error=bool(flags&16),log_records=count,log_capacity=capacity,log_rate_hz=rate)


def _num(row, key):
    value = row.get(key)
    return value if isinstance(value, (int, float)) and not isinstance(value, bool) else None

def warning_of(row):
    """Flag when descent speed, its height, tilt, or pad M5 has crossed the limit."""
    if not row:
        return None
    parts = []
    vz, height, tilt = _num(row, 'vz_down_mps'), _num(row, 'h_rel_m'), _num(row, 'tilt_deg')
    hold = _num(row, 'descent_ms') or 0
    reason = int(_num(row, 'm5_reason') or 0)
    if vz is not None and vz > 10:
        parts.append(f'скорость снижения {vz:.1f} м/с')
        if height is not None:
            parts.append(f'высота {height:.1f} м')
    if hold > 0:
        parts.append(f'удержание {int(hold)} мс')
    if tilt is not None and tilt > 60:
        parts.append(f'наклон {tilt:.0f}°')
    if row.get('m5') or reason:
        why = '+'.join(name for name, bit in (('скорость', 1), ('наклон', 2)) if reason & bit)
        parts.append('площадка M5' + (f' ({why})' if why else ''))
    return 'ПРЕДУПРЕЖДЕНИЕ: ' + ' · '.join(parts) if parts else None

def health_states(row):
    return {'IMU_INIT': 'OK' if row['imu_init'] else 'NOT_INITIALIZED',
            'BARO_INIT': 'OK' if row['baro_init'] else 'NOT_INITIALIZED',
            'IMU_SAMPLE': 'AVAILABLE' if row['imu_valid'] else 'UNAVAILABLE',
            'BARO_SAMPLE': 'AVAILABLE' if row['baro_valid'] else 'UNAVAILABLE',
            **({'FLASH_IO': 'ERROR' if row['log_io_error'] else 'OK',
                'FLASH_LAYOUT': 'OK' if row['log_layout_ok'] else 'INCOMPATIBLE',
                'FLASH_DIRTY': 'DIRTY' if row['log_dirty'] else 'CLEAN',
                'FLASH_FULL': 'FULL' if row['log_full'] else 'NOT_FULL',
                'FLASH_RECORDING': 'ACTIVE' if row['log_active'] else 'STOPPED'} if 'log_io_error' in row else {})}


class WarningHistory:
    """PC-only bookkeeping for the existing displayed warning, not a board command."""
    def __init__(self):
        self.active_key = None
        self.last_at = None
        self.last_text = None
        self.last_uptime = None
        self.ack_at = None
        self.count = 0

    def observe(self, flag, at, uptime=None):
        # The existing display contains changing numerical readings. They are not new events.
        key = re.sub(r"[-+]?\d+(?:[.,]\d+)?", "#", flag) if flag else None
        if key == self.active_key:
            return None
        self.active_key = key
        if key is None:
            return 'WARNING_DISPLAY_CLEARED', 'Предупреждение больше не отображается'
        self.last_at, self.last_text, self.last_uptime = at, flag, uptime
        self.ack_at = None
        self.count += 1
        return 'WARNING_OBSERVED', flag

    def acknowledge(self, at):
        if self.active_key is None or self.ack_at is not None:
            return None
        self.ack_at = at
        return 'WARNING_ACK_PC', 'Просмотрено оператором; состояние платы не изменено'


def gui(messages, closed, stop, rate, warning_path, acknowledgements):
    import tkinter as tk
    from tkinter import ttk
    root=tk.Tk(); root.title('SIPSS | Телеметрия стенда'); root.geometry('1280x880'); root.minsize(900,650); root.configure(bg='white')
    root.option_add('*Font', ('Times New Roman',12))
    style=ttk.Style(root); style.theme_use('clam')
    style.configure('.', background='white', foreground='#20252a', font=('Times New Roman',12))
    style.configure('Treeview', background='white', fieldbackground='white', rowheight=24, font=('Times New Roman',12))
    style.configure('Treeview.Heading',font=('Times New Roman',12,'bold'))
    panel=ttk.Frame(root,padding=12); panel.pack(fill='both',expand=True)
    ttk.Label(panel,text='СИПСС — живая телеметрия',font=('Times New Roman',20,'bold')).pack(anchor='w')
    status=tk.StringVar(value='Ожидание данных…'); ttk.Label(panel,textvariable=status,wraplength=1000).pack(anchor='w',pady=4)
    ttk.Label(panel,text='Кешированные USB-снимки; отдельны от записей Flash. Только диагностический стенд.').pack(anchor='w')
    body=ttk.Frame(panel);body.pack(fill='both',expand=True,pady=7)
    left=ttk.Frame(body);left.pack(side='left',fill='y',padx=(0,12))
    table=ttk.Treeview(left,columns=('name','value'),show='headings',height=28)
    table.heading('name',text='Параметр');table.heading('value',text='Значение')
    table.column('name',width=160,stretch=False);table.column('value',width=155,stretch=False)
    table_scroll=ttk.Scrollbar(left,orient='vertical',command=table.yview);table.configure(yscrollcommand=table_scroll.set)
    table_scroll.pack(side='right',fill='y');table.pack(side='left',fill='y',expand=True)
    keys=('uptime_ms',*CHANNELS,*FUSION,'imu_init','baro_init','imu_valid','baro_valid','log_active','log_records','log_capacity','log_rate_hz','log_io_error','log_dirty','log_layout_ok','log_full')
    for key in keys: table.insert('','end',iid=key,values=(key,'—'))
    right=ttk.Frame(body); right.pack(side='left',fill='both',expand=True)
    warn=tk.StringVar(value='Ожидание данных…')
    warn_label=tk.Label(right,textvariable=warn,bg='#e7f6ec',fg='#0b6b32',font=('Times New Roman',16,'bold'),anchor='w',padx=8,pady=6)
    warn_label.pack(fill='x',pady=(6,0))
    details=tk.StringVar(value='Последнее предупреждение: —')
    ttk.Label(right,textvariable=details,wraplength=690,justify='left').pack(fill='x',pady=(4,2))
    ack_button=ttk.Button(right,text='Отметить просмотренным (ПК)',state='disabled')
    ack_button.pack(anchor='w',pady=(0,3))
    ttk.Label(right,text='Просмотрено ≠ устранено. M5 отображает состояние платы; подтверждение его не меняет.',wraplength=650).pack(anchor='w')
    controls=ttk.LabelFrame(right,text='Графики (можно выбрать несколько)',padding=5);controls.pack(fill='x',pady=(4,2))
    selected={name:tk.BooleanVar(value=i==0) for i,name in enumerate(GROUPS)}
    options=ttk.Frame(controls);options.pack(fill='x')
    for i,(name,var) in enumerate(selected.items()):
        ttk.Checkbutton(options,text=name,variable=var,command=lambda:rebuild_graphs()).grid(row=i//3,column=i%3,sticky='w',padx=4)
    actions=ttk.Frame(controls);actions.pack(fill='x')
    columns=tk.StringVar(value='2')
    ttk.Label(actions,text='Колонки:').pack(side='left')
    selector=ttk.Combobox(actions,textvariable=columns,values=('1','2'),state='readonly',width=3)
    selector.pack(side='left',padx=4);selector.bind('<<ComboboxSelected>>',lambda e:rebuild_graphs())
    def select_all(value):
        for var in selected.values():var.set(value)
        rebuild_graphs()
    ttk.Button(actions,text='Все',command=lambda:select_all(True)).pack(side='left',padx=4)
    ttk.Button(actions,text='Снять все',command=lambda:select_all(False)).pack(side='left',padx=4)
    viewport=ttk.Frame(right);viewport.pack(fill='both',expand=True,pady=4)
    scroll=tk.Canvas(viewport,bg='white',highlightthickness=0)
    bar=ttk.Scrollbar(viewport,orient='vertical',command=scroll.yview)
    scroll.configure(yscrollcommand=bar.set);bar.pack(side='right',fill='y');scroll.pack(side='left',fill='both',expand=True)
    grid=ttk.Frame(scroll);window_id=scroll.create_window((0,0),window=grid,anchor='nw')
    grid.bind('<Configure>',lambda e:scroll.configure(scrollregion=scroll.bbox('all')))
    scroll.bind('<Configure>',lambda e:scroll.itemconfigure(window_id,width=e.width))
    def wheel(e):
        scroll.yview_scroll(-1 if e.delta>0 or getattr(e,'num',0)==4 else 1,'units')
        return 'break'
    def bind_wheel(widget):
        for name in ('<MouseWheel>','<Button-4>','<Button-5>'):widget.bind(name,wheel)
    bind_wheel(scroll);bind_wheel(grid)
    graphs={}
    def rebuild_graphs():
        for child in grid.winfo_children():child.destroy()
        graphs.clear()
        chosen=[name for name,var in selected.items() if var.get()]
        ncol=min(int(columns.get()),max(1,len(chosen)))
        for col in range(2):grid.columnconfigure(col,weight=int(col<ncol),uniform='charts' if col<ncol else '')
        if not chosen:ttk.Label(grid,text='Выберите группы графиков выше.').grid(row=0,column=0,sticky='w',padx=8,pady=12)
        for i,name in enumerate(chosen):
            frame=ttk.LabelFrame(grid,text=name,padding=3);frame.grid(row=i//ncol,column=i%ncol,sticky='nsew',padx=3,pady=3)
            graph=tk.Canvas(frame,bg='white',highlightthickness=1,highlightbackground='#9aa0a6',height=230 if len(chosen)>1 else 340,width=180)
            graph.pack(fill='both',expand=True);graphs[name]=graph
            bind_wheel(frame);bind_wheel(graph)
        scroll.yview_moveto(0)
    rebuild_graphs()
    ttk.Label(right,text='Диагностические события',font=('Times New Roman',14,'bold')).pack(anchor='w')
    events=tk.Text(right,height=6,wrap='word',bg='white',fg='#20252a',font=('Times New Roman',11),state='disabled');events.pack(fill='x')
    history=deque(maxlen=max(100,int(rate*60)));last=None;last_arrival=0.;start=time.monotonic();last_seq=None;lost=0
    def event(msg):
        events.configure(state='normal');events.insert('end',msg+'\n');events.see('end')
        if int(events.index('end-1c').split('.')[0])>500:events.delete('1.0','2.0')
        events.configure(state='disabled')
    warnings=WarningHistory()
    journal_error=None
    def warning_event(at, code, state):
        nonlocal journal_error
        event(f'{at}  {code}: {state}')
        try:
            path=Path(warning_path)
            new=not path.exists()
            with path.open('a',encoding='utf-8',newline='') as f:
                writer=csv.writer(f)
                if new:writer.writerow(('at','code','state','warning_count','observed_at_pc','observed_uptime_ms'))
                writer.writerow((at,code,state,warnings.count,warnings.last_at,warnings.last_uptime))
            journal_error=None
        except OSError as exc:
            journal_error=str(exc)
            event('WARNING_JOURNAL_ERROR: '+journal_error)
    def fresh():
        return last is not None and time.monotonic()-last_arrival<=max(1.5,4/rate)
    def available(row):
        return row is not None and any(row.get(k) is not None for k in ('m5','m5_reason','vz_down_mps','tilt_deg','descent_ms'))
    def acknowledge():
        if not fresh() or not available(last):
            event(now_iso()+'  WARNING_ACK_PC: отклонено — нет свежих данных')
            return
        at=now_iso(); result=warnings.acknowledge(at)
        if result:warning_event(at,*result)
        else:event(at+'  WARNING_ACK_PC: нет нового предупреждения для подтверждения')
    ack_button.configure(command=acknowledge)
    def draw(graph, group):
        graph.delete('all'); w=max(graph.winfo_width(),200);h=max(graph.winfo_height(),180)
        x0,y0,x1,y1=65,20+16*((len(GROUPS[group])-1)//2+1),w-15,h-44
        names=GROUPS[group]; vals=[v for _,r in history for k in names if (v:=_num(r,k)) is not None and math.isfinite(v)]
        lo=min(vals) if vals else 0.;hi=max(vals) if vals else 1.
        if 'vz_down_mps' in names: lo,hi=min(lo,0.),max(hi,12.)
        if 'tilt_deg' in names: lo,hi=min(lo,0.),max(hi,75.)
        if 'h_rel_m' in names: lo,hi=min(lo,-1.),max(hi,1.)
        margin=max((hi-lo)*.08,abs(hi)*.00001,.0001);lo-=margin;hi+=margin
        t1=history[-1][0] if history else 0.;t0=max(0,t1-60);t1=max(t0+1,t1)
        for i in range(5):
            y=y0+(y1-y0)*i/4;graph.create_line(x0,y,x1,y,fill='#e1e4e7');graph.create_text(x0-5,y,text=f'{hi-(hi-lo)*i/4:.5g}',anchor='e',font=('Times New Roman',10))
            x=x0+(x1-x0)*i/4;graph.create_text(x,y1+15,text=f'{t0+(t1-t0)*i/4:.1f}',font=('Times New Roman',10))
        graph.create_line(x0,y0,x0,y1,x1,y1,fill='#222',width=1.4);graph.create_text((x0+x1)/2,h-12,text='Время ПК от начала просмотра, с',font=('Times New Roman',11))
        def y_of(value): return y1-(y1-y0)*(value-lo)/(hi-lo)
        if 'vz_down_mps' in names:
            y=y_of(10); graph.create_line(x0,y,x1,y,fill='#d00000',width=2,dash=(5,3)); graph.create_text(x1-4,y-8,text='10 м/с',anchor='e',fill='#d00000',font=('Times New Roman',10,'bold'))
        if 'tilt_deg' in names:
            y=y_of(60); graph.create_line(x0,y,x1,y,fill='#d00000',width=2,dash=(5,3)); graph.create_text(x1-4,y-8,text='60°',anchor='e',fill='#d00000',font=('Times New Roman',10,'bold'))
        for j,k in enumerate(names):
            color=TRACE_COLORS[j%len(TRACE_COLORS)];prev=None;segment=[]
            def flush():
                if len(segment)>=4:graph.create_line(*segment,fill=color,width=1.8)
                elif len(segment)==2:
                    x,y=segment;graph.create_oval(x-2,y-2,x+2,y+2,fill=color,outline=color)
                segment.clear()
            for t,r in history:
                v=_num(r,k)
                if t<t0 or v is None or not math.isfinite(v):flush();prev=None;continue
                if prev is not None and t-prev>max(.75,3/rate):flush()
                segment.extend((x0+(x1-x0)*(t-t0)/(t1-t0),y_of(v)));prev=t
            flush()
            graph.create_text(x0+4+(x1-x0)/2*(j%2),10+16*(j//2),text=k,anchor='w',fill=color,font=('Times New Roman',10,'bold'))
    def tick():
        nonlocal last,last_arrival,last_seq,lost
        if stop.is_set():root.destroy();return
        for _ in range(128):
            try:m=messages.get_nowait()
            except queue.Empty:break
            if m['type']=='event':event(f"{m['at']}  {m['code']}: {m['state']}")
            elif m['type']=='sample':
                if last_seq is not None:lost+=max(0,m['seq']-last_seq-1)
                last_seq=m['seq'];last=m['row'];last_arrival=time.monotonic();history.append((m['elapsed'],last))
                if available(last):
                    at=last['pc_received_at']; change=warnings.observe(warning_of(last),at,last.get('uptime_ms'))
                    if change:warning_event(at,*change)
            elif m['type']=='status':status.set(m['text'])
        for _ in range(32):
            try:acknowledgements.get_nowait()
            except queue.Empty:break
            acknowledge()
        age=time.monotonic()-last_arrival
        if last is not None:
            stale=age>max(1.5,4/rate)
            unknown=stale or not available(last)
            flag=None if unknown else warning_of(last)
            title = 'Нет актуальных данных' if unknown else (flag or 'Нет активного предупреждения')
            if flag and warnings.ack_at:
                title += ' — ПРОСМОТРЕНО (активно)'
            warn.set(title)
            warn_label.configure(bg='#eeeeee' if unknown else ('#ffd6d6' if flag else '#e7f6ec'),fg='#555555' if unknown else ('#8a1000' if flag else '#0b6b32'))
            # Do not imply that every measurement is abnormal because an alert exists.
            # Preserve the active warning banner and the actual reported M5 status.
            hot=set()
            if not unknown and (last.get('m5') or last.get('m5_reason')):
                hot.update(('m5','m5_reason'))
            for k in keys:
                v=last.get(k);s='—' if v is None or stale else (f'{v:.5g}' if isinstance(v,float) else str(v))
                table.item(k,values=(k,s),tags=('warn',) if k in hot else ())
            table.tag_configure('warn',background='#ffd6d6',foreground='#8a1000')
            if not stale:status.set(f"ПК: {last['pc_received_at']} | Цель: {rate:g} Гц | Пропущено GUI: {lost}")
            else:status.set('Нет свежих USB-снимков; значения скрыты (команда выполняется или связь недоступна).')
        details.set('Последнее предупреждение (ПК): '+(warnings.last_at or '—')+
                    (' | uptime: '+str(warnings.last_uptime)+' мс' if warnings.last_uptime is not None else '')+
                    '\nПодтверждение: '+(warnings.ack_at or ('Не просмотрено' if warnings.last_at else '—'))+
                    ' | Событий: '+str(warnings.count)+
                    ('\nОшибка записи: '+journal_error if journal_error else ''))
        ack_button.configure(state='normal' if fresh() and available(last) and warnings.active_key is not None and warnings.ack_at is None else 'disabled')
        for group,graph in graphs.items():draw(graph,group)
        root.after(200,tick)
    def close():closed.set();root.destroy()
    root.protocol('WM_DELETE_WINDOW',close)
    try:tick();root.mainloop()
    finally:closed.set()


class LiveTelemetry:
    def __init__(self,link,lock,rate=5,path=None):
        if not 0.5<=rate<=10:raise ValueError('Telemetry rate must be 0.5–10 Hz')
        self.link=link;self.lock=lock;self.rate=rate;self.path=Path(path) if path else None
        if self.path and self.path.suffix.lower()!='.csv':raise ValueError('Expected .csv path')
        self.event_path=self.path.with_name(self.path.stem+'.events.csv') if self.path else None
        if self.path and (self.path.exists() or self.event_path.exists()):raise ValueError('Telemetry file already exists; choose a new name')
        self.warning_path=(self.path.with_name(self.path.stem+'.warnings.csv') if self.path else Path('telemetry_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]+'.warnings.csv')).resolve()
        if self.warning_path.exists():raise ValueError('Warning journal already exists; choose a new name')
        ctx=mp.get_context('spawn');self.acknowledgements=ctx.Queue(maxsize=16);self.messages=ctx.Queue(maxsize=128);self.closed=ctx.Event();self.stop_gui=ctx.Event();self.stop=threading.Event()
        self.process=ctx.Process(target=gui,args=(self.messages,self.closed,self.stop_gui,rate,self.warning_path,self.acknowledgements),daemon=True)
        self.thread=threading.Thread(target=self._run,daemon=True);self.error=None;self.samples=0
    def start(self):
        self.process.start();self.thread.start()
    def running(self):return self.thread.is_alive() and self.process.is_alive() and not self.closed.is_set()
    def acknowledge_warning(self):
        if not self.running():raise RuntimeError('Telemetry window is not running')
        try:self.acknowledgements.put_nowait(True)
        except queue.Full:raise RuntimeError('Acknowledgement queue is full')
    def send(self,m):
        try:self.messages.put_nowait(m)
        except queue.Full:pass
    def _run(self):
        previous={};start=time.monotonic();last_log=-1e9;log={};next_tick=start;fmap=None
        try:
            with ExitStack() as stack:
                writer=event_writer=None;f=ef=None
                if self.path:
                    f=stack.enter_context(self.path.open('x',newline='',encoding='utf-8'))
                    ef=stack.enter_context(self.event_path.open('x',newline='',encoding='utf-8'))
                    writer=csv.DictWriter(f,fieldnames=FIELDS);writer.writeheader();f.flush()
                    event_writer=csv.DictWriter(ef,fieldnames=('at','code','state'));event_writer.writeheader();ef.flush()
                def publish(code,state):
                    if previous.get(code)==state:return
                    previous[code]=state;m=dict(at=now_iso(),code=code,state=state)
                    if event_writer:event_writer.writerow(m);ef.flush()
                    self.send({'type':'event',**m})
                while not self.stop.is_set() and not self.closed.is_set() and self.process.is_alive():
                    if self.lock.acquire(blocking=False):
                        try:
                            if self.link.image not in (1,2):raise RuntimeError('Application image not connected')
                            row=decode(self.link.ok(0x41,timeout=.6));row['pc_received_at']=now_iso()
                            if fmap is None:
                                try: fmap=self.link.fields()
                                except Exception: fmap={}
                            for key in FUSION:
                                entry=fmap.get(key) if fmap else None
                                row[key]=self.link.field_value(entry) if entry else None
                            if row.get('m5') is not None:
                                reason=int(row.get('m5_reason') or 0)
                                why='+'.join(n for n,b in (('descent',1),('tilt',2)) if reason & b)
                                publish('M5_PAD', ('HIGH '+why).strip() if row['m5'] else 'LOW')
                            if time.monotonic()-last_log>=1:
                                try:log=status_fields(self.link.log_info());publish('LOG_STATUS','AVAILABLE')
                                except Exception:log={};publish('LOG_STATUS','UNAVAILABLE')
                                last_log=time.monotonic()
                            row.update(log);publish('USB','CONNECTED')
                            for code,state in health_states(row).items():publish(code,state)
                            if writer:writer.writerow(row);f.flush()
                            self.samples+=1;self.send(dict(type='sample',seq=self.samples,elapsed=time.monotonic()-start,row=row))
                        except Exception as exc:
                            log={};last_log=-1e9;publish('USB','UNAVAILABLE: '+str(exc));self.send(dict(type='status',text='USB: '+str(exc)))
                        finally:self.lock.release()
                    next_tick=max(next_tick+1/self.rate,time.monotonic());self.stop.wait(max(0,next_tick-time.monotonic()))
        except Exception as exc:
            self.error=str(exc);self.send(dict(type='event',at=now_iso(),code='PC_TELEMETRY',state=self.error))
    def close(self):
        self.stop.set();self.stop_gui.set();self.thread.join(timeout=4)
        self.process.join(timeout=2)
        if self.process.is_alive():self.process.terminate();self.process.join(timeout=1)
        self.messages.cancel_join_thread();self.messages.close()
        self.acknowledgements.cancel_join_thread();self.acknowledgements.close()
