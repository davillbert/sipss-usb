#!/usr/bin/env python3
"""Offline viewer for SIPSS v0.7 sensors.csv. No connection to hardware."""
import argparse
import json
import warnings
import webbrowser
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation
from plotly.offline import get_plotlyjs

G = 9.80665
ACC = ['ax_g', 'ay_g', 'az_g']
GYR = ['gx_dps', 'gy_dps', 'gz_dps']
FLAGS = ['imu_init', 'baro_init', 'imu_valid', 'baro_valid']
COLS = ['record', 'uptime_ms', 'imu_id', 'baro_id', 'baro_addr', *FLAGS,
        'imu_temp_c', *ACC, *GYR, 'baro_temp_c', 'pressure_pa']


def flag_value(v):
    if pd.isna(v):
        return np.nan
    return {'true': 1, 'false': 0, '1': 1, '0': 0, '1.0': 1, '0.0': 0}.get(str(v).strip().lower(), np.nan)


def read_log(path):
    df = pd.read_csv(path, encoding='utf-8-sig')
    df.columns = df.columns.str.strip()
    missing = set(COLS) - set(df.columns)
    if missing:
        raise ValueError('Нет столбцов: ' + ', '.join(sorted(missing)))
    if df.empty:
        raise ValueError('Журнал пуст. Запишите и скачайте непустой sensors.csv.')
    for c in COLS:
        if c in FLAGS:
            df[c] = df[c].map(flag_value)
        else:
            df[c] = pd.to_numeric(df[c], errors='coerce')
    if df.uptime_ms.isna().any() or not np.isfinite(df.uptime_ms).all():
        raise ValueError('Некорректные значения uptime_ms.')
    if (df.uptime_ms.diff().dropna() <= 0).any():
        raise ValueError('uptime_ms не возрастает. Разделите записи разных запусков платы.')
    df['t'] = (df.uptime_ms - df.uptime_ms.iloc[0]) / 1000.0
    # Preserve missing values; never substitute zeros for invalid measurements.
    df.loc[df.imu_valid != 1, ['imu_temp_c', *ACC, *GYR]] = np.nan
    df.loc[df.baro_valid != 1, ['baro_temp_c', 'pressure_pa']] = np.nan
    df.replace([np.inf, -np.inf], np.nan, inplace=True)
    return df


def align_up(v):
    """Minimum rotation taking the initial accelerometer vector to +Z."""
    u = np.asarray(v, float) / np.linalg.norm(v)
    z = np.array([0., 0., 1.])
    axis = np.cross(u, z)
    s = np.linalg.norm(axis)
    c = np.clip(u @ z, -1., 1.)
    if s < 1e-10:
        return Rotation.identity() if c > 0 else Rotation.from_rotvec([np.pi, 0, 0])
    return Rotation.from_rotvec(axis / s * np.arctan2(s, c))


def estimate(df, stationary_seconds=1.0):
    """Illustrative short bench segment only. No absolute position or heading."""
    t = df.t.to_numpy(float)
    a = df[ACC].to_numpy(float)
    w = df[GYR].to_numpy(float)
    n = len(t)
    dt = np.diff(t)
    nominal = float(np.median(dt)) if n > 1 else 0.
    # No integration over missing samples or long pauses.
    gap_limit = max(0.25, 3 * nominal)
    valid = np.isfinite(a).all(1) & np.isfinite(w).all(1) & (df.imu_valid.to_numpy() == 1)
    runs = []
    start = None
    for i in range(n):
        if start is not None and (not valid[i] or (i > 0 and dt[i-1] > gap_limit)):
            runs.append((start, i))
            start = None
        if valid[i] and start is None:
            start = i
    if start is not None:
        runs.append((start, n))
    pos = np.full((n, 3), np.nan)
    vel = pos.copy()
    lin = pos.copy()
    euler = pos.copy()
    mats = np.full((n, 3, 3), np.nan)
    messages = []
    if not runs:
        messages.append('Нет непрерывных валидных измерений IMU; 3D-оценка недоступна.')
    else:
        lo, hi = max(runs, key=lambda r: t[r[1]-1] - t[r[0]])
        if len(runs) > 1:
            messages.append('3D-оценка только для самого длинного непрерывного участка; разрывы не интегрируются.')
        if hi - lo < 2:
            messages.append('Для расчёта движения недостаточно отсчётов.')
        elif np.linalg.norm(a[lo]) < 0.1:
            messages.append('Невозможно оценить начальный наклон по акселерометру.')
        else:
            idx = np.arange(lo, hi)
            cal = idx[t[idx] - t[lo] <= stationary_seconds] if stationary_seconds > 0 else idx[:0]
            if len(cal) >= 3 and np.linalg.norm(a[cal].mean(0)) > 0.1:
                initial = a[cal].mean(0)
                bias = w[cal].mean(0)
                messages.append(f'Первые {stationary_seconds:g} с участка приняты за покой; смещение гироскопа оценено по {len(cal)} отсчётам.')
                if np.max(np.std(a[cal], axis=0)) > .05 or np.max(np.std(w[cal], axis=0)) > 2:
                    messages.append('ВНИМАНИЕ: начальный участок похож на движение. Оценка может быть недостоверной; задайте --stationary 0.')
            else:
                initial = a[lo]
                bias = np.zeros(3)
                messages.append('Смещение гироскопа не оценивалось; начальный наклон взят из первого отсчёта.')
            r = align_up(initial)
            # The absolute heading is unknown, and velocity starts at zero by assumption.
            pos[lo] = 0
            vel[lo] = 0
            mats[lo] = r.as_matrix()
            lin[lo] = G * (r.apply(a[lo]) - [0, 0, 1])
            for i in range(lo + 1, hi):
                d = t[i] - t[i-1]
                omega = np.deg2rad((w[i-1] + w[i]) / 2 - bias)
                r = r * Rotation.from_rotvec(omega * d)
                mats[i] = r.as_matrix()
                lin[i] = G * (r.apply(a[i]) - [0, 0, 1])
                vel[i] = vel[i-1] + (lin[i-1] + lin[i]) * d / 2
                pos[i] = pos[i-1] + (vel[i-1] + vel[i]) * d / 2
            with warnings.catch_warnings():
                warnings.simplefilter('ignore', UserWarning)
                euler[lo:hi] = Rotation.from_matrix(mats[lo:hi]).as_euler('xyz', degrees=True)
            messages.append(f'Участок оценки: {t[lo]:.2f}–{t[hi-1]:.2f} с. Начальные координаты и скорость приняты нулевыми. Абсолютный азимут неизвестен.')
    df = df.copy()
    df['acc_norm_g'] = np.linalg.norm(a, axis=1)
    df['gyro_norm_dps'] = np.linalg.norm(w, axis=1)
    df['temp_delta_c'] = df.imu_temp_c - df.baro_temp_c
    df['pressure_hpa'] = df.pressure_pa / 100
    # Relative barometric height for visual comparison, NOT fused into the trajectory.
    p = df.pressure_pa.where(df.pressure_pa > 0)
    p0 = p.dropna().iloc[0] if p.notna().any() else np.nan
    df['baro_rel_m'] = 44330 * (1 - (p / p0) ** 0.1903)
    for j, axis in enumerate('xyz'):
        df[f'pos_{axis}_m'] = pos[:, j]
        df[f'vel_{axis}_ms'] = vel[:, j]
        df[f'lin_{axis}_ms2'] = lin[:, j]
    for j, axis in enumerate(['roll', 'pitch', 'yaw']):
        df[axis + '_deg'] = euler[:, j]
    return df, mats, messages, nominal


GROUPS = [
    ('temp', 'Температуры IMU и барометра', '°C', ['imu_temp_c','baro_temp_c'], True),
    ('acc', 'Акселерометр', 'g', ACC, True),
    ('gyro', 'Гироскоп', '°/с', GYR, True),
    ('pressure', 'Давление', 'Па', ['pressure_pa'], True),
    ('norma', 'Модуль ускорения', 'g', ['acc_norm_g'], False),
    ('normw', 'Модуль угловой скорости', '°/с', ['gyro_norm_dps'], False),
    ('tdelta', 'Разность температур IMU − BARO', '°C', ['temp_delta_c'], False),
    ('height', 'Относительная барометрическая высота (оценка)', 'м', ['baro_rel_m'], False),
    ('angles', 'Ориентация (относительная оценка)', '°', ['roll_deg','pitch_deg','yaw_deg'], False),
    ('pos', 'Координаты (оценка с дрейфом)', 'м', ['pos_x_m','pos_y_m','pos_z_m'], False),
    ('vel', 'Скорость (оценка с дрейфом)', 'м/с', ['vel_x_ms','vel_y_ms','vel_z_ms'], False),
    ('lin', 'Линейное ускорение (расчёт)', 'м/с²', ['lin_x_ms2','lin_y_ms2','lin_z_ms2'], False),
    ('flags', 'Флаги инициализации и достоверности', '0 / 1', FLAGS, False),
    ('ids', 'Идентификаторы и адрес датчиков', 'код', ['imu_id','baro_id','baro_addr'], False),
    ('seq', 'Номер записи', '№', ['record'], False),
]

HTML = r'''<!doctype html><html lang="ru"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>SIPSS · Sensor Dashboard</title>
<style>
:root{color-scheme:dark;--bg:#101722;--card:#182333;--border:#29394c;--ink:#e8eff9;--muted:#a8b9cf;--accent:#69d9c6}*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px system-ui,sans-serif}header,main{max-width:1600px;margin:auto;padding:20px 28px}header{padding-bottom:0}h1{font-size:27px;margin:0 0 5px}h2{font-size:17px;margin:0 0 12px}p{margin:8px 0;color:var(--muted);line-height:1.5}small{color:var(--muted)}.tag{font-size:11px;color:var(--accent);letter-spacing:1.5px;font-weight:700}.card{background:var(--card);border:1px solid var(--border);border-radius:12px;padding:14px;min-width:0}.stats{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin:15px 0}.stat strong{font-size:22px;display:block;margin-top:5px;font-variant-numeric:tabular-nums}.top{display:grid;grid-template-columns:minmax(0,2.2fr) minmax(240px,1fr);gap:12px}.plot{width:100%;height:260px}.three{height:490px}.graphs{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px;margin-top:14px}.controls{margin:14px 0}.row{display:flex;flex-wrap:wrap;align-items:center;gap:10px}button,select{background:#223348;border:1px solid #405773;color:var(--ink);border-radius:6px;padding:8px 12px;cursor:pointer}button:hover{border-color:var(--accent)}input[type=range]{flex:1;min-width:130px;accent-color:var(--accent)}.checks{display:flex;flex-wrap:wrap;gap:7px;margin-top:11px}.checks label{background:#223348;border:1px solid #33475e;border-radius:7px;padding:6px 9px;cursor:pointer}.checks input{accent-color:var(--accent)}.warning{color:#f2cc88;font-size:13px}.readout{display:grid;grid-template-columns:1fr auto;gap:8px;font-variant-numeric:tabular-nums}.readout span:nth-child(2n){text-align:right;color:#c6f2ed}#notes{font-size:12px}.hidden{display:none!important}@media(max-width:850px){.top,.graphs{grid-template-columns:1fr}.stats{grid-template-columns:repeat(2,1fr)}header,main{padding:15px}.three{height:420px}}
</style><script>__PLOTLY__</script></head><body><header><div class="tag">SIPSS / SPEEDYBEE F405 V4 · OFFLINE VIEWER</div><h1>Дашборд измерений</h1><p id="filename"></p><p class="warning">3D-траектория — экспериментальная оценка по IMU с накоплением ошибки, не измеренные координаты. Барометрическая высота показана отдельно.</p></header><main>
<div class="stats" id="stats"></div><div class="top"><section class="card"><div class="row" style="justify-content:space-between"><h2>Пространственное движение платы</h2><select id="projection" aria-label="Проекция"><option value="3d">3D</option><option value="xy">XY</option><option value="xz">XZ</option><option value="yz">YZ</option></select></div><div id="trajectory" class="plot three"></div><small>Клик по точке — переход по времени. Цветные оси показывают оценку ориентации X / Y / Z в текущий момент; длина осей условная.</small></section><section class="card"><h2>Текущий отсчёт</h2><div id="readout" class="readout"></div><hr style="border:0;border-top:1px solid var(--border);margin:16px 0"><div id="notes"></div></section></div>
<section class="card controls"><div class="row"><button id="play">▶ Воспроизвести</button><button id="reset">В начало</button><input id="time" type="range" min="0" step="1" value="0"><strong id="clock"></strong><select id="speed" aria-label="Скорость воспроизведения"><option value="0.5">0,5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="5">5×</option></select></div></section>
<section class="card"><h2>Графики на странице</h2><div class="row"><button id="all">Все</button><button id="default">Основные</button><button id="none">Скрыть все</button><button id="resetzoom">Сброс масштаба</button></div><div class="checks" id="checks"></div><p>Галочки добавляют и убирают графики. Клик по легенде скрывает отдельный канал; клик по графику синхронизирует текущий отсчёт. Масштаб времени общий для открытых графиков.</p></section><div class="graphs" id="graphs"></div></main>
<script>
const D=__DATA__, G=__GROUPS__, N=D.t.length, COLORS=['#63b3ff','#f5a56b','#68d7a9','#d6a4ff','#f4d16d','#f184ab'];
const $=id=>document.getElementById(id), fmt=(v,d=3)=>v===null||v===undefined?'—':Number(v).toFixed(d); const config={responsive:true,displaylogo:false,scrollZoom:true};
const base={paper_bgcolor:'#182333',plot_bgcolor:'#182333',font:{color:'#d5e1ee',size:11},margin:{l:58,r:15,t:12,b:43},legend:{orientation:'h',y:1.08,x:0},hovermode:'x unified',xaxis:{title:'Время, с',gridcolor:'#29394c',zerolinecolor:'#405773'},yaxis:{gridcolor:'#29394c',zerolinecolor:'#405773'}};
$('filename').textContent=D.filename;$('notes').textContent=D.notes.join(' ');$('time').max=N-1;
function stat(label,value){let el=document.createElement('div');el.className='card stat';let s=document.createElement('small');s.textContent=label;let v=document.createElement('strong');v.textContent=value;el.append(s,v);$('stats').append(el)}
stat('Записей',N);stat('Длительность',fmt(D.t[N-1],2)+' с');stat('Медианная частота',D.nominal?fmt(1/D.nominal,1)+' Гц':'—');stat('Валидные IMU / BARO',D.imu_valid.filter(v=>v===1).length+' / '+D.baro_valid.filter(v=>v===1).length);
let current=0, playing=false, anchor=0, startClock=0, sync=false, zoom=null;const ready=new Set();let trajReady=false, projection='3d';
function nearest(t){let l=0,r=N-1;while(l<r){let m=(l+r)>>1;if(D.t[m]<t)l=m+1;else r=m}return l>0&&Math.abs(D.t[l-1]-t)<Math.abs(D.t[l]-t)?l-1:l}
function marker(i){let x=D.pos_x_m[i],y=D.pos_y_m[i],z=D.pos_z_m[i];return x===null?[[],[],[]]:[[x],[y],[z]]}
const coords=[D.pos_x_m,D.pos_y_m,D.pos_z_m];const finite=coords.map(a=>a.filter(v=>v!==null));const extent=Math.max(0.05,...finite.map(a=>a.length?Math.max(...a)-Math.min(...a):0));const axisLen=extent*.13;
function axes(i,j){let p=coords.map(a=>a[i]),m=D.rotation[i];if(p.some(v=>v===null)||!m)return [[],[],[]];return p.map((v,k)=>[v,v+axisLen*m[k][j]])}
let traces=[{type:'scatter3d',mode:'lines+markers',x:coords[0],y:coords[1],z:coords[2],name:'Расчётная траектория',customdata:D.t,connectgaps:false,line:{color:'#6da9f5',width:4},marker:{size:2,color:D.t,colorscale:'Viridis',showscale:true,colorbar:{title:'с',thickness:10}},hovertemplate:'t=%{customdata:.2f} с<br>X=%{x:.3f}<br>Y=%{y:.3f}<br>Z=%{z:.3f}<extra></extra>'},{type:'scatter3d',mode:'markers',name:'Текущий отсчёт',x:[],y:[],z:[],marker:{size:6,color:'#fff'}}];
['X','Y','Z'].forEach((a,j)=>traces.push({type:'scatter3d',mode:'lines',name:'Ось '+a,x:[],y:[],z:[],line:{width:6,color:['#ff726f','#68d7a9','#63b3ff'][j]},hoverinfo:'skip'}));
const sceneAxis=title=>({title,gridcolor:'#405773',backgroundcolor:'#182333',showbackground:true,zerolinecolor:'#6b8099'});
function canGL(){try{const c=document.createElement('canvas');return !!(c.getContext('webgl2')||c.getContext('webgl'))}catch(e){return false}}
function dim(){return projection==='xz'?[0,2]:projection==='yz'?[1,2]:[0,1]}
function drawTrajectory(){trajReady=false;const is3=projection==='3d';let td=traces,layout={...base,margin:{l:0,r:0,t:0,b:0},uirevision:'keep',scene:{xaxis:sceneAxis('X, м'),yaxis:sceneAxis('Y, м'),zaxis:sceneAxis('Z, м'),aspectmode:'data'},legend:{orientation:'h',y:0}};
if(!is3){let [a,b]=dim(),names=['X','Y','Z'];td=traces.map((tr,i)=>({...tr,type:'scatter',x:i===0?coords[a]:[],y:i===0?coords[b]:[],z:undefined,hovertemplate:i===0?'t=%{customdata:.2f} с<br>%{x:.3f} м / %{y:.3f} м<extra></extra>':undefined}));layout={...base,uirevision:projection,xaxis:{...base.xaxis,title:names[a]+', м'},yaxis:{...base.yaxis,title:names[b]+', м',scaleanchor:'x',scaleratio:1}};}
Plotly.react('trajectory',td,layout,config).then(()=>{trajReady=true;update(current);let el=$('trajectory');el.removeAllListeners('plotly_click');el.on('plotly_click',e=>{let v=e.points[0].customdata;if(typeof v==='number'){pause();update(nearest(v))}})});}
if(!canGL()){projection='xy';$('projection').value='xy';$('projection').querySelector('[value="3d"]').disabled=true;$('notes').textContent+=' WebGL недоступен: используйте проекции XY / XZ / YZ.';}
$('projection').onchange=e=>{projection=e.target.value;drawTrajectory()};drawTrajectory();
function cursor(i){return [{type:'line',xref:'x',yref:'paper',x0:D.t[i],x1:D.t[i],y0:0,y1:1,line:{color:'#f5d27a',width:1.5,dash:'dot'}}]}
function update(i){current=Math.max(0,Math.min(N-1,i));$('time').value=current;$('clock').textContent=fmt(D.t[current],2)+' с · '+(current+1)+'/'+N;
 let fields=[['Температура IMU',D.imu_temp_c[current],' °C'],['Температура BARO',D.baro_temp_c[current],' °C'],['Давление',D.pressure_pa[current],' Па'],['Ускорение |a|',D.acc_norm_g[current],' g'],['Скорость вращения |ω|',D.gyro_norm_dps[current],' °/с'],['X (оценка)',D.pos_x_m[current],' м'],['Y (оценка)',D.pos_y_m[current],' м'],['Z (оценка)',D.pos_z_m[current],' м'],['Roll (оценка)',D.roll_deg[current],' °'],['Pitch (оценка)',D.pitch_deg[current],' °'],['Yaw (относ.)',D.yaw_deg[current],' °']];$('readout').replaceChildren();for(let [k,v,u] of fields){let a=document.createElement('span'),b=document.createElement('span');a.textContent=k;b.textContent=v===null?'—':fmt(v,3)+u;$('readout').append(a,b)}
 if(trajReady){const vv=[marker(current),...Array.from({length:3},(_,j)=>axes(current,j))];const [a,b]=dim();Plotly.restyle('trajectory',projection==='3d'?{x:vv.map(v=>v[0]),y:vv.map(v=>v[1]),z:vv.map(v=>v[2])}:{x:vv.map(v=>v[a]),y:vv.map(v=>v[b])},[1,2,3,4]);}
 for(const id of ready){if(!$('card-'+id).classList.contains('hidden'))Plotly.relayout('plot-'+id,{shapes:cursor(current)})}
}
function pause(){playing=false;$('play').textContent='▶ Воспроизвести'}
function tick(ts){if(!playing)return;let target=anchor+(ts-startClock)/1000*Number($('speed').value);const next=nearest(target);if(next!==current)update(next);if(target>=D.t[N-1])pause();else requestAnimationFrame(tick)}
$('play').onclick=()=>{if(playing){pause();return}if(current===N-1)update(0);playing=true;anchor=D.t[current];startClock=performance.now();$('play').textContent='⏸ Пауза';requestAnimationFrame(tick)};
$('reset').onclick=()=>{pause();update(0)};$('time').oninput=e=>{pause();update(Number(e.target.value))};$('speed').onchange=()=>{if(playing){anchor=D.t[current];startClock=performance.now()}};
function show(group,yes){let [id,title,unit,keys]=group;let card=$('card-'+id);card.classList.toggle('hidden',!yes);if(!yes)return;if(ready.has(id)){Plotly.Plots.resize('plot-'+id);Plotly.relayout('plot-'+id,{shapes:cursor(current),...(zoom?{'xaxis.range':zoom}:{'xaxis.autorange':true})});return}
 let data=keys.map((k,j)=>({type:'scatter',mode:'lines+markers',marker:{size:3},x:D.t,y:D[k],name:k,connectgaps:false,line:{color:COLORS[j%COLORS.length],width:1.7,shape:id==='flags'?'hv':'linear'}}));
 if(id==='norma')data.push({x:[D.t[0],D.t[N-1]],y:[1,1],name:'1 g',mode:'lines',line:{dash:'dot',color:'#b7c6d7'}});
 Plotly.newPlot('plot-'+id,data,{...base,xaxis:{...base.xaxis,...(zoom?{range:zoom}:{})},yaxis:{...base.yaxis,title:unit,...(id==='flags'?{range:[-.1,1.1],dtick:1}:{})},shapes:cursor(current)},config).then(()=>{ready.add(id);let p=$('plot-'+id);p.on('plotly_click',e=>{pause();update(nearest(e.points[0].x))});p.on('plotly_relayout',e=>{if(sync)return;let r=e['xaxis.range']||(e['xaxis.range[0]']!==undefined?[e['xaxis.range[0]'],e['xaxis.range[1]']]:null);if(!r&&!e['xaxis.autorange'])return;zoom=r;sync=true;Promise.all([...ready].filter(k=>k!==id&&!$('card-'+k).classList.contains('hidden')).map(k=>Plotly.relayout('plot-'+k,r?{'xaxis.range':r}:{'xaxis.autorange':true}))).finally(()=>{sync=false})})})}
for(let g of G){let [id,title,unit,keys,on]=g;let label=document.createElement('label'),input=document.createElement('input');input.type='checkbox';input.id='check-'+id;input.checked=on;input.onchange=()=>show(g,input.checked);label.append(input,document.createTextNode(' '+title));$('checks').append(label);let card=document.createElement('section');card.className='card hidden';card.id='card-'+id;let h=document.createElement('h2');h.textContent=title;let plot=document.createElement('div');plot.className='plot';plot.id='plot-'+id;card.append(h,plot);$('graphs').append(card);if(on)show(g,true)}
function select(mode){for(let g of G){let on=mode==='all'||(mode==='default'&&g[4]);$('check-'+g[0]).checked=on;show(g,on)}}$('all').onclick=()=>select('all');$('default').onclick=()=>select('default');$('none').onclick=()=>select('none');$('resetzoom').onclick=()=>{zoom=null;sync=true;Promise.all([...ready].map(k=>Plotly.relayout('plot-'+k,{'xaxis.autorange':true}))).finally(()=>{sync=false})};update(0);
</script></body></html>'''


def write_dashboard(df, mats, messages, nominal, filename, out):
    data = json.loads(df.to_json(orient='records', double_precision=10))
    cols = {c: [row[c] for row in data] for c in df.columns}
    cols.update(rotation=[m.tolist() if np.isfinite(m).all() else None for m in mats],
                notes=messages, nominal=nominal, filename=filename)
    # Prevent embedded file names from closing the script tag.
    payload = json.dumps(cols, ensure_ascii=False, allow_nan=False).replace('<', '\\u003c')
    html = HTML.replace('__DATA__', payload).replace('__GROUPS__', json.dumps(GROUPS, ensure_ascii=False)).replace('__PLOTLY__', get_plotlyjs())
    Path(out).write_text(html, encoding='utf-8')


def demo(path):
    t = np.arange(0, 12, .1)
    df = pd.DataFrame({c: np.zeros(len(t)) for c in COLS})
    df['record'] = np.arange(len(t)); df['uptime_ms'] = (t * 1000).round().astype(int)
    df['imu_id']=71; df['baro_id']=16; df['baro_addr']=118
    for c in FLAGS: df[c] = True
    df['az_g'] = 1; df['ax_g'] = .08 * np.sin((t-2)*2) * ((t>=2)&(t<6))
    df['ay_g']=.05*np.sin((t-3)*2)*((t>=3)&(t<7)); df['az_g']+=.04*np.sin((t-4)*2)*((t>=4)&(t<8));
    df['imu_temp_c']=38 + .2*t; df['baro_temp_c']=16+.03*t
    df['pressure_pa']=97500+2*np.sin(t)
    df.to_csv(path,index=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input', nargs='?', default='sensors.csv')
    p.add_argument('-o','--output', default='sipss_dashboard.html')
    p.add_argument('--stationary', type=float, default=1., help='Assumed initial stationary interval, seconds; 0 disables bias estimate')
    p.add_argument('--no-open', action='store_true')
    p.add_argument('--demo', action='store_true', help='Generate a synthetic demo instead of using real data')
    args=p.parse_args()
    if not np.isfinite(args.stationary) or args.stationary<0: p.error('--stationary must be finite and nonnegative')
    path=Path(args.input)
    if args.demo:
        path=Path('sipss_demo_synthetic.csv'); demo(path)
    try:
        df=read_log(path)
        df,mats,notes,dt=estimate(df,args.stationary)
        if args.demo: notes.insert(0,'СИНТЕТИЧЕСКИЕ ДАННЫЕ — только демонстрация интерфейса.')
        write_dashboard(df,mats,notes,dt,('ДЕМО · ' if args.demo else '')+path.name,args.output)
    except (OSError,ValueError) as exc:
        p.exit(1, f'Ошибка: {exc}\n')
    out=Path(args.output).resolve(); print(f'HTML: {out} ({len(df)} records)')
    if not args.no_open: webbrowser.open(out.as_uri())

if __name__=='__main__': main()
