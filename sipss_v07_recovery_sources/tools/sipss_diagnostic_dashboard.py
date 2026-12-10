#!/usr/bin/env python3
"""Offline sensor-log inspection. No hardware, UART, or actuator interface."""
import argparse, html, json
from pathlib import Path
import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.offline import get_plotlyjs

ACC=['ax_g','ay_g','az_g']; GYR=['gx_dps','gy_dps','gz_dps']

def scalar_kf(t,z,q,r):
    """Random-walk scalar smoother (causal); q=variance/s, r=measurement variance.
    Missing measurements are not filled; estimates are displayed only at observations.
    """
    t=np.asarray(t,float); z=np.asarray(z,float)
    if q<0 or r<=0 or not np.isfinite([q,r]).all(): raise ValueError('q >= 0, r > 0')
    out=np.full(len(z),np.nan); residual=out.copy(); sig=out.copy()
    x=None; p=r; last=None
    for i in np.flatnonzero(np.isfinite(z)):
        if x is None: x=z[i]; p=r
        else:
            p+=q*(t[i]-last); residual[i]=z[i]-x
            k=p/(p+r); x+=k*residual[i]; p=(1-k)**2*p+k*k*r
        out[i]=x; sig[i]=np.sqrt(p); last=t[i]
    return out,residual,sig

def read(path):
    d=pd.read_csv(path,encoding='utf-8-sig'); d.columns=d.columns.str.strip()
    required=['record','uptime_ms','imu_valid','baro_valid','imu_temp_c','baro_temp_c','pressure_pa',*ACC,*GYR]
    missing=set(required)-set(d.columns)
    if missing: raise ValueError('Missing columns: '+', '.join(sorted(missing)))
    if d.empty: raise ValueError('Empty log')
    for c in ['record','uptime_ms','imu_temp_c','baro_temp_c','pressure_pa',*ACC,*GYR]:
        d[c]=pd.to_numeric(d[c],errors='coerce').replace([np.inf,-np.inf],np.nan)
    if not np.isfinite(d.uptime_ms).all() or (d.uptime_ms.diff().dropna()<=0).any(): raise ValueError('Time must be strictly increasing; split sessions')
    for c in ['imu_valid','baro_valid','imu_init','baro_init']:
        if c in d: d[c]=d[c].astype(str).str.lower().str.strip().map({'true':1,'false':0,'1':1,'0':0,'1.0':1,'0.0':0})
    d.loc[d.imu_valid!=1,['imu_temp_c',*ACC,*GYR]]=np.nan
    d.loc[d.baro_valid!=1,['baro_temp_c','pressure_pa']]=np.nan
    d.loc[d.pressure_pa<=0,'pressure_pa']=np.nan
    d['t']=(d.uptime_ms-d.uptime_ms.iloc[0])/1000
    d['dt_ms']=d.uptime_ms.diff(); d['record_step']=d.record.diff()
    d['acc_norm_g']=np.linalg.norm(d[ACC],axis=1); d['gyro_norm_dps']=np.linalg.norm(d[GYR],axis=1)
    d['temp_delta_c']=d.imu_temp_c-d.baro_temp_c
    d['baro_dt_ms']=d.uptime_ms.where(d.pressure_pa.notna()).dropna().diff()
    d['baro_age_ms']=d.uptime_ms-d.uptime_ms.where(d.pressure_pa.notna()).ffill()
    return d

def process(d,q_pressure=1.,r_pressure=9.,q_temp=.01,r_temp=.04):
    d=d.copy()
    for c,q,r in [('pressure_pa',q_pressure,r_pressure),('imu_temp_c',q_temp,r_temp),('baro_temp_c',q_temp,r_temp)]:
        d[c+'_kf'],d[c+'_innovation'],d[c+'_sigma']=scalar_kf(d.t,d[c],q,r)
    p=d.pressure_pa.dropna(); p0=p.iloc[0] if len(p) else np.nan
    for c,new in [('pressure_pa','baro_rel_m'),('pressure_pa_kf','baro_rel_m_kf')]:
        d[new]=44330*(1-(d[c]/p0)**.1903)
    return d

def render(d,path,source,params):
    t=d.t; groups=[
    ('acc','Акселерометр, g',ACC,True),('gyro','Гироскоп, °/с',GYR,True),
    ('an','Модуль удельной силы, g',['acc_norm_g'],True),('gn','Модуль угловой скорости, °/с',['gyro_norm_dps'],True),
    ('p','Давление: исходное и KF, Па',['pressure_pa','pressure_pa_kf'],True),
    ('h','Относительная барометрическая высота, м (не траектория)',['baro_rel_m','baro_rel_m_kf'],True),
    ('ti','Температура IMU, °C',['imu_temp_c','imu_temp_c_kf'],True),('tb','Температура барометра, °C',['baro_temp_c','baro_temp_c_kf'],True),
    ('td','Разность температур, °C',['temp_delta_c'],False),('res','Невязка давления, Па',['pressure_pa_innovation'],False),
    ('unc','Модельное σ давления, Па (не паспортная точность)',['pressure_pa_sigma'],False),
    ('dt','Интервалы записей и обновлений, мс',['dt_ms','baro_dt_ms'],True),('age','Возраст последнего давления, мс',['baro_age_ms'],False),
    ('flags','Флаги журнала (не признак аварии)',['imu_init','baro_init','imu_valid','baro_valid'],True),('seq','Приращение номера записи',['record_step'],False)]
    panels=[]; checks=[]; specs=[]
    for key,title,cols,on in groups:
        fig=go.Figure()
        for c in cols:
            if c not in d: continue
            mask=d[c].notna(); sparse=c.startswith(('pressure_pa','baro_temp_c','baro_rel_m','baro_dt_ms','temp_delta_c'))
            # Sparse barometer readings are plotted as markers; filtered samples can be connected for visual comparison.
            kf=c.endswith('_kf'); mode='lines+markers' if kf and sparse else ('markers' if sparse else 'lines')
            xx=t[mask] if sparse else t; yy=d[c][mask] if sparse else d[c]
            fig.add_trace(go.Scatter(x=xx.tolist(),y=yy.tolist(),mode=mode,name=c,connectgaps=False,marker={'size':4},line={'width':2 if kf else 1.2}))
        fig.update_layout(template='plotly_dark',paper_bgcolor='#172333',plot_bgcolor='#172333',height=310,margin=dict(l=60,r=22,t=42,b=44),title=title,xaxis_title='Время, с',legend=dict(orientation='h',y=1.02,x=0),hovermode='x unified',uirevision='keep')
        specs.append((key,json.loads(fig.to_json())))
        panels.append(f'<section class="card" id="card-{key}"'+('' if on else ' hidden')+f'><div id="plot-{key}"></div></section>')
        checks.append(f'<label><input type="checkbox" data-key="{key}" '+('checked' if on else '')+f'> {html.escape(title)}</label>')
    n=len(d); dur=t.iloc[-1]; bp=int(d.pressure_pa.count()); im=int((d.imu_valid==1).sum()); missing=int((d.record_step.dropna()!=1).sum());
    stats=f'<b>{n}</b> записей · <b>{dur:.2f}</b> с · IMU valid: <b>{im}/{n}</b> · давление: <b>{bp}/{n}</b> · нарушения последовательности: <b>{missing}</b>'
    page='''<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>SIPSS — офлайн диагностика измерений</title><style>body{background:#101722;color:#e8eff9;font:15px system-ui;margin:24px auto;padding:0 20px;max-width:1500px}p{line-height:1.5;color:#b8c9db}.card{background:#172333;border:1px solid #304258;border-radius:12px;padding:10px;min-width:0}.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}label{display:inline-block;padding:7px 10px;margin:3px;background:#223348;border-radius:6px}button{padding:7px 12px;margin:4px;background:#223348;border:1px solid #52647a;color:white;border-radius:6px}h1{font-size:26px}input{accent-color:#6bd9c4}@media(max-width:850px){.grid{grid-template-columns:1fr}}</style><script>__JS__</script><h1>SIPSS / Офлайн диагностика измерений</h1><p>Файл: __SOURCE__</p><p>__STATS__</p><p>Исходные точки сохранены. KF — иллюстративное сглаживание отдельных каналов, не оценка полёта или положение. Пропуски не заполняются нулями. Данные не предназначены для принятия решения о срабатывании исполнительных устройств.</p><p>Параметры модели: __PARAMS__</p><div class="card"><button id="all">Все графики</button><button id="none">Скрыть все</button><button id="reset">Сброс масштаба</button><div id="checks">__CHECKS__</div></div><br><div class="grid">__PANELS__</div><script>const specs=__SPECS__;let sync=false;const ready=new Set();async function init(key){if(ready.has(key))return;const spec=specs.find(s=>s[0]===key)[1];const el=document.getElementById('plot-'+key);await Plotly.newPlot(el,spec.data,spec.layout,{responsive:true,displaylogo:false});ready.add(key);el.on('plotly_relayout',async e=>{if(sync)return;let update={};if(e['xaxis.range[0]']!==undefined){update['xaxis.range']=[e['xaxis.range[0]'],e['xaxis.range[1]']]}else if(e['xaxis.range']){update['xaxis.range']=e['xaxis.range']}else if(e['xaxis.autorange']){update['xaxis.autorange']=true}else return;sync=true;try{await Promise.all([...ready].filter(k=>k!==key).map(k=>Plotly.relayout('plot-'+k,update)))}finally{sync=false}})}async function toggle(c){const k=c.dataset.key;document.getElementById('card-'+k).hidden=!c.checked;if(c.checked){await init(k);Plotly.Plots.resize(document.getElementById('plot-'+k))}}const checks=[...document.querySelectorAll('input[data-key]')];checks.forEach(c=>{c.onchange=()=>toggle(c);toggle(c)});document.getElementById('all').onclick=()=>checks.forEach(c=>{c.checked=true;toggle(c)});document.getElementById('none').onclick=()=>checks.forEach(c=>{c.checked=false;toggle(c)});document.getElementById('reset').onclick=async()=>{sync=true;try{await Promise.all([...ready].map(k=>Plotly.relayout('plot-'+k,{'xaxis.autorange':true,'yaxis.autorange':true})))}finally{sync=false}};</script></html>'''
    vals={'__SOURCE__':html.escape(str(source)),'__STATS__':stats,'__PARAMS__':html.escape(str(params)), '__CHECKS__':''.join(checks),'__PANELS__':''.join(panels),'__SPECS__':json.dumps(specs,ensure_ascii=False).replace('</','<\\/'),'__JS__':get_plotlyjs()}
    # Replace placeholder tokens in one pass; never rescan injected content.
    import re
    page=re.sub('|'.join(map(re.escape,vals)),lambda m:vals[m.group()],page)
    Path(path).write_text(page,encoding='utf-8')

def main():
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('csv'); ap.add_argument('-o',default='sipss_diagnostics.html'); ap.add_argument('--q-pressure',type=float,default=1.); ap.add_argument('--r-pressure',type=float,default=9.); ap.add_argument('--q-temp',type=float,default=.01); ap.add_argument('--r-temp',type=float,default=.04); ap.add_argument('--export-csv'); args=ap.parse_args()
    params=dict(q_pressure=args.q_pressure,r_pressure=args.r_pressure,q_temp=args.q_temp,r_temp=args.r_temp)
    d=process(read(args.csv),**params); render(d,args.o,Path(args.csv).name,params)
    if args.export_csv: d.to_csv(args.export_csv,index=False)
    print('Saved:',args.o)
if __name__=='__main__': main()
