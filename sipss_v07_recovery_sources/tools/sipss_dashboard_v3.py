#!/usr/bin/env python3
"""Offline laboratory sensor visualization. No device or actuator connection."""
import argparse, json, html, re, webbrowser, warnings
from pathlib import Path
from log_metadata import FIELDS, clean_metadata, now_iso
from bench_vertical_offline import vertical_trend
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation
from plotly.offline import get_plotlyjs

ACC=['ax_g','ay_g','az_g']; GYR=['gx_dps','gy_dps','gz_dps']
FLAGS=['imu_init','baro_init','imu_valid','baro_valid']
Z=np.array([0.,0.,1.])

def read_log(path):
    d=pd.read_csv(path,encoding='utf-8-sig'); d.columns=d.columns.str.strip()
    req=['record','uptime_ms','imu_valid','baro_valid','imu_temp_c','baro_temp_c','pressure_pa',*ACC,*GYR]
    missing=set(req)-set(d.columns)
    if missing: raise ValueError('Нет столбцов: '+', '.join(sorted(missing)))
    if d.empty: raise ValueError('Журнал пуст')
    for c in req:
        if c not in FLAGS: d[c]=pd.to_numeric(d[c],errors='coerce').replace([np.inf,-np.inf],np.nan)
    for c in FLAGS:
        if c in d: d[c]=d[c].astype(str).str.lower().str.strip().map({'true':1,'false':0,'1':1,'0':0,'1.0':1,'0.0':0})
    if not np.isfinite(d.uptime_ms).all() or (d.uptime_ms.diff().dropna()<=0).any(): raise ValueError('Время должно строго возрастать; разделите разные сеансы')
    d.loc[d.imu_valid!=1,['imu_temp_c',*ACC,*GYR]]=np.nan
    d.loc[d.baro_valid!=1,['baro_temp_c','pressure_pa']]=np.nan
    d.loc[d.pressure_pa<=0,'pressure_pa']=np.nan
    d['t']=(d.uptime_ms-d.uptime_ms.iloc[0])/1000
    d['dt_ms']=d.uptime_ms.diff(); d['record_step']=d.record.diff()
    d['acc_norm_g']=np.linalg.norm(d[ACC],axis=1); d['gyro_norm_dps']=np.linalg.norm(d[GYR],axis=1)
    d['baro_dt_ms']=d.uptime_ms.where(d.pressure_pa.notna()).dropna().diff()
    d['baro_age_ms']=d.uptime_ms-d.uptime_ms.where(d.pressure_pa.notna()).ffill()
    d['temp_delta_c']=d.imu_temp_c-d.baro_temp_c
    return d

def align(u,v=Z):
    u=np.asarray(u,float); v=np.asarray(v,float); u=u/np.linalg.norm(u); v=v/np.linalg.norm(v)
    cross=np.cross(u,v); s=np.linalg.norm(cross); c=np.clip(u@v,-1,1)
    if s<1e-10:
        if c>0:return Rotation.identity()
        basis=np.eye(3)[np.argmin(np.abs(u))]; ax=np.cross(u,basis); return Rotation.from_rotvec(np.pi*ax/np.linalg.norm(ax))
    return Rotation.from_rotvec(cross/s*np.arctan2(s,c))

def angle(u,v):
    return np.rad2deg(np.arccos(np.clip(np.sum(u*v,axis=-1),-1,1)))

def scalar_kf(t,z,q,r):
    """Random walk. q variance/s, r measurement variance. Only at actual observations."""
    if not np.isfinite([q,r]).all() or q<0 or r<=0:raise ValueError('Q >= 0, R > 0')
    t=np.asarray(t,float); z=np.asarray(z,float)
    out=np.full(len(t),np.nan); sig=out.copy(); innov=out.copy(); x=None; p=r; last=None
    for i in np.flatnonzero(np.isfinite(z)):
        if x is None:x=z[i];p=r
        else:
            p+=q*(t[i]-last);innov[i]=z[i]-x;k=p/(p+r);x+=k*innov[i];p=(1-k)**2*p+k*k*r
        out[i]=x;sig[i]=np.sqrt(p);last=t[i]
    return out,sig,innov

def process(d, cal_start=0., cal_end=1., q_pressure=1., r_pressure=9., q_temp=.01, r_temp=.04):
    """Lab display only: instantaneous apparent tilt and uncorrected gyro comparison.
    No position estimation, deployment assessment, or hardware interface."""
    d=d.copy(); t=d.t.to_numpy(float); a=d[ACC].to_numpy(float); w=d[GYR].to_numpy(float); n=len(d)
    good=np.isfinite(a).all(1)&np.isfinite(w).all(1)&(np.linalg.norm(a,axis=1)>1e-8)
    cal=good&(t>=cal_start)&(t<=cal_end)
    notes=[]; bias=np.zeros(3); accepted=False
    if cal.sum()>=5:
        ac=a[cal]; wc=w[cal]; candidate=np.median(wc,axis=0)
        notes.append(f'Калибровочный интервал {cal_start:g}–{cal_end:g} с: {cal.sum()} точек; σ gyro по осям {np.std(wc,axis=0).round(2).tolist()} °/с.')
        # These are only offline calibration sanity checks, not motion or fault criteria.
        accepted=bool(np.max(np.std(wc,axis=0))<=2 and np.max(np.std(ac,axis=0))<=.05 and np.linalg.norm(candidate)<=3 and abs(np.linalg.norm(np.mean(ac,axis=0))-1)<=.1)
        if accepted:bias=candidate
    notes.append('Смещение gyro: '+str(bias.round(4).tolist())+' °/с. '+('Принят выбранный интервал покоя (предположение).' if accepted else 'Калибровка не принята; bias не вычитается.'))
    d['cal_window']=cal.astype(int)
    mats={k:np.full((n,3,3),np.nan) for k in ['acc','gyro','smooth']}
    unit=np.full_like(a,np.nan); unit[good]=a[good]/np.linalg.norm(a[good],axis=1)[:,None]
    angles=np.rad2deg(np.arccos(np.clip(unit,-1,1)))
    for j,c in enumerate('xyz'):d['tilt_'+c+'_deg']=angles[:,j]
    d['acc_gravity_residual_g']=d.acc_norm_g-1
    delta=np.diff(t); gap=max(.25,3*np.median(delta)) if len(delta) else .25
    # Gyro-only view of existing integration, deliberately uncorrected across long gaps.
    # Relative heading is arbitrary. After a gap restart from apparent accelerometer tilt.
    r=None; sm=None; seg=np.full(n,np.nan); num=-1
    for i in range(n):
        if not good[i]:r=None;sm=None;continue
        ra=align(unit[i]); mats['acc'][i]=ra.as_matrix()
        if r is None or i==0 or t[i]-t[i-1]>gap:
            num+=1;r=ra;sm=unit[i].copy()
        else:
            r=r*Rotation.from_rotvec(np.deg2rad((w[i-1]+w[i])/2-bias)*(t[i]-t[i-1]))
            alpha=1-np.exp(-(t[i]-t[i-1])/.5)
            sm=(1-alpha)*sm+alpha*unit[i]
            sm=sm/np.linalg.norm(sm) if np.linalg.norm(sm)>1e-8 else unit[i].copy()
        mats['smooth'][i]=align(sm).as_matrix()
        mats['gyro'][i]=r.as_matrix();seg[i]=num
    d['segment']=seg
    # Difference of vertical vectors only; yaw is unobservable from accelerometer.
    d['tilt_disagreement_deg']=angle(unit,mats['gyro'][:,2,:])
    for key,m in mats.items():
        ok=np.isfinite(m).all((1,2)); e=np.full((n,3),np.nan)
        with warnings.catch_warnings():
            warnings.simplefilter('ignore',UserWarning)
            if ok.any():e[ok]=Rotation.from_matrix(m[ok]).as_euler('xyz',degrees=True)
        for j,name in enumerate(['roll','pitch','yaw']):
            if key!='gyro' and name=='yaw':continue
            d[f'{key}_{name}_deg']=e[:,j]
    for c,q,rn in [('pressure_pa',q_pressure,r_pressure),('imu_temp_c',q_temp,r_temp),('baro_temp_c',q_temp,r_temp)]:
        d[c+'_kf'],d[c+'_sigma'],d[c+'_innovation']=scalar_kf(t,d[c],q,rn)
    p=d.pressure_pa.dropna();p0=p.iloc[0] if len(p) else np.nan
    d['baro_rel_m']=44330*(1-(d.pressure_pa/p0)**.1903)
    d['baro_rel_m_kf']=44330*(1-(d.pressure_pa_kf/p0)**.1903)
    d['baro_rel_sigma_m']=44330*.1903/p0*(d.pressure_pa_kf/p0)**(-.8097)*d.pressure_pa_sigma
    notes.append('Наклон по акселерометру — кажущийся при движении. Сглаженный наклон — ФНЧ единичного вектора с τ=0,5 с, не коррекция истинной ориентации при движении. Азимут неизвестен. Gyro-only — сравнительная оценка, не эталон.')
    d['baro_trend_vz_mps'],d['baro_trend_se_mps'],d['baro_trend_n']=vertical_trend(t,d.baro_rel_m.to_numpy(float))
    notes.append('Вертикальная скорость: офлайн-наклон линейной регрессии барометрической высоты в центрированном окне 3 с; использует будущие отсчёты, положительное направление вверх. SE — стандартная ошибка наклона в модели независимых остатков, не полная погрешность. Пропуски и края окна оставлены пустыми.')
    notes.append('Ковариация скалярного KF — модельная, не абсолютная точность. XYZ не вычисляются.')
    return d,mats,notes

# Each group: id, title, unit, columns, sparse markers (when appropriate).
GROUPS={
'orientation': [('tilt','Углы осей к вертикали','°',['tilt_x_deg','tilt_y_deg','tilt_z_deg']),('roll','Roll: исходный / сглаженный / гироскоп','°',['acc_roll_deg','smooth_roll_deg','gyro_roll_deg']),('pitch','Pitch: исходный / сглаженный / гироскоп','°',['acc_pitch_deg','smooth_pitch_deg','gyro_pitch_deg']),('yaw','Условный yaw гироскопа','°',['gyro_yaw_deg']),('compare','Расхождение оценок вертикали','°',['tilt_disagreement_deg']),('oacc','Акселерометр','g',ACC),('ogyro','Гироскоп','°/с',GYR),('otemp','Температуры','°C',['imu_temp_c','baro_temp_c']),('op','Давление','Па',['pressure_pa'])],
'raw': [('acc','Акселерометр','g',ACC),('gyro','Гироскоп','°/с',GYR),('an','Модуль удельной силы','g',['acc_norm_g']),('gn','Модуль угловой скорости','°/с',['gyro_norm_dps']),('flags','Флаги журнала (не критерии аварии)','0 / 1',FLAGS)],
'filtered': [('pk','Давление: измерения и KF','Па',['pressure_pa','pressure_pa_kf']),('tk','Температура IMU: измерения и KF','°C',['imu_temp_c','imu_temp_c_kf']),('tbk','Температура BARO: измерения и KF','°C',['baro_temp_c','baro_temp_c_kf']),('innovation','Невязка прогноза давления','Па',['pressure_pa_innovation']),('ps','Модельное σ давления','Па',['pressure_pa_sigma']),('ts','Модельное σ температуры','°C',['imu_temp_c_sigma','baro_temp_c_sigma'])],
 'temperature': [('temp','Температуры датчиков','°C',['imu_temp_c','baro_temp_c']),('td','Разность температур (совместные точки)','°C',['temp_delta_c']),('ti','Невязка температуры IMU','°C',['imu_temp_c_innovation']),('bi','Невязка температуры BARO','°C',['baro_temp_c_innovation'])],
 'barometer': [('pressure','Измеренное давление','Па',['pressure_pa']),('height','Относительная барометрическая высота','м',['baro_rel_m','baro_rel_m_kf']),('vz','Барометрический тренд вертикальной скорости (офлайн)','м/с',['baro_trend_vz_mps']),('vse','Модельная стандартная ошибка тренда','м/с',['baro_trend_se_mps']),('vn','Отсчёты в окне оценки скорости','№',['baro_trend_n']),('hs','Модельное σ относительной высоты','м',['baro_rel_sigma_m']),('age','Возраст последнего измерения','мс',['baro_age_ms']),('bdt','Интервалы новых измерений','мс',['baro_dt_ms'])],
 'error': [('ares','Отклонение модуля от 1 g (не ошибка при движении)','g',['acc_gravity_residual_g']),('diff','Расхождение вертикалей (не абсолютная ошибка)','°',['tilt_disagreement_deg']),('dt','Интервал записей','мс',['dt_ms']),('seq','Шаг номера записи','№',['record_step']),('cal','Выбранный интервал калибровки','0 / 1',['cal_window']),('seg','Номер непрерывного участка','№',['segment'])]}
TABS=[('orientation','Ориентация'),('raw','Исходные данные'),('filtered','Фильтрация'),('temperature','Температура'),('barometer','Барометр'),('error','Анализ погрешностей')]

def pack(a):
    a=np.asarray(a,float)
    return np.where(np.isfinite(a),a,None).tolist()

def log_metadata(d):
    meta={}
    for key in FIELDS:
        if key not in d: continue
        values=d[key].dropna().astype(str).str.strip()
        unique=values[values!=''].unique()
        if len(unique)>1: raise ValueError(f'Inconsistent metadata: {key}')
        if len(unique): meta[key]=unique[0]
    return clean_metadata(meta)

def render(d,mats,notes,path,source,params):
    cols=set(['t','record',*ACC,*GYR,'imu_temp_c','baro_temp_c','pressure_pa','acc_norm_g','gyro_norm_dps','baro_age_ms','tilt_disagreement_deg'])
    for groups in GROUPS.values():
        for _,_,_,names in groups:cols.update(names)
    data={c:pack(d[c]) for c in cols if c in d}
    n=len(d); stats={'rows':n,'duration':round(float(d.t.iloc[-1]),3),'imu':int((d.imu_valid==1).sum()),'baro':int(d.pressure_pa.count()),'dt':float(d.dt_ms.median()) if n>1 else None}
    payload=dict(data=data,mats={k:pack(m) for k,m in mats.items()},groups=GROUPS,tabs=TABS,notes=notes,stats=stats,params=params,metadata={**log_metadata(d), "dashboard_created_at_pc":now_iso()})
    values={'__PLOTLY__':get_plotlyjs(),'__DATA__':json.dumps(payload,ensure_ascii=False,allow_nan=False).replace('</','<\\/'),'__SOURCE__':html.escape(str(source))}
    template=HTML
    Path(path).write_text(re.sub('|'.join(map(re.escape,values)),lambda m:values[m.group()],template),encoding='utf-8')

HTML=r'''<!doctype html><html lang="ru"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>SIPSS · Lab dashboard v3.2</title><style>
 :root{color-scheme:light;--bg:#fff;--panel:#fff;--line:#c9cdd1;--muted:#4b4b4b;--ink:#171717;--accent:#294964}
*{box-sizing:border-box}body{margin:0;background:#fff;color:var(--ink);font:16px "Times New Roman",Times,serif}main{max-width:1550px;padding:24px 32px;margin:auto}h1,h2,h3{font-family:"Times New Roman",Times,serif;font-weight:700}h1{font-size:31px;margin:6px 0}h2{font-size:21px;margin:0 0 10px}p{color:var(--muted);line-height:1.45;margin:6px 0}small{font-size:15px;color:var(--muted)}.eyebrow{color:var(--muted);letter-spacing:1px;font-size:12px;font-weight:bold}.card{background:#fff;border:1px solid var(--line);border-radius:3px;padding:14px;min-width:0}.metadata{margin-top:16px}.metadata dl{display:grid;grid-template-columns:minmax(160px,250px) 1fr;gap:6px 16px;margin:0}.metadata dt{color:var(--muted)}.metadata dd{margin:0;font-weight:bold;overflow-wrap:anywhere}.meta-note{font-size:14px}.stats{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:12px;margin:16px 0}.stat b{display:block;font-size:25px;margin-top:5px;font-variant-numeric:tabular-nums}.row{display:flex;align-items:center;gap:8px;flex-wrap:wrap}button,select,input{font:inherit}button,select{border:1px solid #aeb4ba;border-radius:3px;background:white;color:var(--ink);padding:7px 11px;cursor:pointer}button:hover{background:#f2f3f4}button.active{border-color:var(--accent);color:var(--accent);font-weight:bold;background:#f3f5f7}input[type=range]{flex:1;min-width:100px;accent-color:var(--accent)}input[type=checkbox]{accent-color:var(--accent)}.tabs{margin:16px 0;border-bottom:1px solid var(--line);padding-bottom:10px}.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px;margin-top:12px}.top{display:grid;grid-template-columns:minmax(0,1.6fr) minmax(230px,1fr);gap:12px;margin-bottom:12px}.checks{display:flex;gap:7px;flex-wrap:wrap;margin:8px 0}.checks label{padding:4px 7px;background:#fff;border:1px solid var(--line);border-radius:2px;font-size:15px}.plot{height:320px}.readout{display:grid;grid-template-columns:1fr auto;gap:7px;font-variant-numeric:tabular-nums}.readout b{color:var(--ink);text-align:right}#board{display:block;width:100%;height:330px;touch-action:none}#notice{color:#594a33}#cursor{min-width:100px;text-align:right;font-variant-numeric:tabular-nums}.hidden,[hidden]{display:none!important}@media(max-width:800px){.grid,.top{grid-template-columns:1fr}.stats{grid-template-columns:repeat(2,minmax(0,1fr))}main{padding:12px}.metadata dl{grid-template-columns:1fr;gap:3px}.metadata dd{margin-bottom:7px}}
</style><script>__PLOTLY__</script></head><body><main><div class="eyebrow">SIPSS / SPEEDYBEE F405 V4 / LABORATORY</div><h1>Анализ датчиков · v3.2</h1><p>Источник: __SOURCE__ · офлайн-исследование, без расчёта координат XYZ и без интерфейса управления устройством.</p><section class="card metadata"><h2>Паспорт эксперимента</h2><dl id="metadata"></dl><p class="meta-note">Время записи — подтверждения команд начала и остановки по часам ПК, не календарные метки отдельных отсчётов STM32. Время скачивания — окончание чтения журнала. Неизвестные даты не восстанавливаются из даты создания файла.</p></section><div class="stats" id="stats"></div><div class="card row"><button id="play">▶ Воспроизвести</button><select id="speed"><option value=".5">0,5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="5">5×</option></select><input id="time" type="range" min="0" value="0" step="1"><b id="cursor"></b><button id="reset">Сброс масштаба</button></div><nav class="tabs row" id="tabs"></nav><div id="orient" class="top"><section class="card"><h2>Модель платы — центр фиксирован</h2><div class="row"><select id="mode"><option value="acc">Кажущийся наклон (акселерометр)</option><option value="smooth">Сглаженный кажущийся наклон</option><option value="gyro">Гироскоп без коррекции</option></select><button id="camera">Сброс вида</button></div><canvas id="board" aria-label="Модель ориентации платы"></canvas><p>Перетаскивай мышью для поворота камеры. Азимут не наблюдается; вид не является истинной траекторией.</p></section><section class="card"><h2>Текущий отсчёт</h2><div id="readout" class="readout"></div><p id="notice"></p></section></div><div class="card"><h2 id="section"></h2><p id="description"></p><div class="row"><button id="all">Все графики</button><button id="none">Скрыть все</button></div><div class="checks" id="checks"></div><div class="grid" id="plots"></div></div><section class="card" style="margin-top:12px"><h2>Допущения и параметры обработки</h2><div id="notes"></div></section></main><script>
const P=__DATA__,D=P.data,N=D.t.length; const $=id=>document.getElementById(id); const colors=['#202020','#355c7d','#777777','#526b64','#9a9a9a']; const dashes=['solid','dash','dot','dashdot','longdash'];let page='orientation',idx=0,playing=false,last=0,target=0,range=null,sync=false,drag=null,az=.65,el=.45;const selected={},plots=new Map();
const desc={orientation:'Направление вертикали по акселерометру и независимая интегральная оценка гироскопа. При движении акселерометр измеряет также удельную силу; yaw неизвестен.',raw:'Исходные отсчёты без сглаживания. Отсутствие нового барометрического отсчёта не означает отказ.',filtered:'Скалярный KF только для давления и температуры. Исходные измерения остаются на графиках; σ является модельной неопределённостью.',temperature:'Температурные каналы и их разность. Без внешнего термометра нельзя определить абсолютное смещение.',barometer:'Относительная высота от первого корректного давления; это не измеренная координата Z. Скорость — офлайн-тренд по центрированному окну; не мгновенная скорость и не оценка для управления.',error:'Диагностика записи и расхождение оценок. Это не ошибки относительно эталона и не оценка аварийного состояния.'};
function elem(tag,parent,txt){let e=document.createElement(tag);if(txt!==undefined)e.textContent=txt;if(parent)parent.appendChild(e);return e}function fmt(v,d=2){return v==null||!Number.isFinite(v)?'—':v.toFixed(d)}
for(let [name,val] of [['Записи',P.stats.rows],['Длительность',fmt(P.stats.duration,1)+' с'],['Валидные отсчёты IMU',P.stats.imu+'/'+N],['Барометр: новых точек',P.stats.baro]]){let c=elem('div',$('stats'));c.className='card stat';elem('small',c,name);elem('b',c,val)}
for(let [key,label] of [['recording_started_at_pc','Начало записи (ПК)'],['recording_stopped_at_pc','Остановка записи (ПК)'],['downloaded_at_pc','Скачивание журнала (ПК)'],['dashboard_created_at_pc','Создание HTML']]){elem('dt',$('metadata'),label);let v=P.metadata[key];elem('dd',$('metadata'),v?v.replace('T',' ').replace(/\.\d{3}/,''):'Не сохранено')}
P.notes.forEach(s=>elem('p',$('notes'),s));elem('p',$('notes'),JSON.stringify(P.params));$('time').max=N-1;
for(let [k,name] of P.tabs){let b=elem('button',$('tabs'),name);b.dataset.tab=k;b.onclick=()=>openTab(k);selected[k]=new Set(P.groups[k].filter(x=>k!=='orientation'||!['oacc','ogyro','otemp','op'].includes(x[0])).map(x=>x[0]));}
function sparse(k){return /^(pressure_pa|baro_temp_c|baro_rel_|baro_dt_ms|temp_delta_c)/.test(k)}
function layout(title,unit){return {title:{text:'<b>'+title+'</b>',font:{size:17,family:'Times New Roman, Times, serif'}},paper_bgcolor:'#ffffff',plot_bgcolor:'#ffffff',font:{family:'Times New Roman, Times, serif',color:'#171717',size:13},margin:{l:67,r:18,t:65,b:48},height:320,showlegend:true,legend:{orientation:'h',y:1.02,font:{size:12}},xaxis:{title:'Время, с',gridcolor:'#e5e5e5',linecolor:'#888',showline:true,...(range?{range}: {})},yaxis:{title:unit,gridcolor:'#e5e5e5',linecolor:'#888',showline:true},hovermode:'x unified',shapes:[{type:'line',xref:'x',yref:'paper',x0:D.t[idx],x1:D.t[idx],y0:0,y1:1,line:{color:'#555555',width:1,dash:'dot'}}],uirevision:'fixed'}}
function trace(k,j){let x=D.t,y=D[k];if(sparse(k)){let xx=[],yy=[];y.forEach((v,i)=>{if(v!==null){xx.push(x[i]);yy.push(v)}});x=xx;y=yy}return {type:'scatter',x,y,name:k,mode:sparse(k)?(k.endsWith('_kf')?'lines+markers':'markers'):'lines',connectgaps:false,marker:{size:4,color:colors[j%5]},line:{color:colors[j%5],dash:dashes[j%5],width:k.endsWith('_kf')?2.1:1.35}}}
async function makePlot(spec,parent){let [id,title,unit,cols]=spec;let card=elem('section',parent);card.className='card';card.dataset.plot=id;let p=elem('div',card);p.className='plot';plots.set(id,p);let tr=cols.filter(k=>D[k]).map(trace);if(id==='an')tr.push({x:[0,D.t[N-1]],y:[1,1],name:'1 g',mode:'lines',line:{dash:'dot',color:'#999999'}});if(!tr.length){elem('p',p,'Нет данных');return}await Plotly.newPlot(p,tr,layout(title,unit),{responsive:true,displaylogo:false});if(!p.isConnected)return;p.on('plotly_click',e=>{if(e.points.length){setTime(nearest(Number(e.points[0].x)));}});p.on('plotly_relayout',async e=>{if(sync)return;let r=e['xaxis.range']||(e['xaxis.range[0]']!==undefined?[e['xaxis.range[0]'],e['xaxis.range[1]']]:null);if(!r&&!e['xaxis.autorange'])return;range=r;sync=true;try{await Promise.all([...plots.values()].filter(q=>q!==p&&q._fullLayout).map(q=>Plotly.relayout(q,r?{'xaxis.range':r}:{'xaxis.autorange':true})))}finally{sync=false}})}
function redraw(){for(let p of plots.values())if(p._fullLayout)Plotly.purge(p);plots.clear();$('plots').replaceChildren();for(let spec of P.groups[page])if(selected[page].has(spec[0]))makePlot(spec,$('plots'));}
function openTab(k){page=k;for(let b of $('tabs').children)b.classList.toggle('active',b.dataset.tab===k);$('orient').hidden=k!=='orientation';$('section').textContent=P.tabs.find(x=>x[0]===k)[1];$('description').textContent=desc[k];$('checks').replaceChildren();for(let [id,title] of P.groups[k]){let lab=elem('label',$('checks'));let c=elem('input',lab);c.type='checkbox';c.checked=selected[k].has(id);c.onchange=()=>{if(c.checked)selected[k].add(id);else selected[k].delete(id);redraw()};lab.append(' '+title)}redraw();updateReadout();draw()}
$('all').onclick=()=>{selected[page]=new Set(P.groups[page].map(s=>s[0]));openTab(page)};$('none').onclick=()=>{selected[page].clear();openTab(page)};$('reset').onclick=async()=>{range=null;sync=true;try{await Promise.all([...plots.values()].filter(p=>p._fullLayout).map(p=>Plotly.relayout(p,{'xaxis.autorange':true,'yaxis.autorange':true})))}finally{sync=false}};
function nearest(t){let a=0,b=N-1;while(a<b){let m=(a+b)>>1;if(D.t[m]<t)a=m+1;else b=m}return a>0&&Math.abs(D.t[a-1]-t)<Math.abs(D.t[a]-t)?a-1:a}
function updateReadout(){let r=$('readout');r.replaceChildren();for(let [name,key,unit] of [['Ax','ax_g','g'],['Ay','ay_g','g'],['Az','az_g','g'],['|a|','acc_norm_g','g'],['|ω|','gyro_norm_dps','°/с'],['IMU','imu_temp_c','°C'],['BARO','baro_temp_c','°C'],['Давление','pressure_pa','Па'],['Возраст BARO','baro_age_ms','мс'],['Расхождение вертикалей','tilt_disagreement_deg','°']]){elem('span',r,name);elem('b',r,fmt(D[key]?.[idx])+' '+unit)}$('notice').textContent=$('mode').value!=='gyro'?'При тряске кажущийся наклон может не соответствовать реальной ориентации.':'Гироскопическая оценка накапливает дрейф. Не является эталоном.';}
function setTime(i){idx=Math.max(0,Math.min(N-1,i));$('time').value=idx;$('cursor').textContent=fmt(D.t[idx],2)+' с';updateReadout();draw();for(let p of plots.values())if(p._fullLayout)Plotly.relayout(p,{'shapes[0].x0':D.t[idx],'shapes[0].x1':D.t[idx]});}
$('time').oninput=e=>{target=D.t[Number(e.target.value)];setTime(Number(e.target.value))};$('play').onclick=()=>{playing=!playing;$('play').textContent=playing?'Ⅱ Пауза':'▶ Воспроизвести';if(playing){if(idx===N-1)setTime(0);target=D.t[idx];last=performance.now();requestAnimationFrame(tick)}};function tick(now){if(!playing)return;target+=(now-last)/1000*Number($('speed').value);last=now;let i=nearest(target);if(i!==idx)setTime(i);if(target>=D.t[N-1]){playing=false;$('play').textContent='▶ Воспроизвести';return}requestAnimationFrame(tick)}
// Simple orthographic 3D rendering using Canvas; no WebGL required.
const canvas=$('board'),ctx=canvas.getContext('2d');function draw(){if($('orient').hidden)return;let w=canvas.clientWidth,h=canvas.clientHeight;if(!w||!h)return;let dpi=devicePixelRatio||1;canvas.width=w*dpi;canvas.height=h*dpi;ctx.scale(dpi,dpi);let s=Math.min(w,h)*.27;const project=v=>{let x=Math.cos(az)*v[0]-Math.sin(az)*v[1],y=Math.sin(az)*v[0]+Math.cos(az)*v[1];return [w/2+s*x,h*.52-s*(Math.cos(el)*v[2]-Math.sin(el)*y),Math.cos(el)*y+Math.sin(el)*v[2]]};const line=(a,b,c,wide=1)=>{let p=project(a),q=project(b);ctx.strokeStyle=c;ctx.lineWidth=wide;ctx.beginPath();ctx.moveTo(...p.slice(0,2));ctx.lineTo(...q.slice(0,2));ctx.stroke()};for(let i=-2;i<=2;i+=.5){line([i,-2,-.85],[i,2,-.85],'#dedede');line([-2,i,-.85],[2,i,-.85],'#dedede')}let m=P.mats[$('mode').value][idx];if(m[0][0]===null){ctx.fillStyle='#594a33';ctx.fillText('Нет валидного IMU-отсчёта',15,25);return}const mul=v=>m.map(row=>row.reduce((sum,x,j)=>sum+x*v[j],0));let verts=[[-1,-.72,-.07],[1,-.72,-.07],[1,.72,-.07],[-1,.72,-.07],[-1,-.72,.07],[1,-.72,.07],[1,.72,.07],[-1,.72,.07]].map(mul).map(project);let faces=[[0,1,2,3],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]].sort((a,b)=>b.reduce((v,i)=>v+verts[i][2],0)-a.reduce((v,i)=>v+verts[i][2],0));for(let f of faces){ctx.beginPath();f.forEach((j,i)=>i?ctx.lineTo(...verts[j].slice(0,2)):ctx.moveTo(...verts[j].slice(0,2)));ctx.closePath();ctx.fillStyle=f.includes(4)&&f.includes(6)?'#d0d8dd':'#a9b3bb';ctx.fill();ctx.strokeStyle='#56616a';ctx.stroke()}for(let j=0;j<3;j++){let v=[0,0,0];v[j]=1.45;line([0,0,0],mul(v),colors[j],3);let p=project(mul(v));ctx.fillStyle=colors[j];ctx.font='bold 15px Times New Roman';ctx.fillText('XYZ'[j],p[0]+4,p[1]-4)}line([0,0,0],[0,0,1.8],'#333333',1);let up=project([0,0,1.8]);ctx.fillStyle='#333333';ctx.font='14px Times New Roman';ctx.fillText('вертикаль',up[0]+4,up[1]-5)}canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId)};canvas.onpointermove=e=>{if(!drag)return;az+=(e.clientX-drag[0])*.008;el=Math.max(-1.45,Math.min(1.45,el+(e.clientY-drag[1])*.008));drag=[e.clientX,e.clientY];draw()};canvas.onpointerup=canvas.onpointercancel=()=>drag=null;$('camera').onclick=()=>{az=.65;el=.45;draw()};$('mode').onchange=()=>{draw();updateReadout()};window.addEventListener('resize',draw);openTab(page);setTime(0);
</script></body></html>'''

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('csv');ap.add_argument('-o',default='sipss_dashboard_v3.html');ap.add_argument('--export-csv');ap.add_argument('--cal-start',type=float,default=0.);ap.add_argument('--cal-end',type=float,default=1.);ap.add_argument('--q-pressure',type=float,default=1.);ap.add_argument('--r-pressure',type=float,default=9.);ap.add_argument('--q-temp',type=float,default=.01);ap.add_argument('--r-temp',type=float,default=.04);ap.add_argument('--no-open',action='store_true');a=ap.parse_args()
    params={k:getattr(a,k) for k in ['cal_start','cal_end','q_pressure','r_pressure','q_temp','r_temp']}
    if a.cal_start>a.cal_end:ap.error('cal-start <= cal-end')
    d,m,notes=process(read_log(a.csv),**params);render(d,m,notes,a.o,Path(a.csv).name,params)
    if a.export_csv:d.to_csv(a.export_csv,index=False)
    print('Saved:',a.o);print('\n'.join(notes))
    if not a.no_open:webbrowser.open(Path(a.o).resolve().as_uri())
if __name__=='__main__':main()
