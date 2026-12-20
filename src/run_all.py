"""Runs all scenarios, writes CSV logs + JSON summary. Figures are made by make_figures.py"""
import sys, json, os
sys.path.insert(0, os.path.dirname(__file__))
from agv_motor_control import *
import numpy as np
os.makedirs('data',exist_ok=True)

def save_csv(name, L):
    hdr = "t,v_cmd,w_cmd,"+",".join(f"rpm_sp_{n}" for n in NAMES)+","+",".join(f"rpm_{n}" for n in NAMES)+","+\
          ",".join(f"duty_{n}" for n in NAMES)+","+",".join(f"cur_{n}" for n in NAMES)+",x,y,heading,v_est,w_est"
    rows = np.column_stack([L['t'],L['v_cmd'],L['w_cmd'],L['rpm_sp'],L['rpm'],L['duty'],L['cur'],L['x'],L['y'],L['th'],L['v'],L['w']])
    np.savetxt(f'data/{name}.csv', rows, delimiter=',', header=hdr, comments='', fmt='%.5f')

RES = {}
runs = {
 'straight': (prof_straight, 13.0, dict()),
 'pivot':    (prof_pivot,   11.0, dict()),
 'arc':      (prof_arc,     13.0, dict()),
 'mission':  (prof_mission, 18.0, dict()),
 'slope_payload': (lambda t:(1.0,0.0) if t>0.5 else (0,0), 10.0, dict(slope_deg=15, payload=20)),
 'open_loop': (prof_straight, 13.0, dict(kp=0,ki=0)),
 'low_batt':  (prof_straight, 13.0, dict(vbat=21.0)),
}
LOGS={}
for name,(p,T,kw) in runs.items():
    c = AGVMotorControl(**kw)
    L = c.run(p,T); LOGS[name]=L; save_csv(name,L)
np.savez('data/all_runs.npz', **{f"{n}_{k}":v for n,L in LOGS.items() for k,v in L.items()})

def settle(L, tgt, i=None, t0=0.5, tol=0.02, t_end=None):
    t=L['t']; r=L['rpm'].mean(axis=1) if i is None else L['rpm'][:,i]
    t_end = t[-1] if t_end is None else t_end
    mask=(t>=t0)&(t<=t_end)
    for k in np.where(mask)[0]:
        if np.all(np.abs(r[k:np.where(mask)[0][-1]+1]-tgt)<tol*abs(tgt)): return float(t[k]-t0)
    return float('nan')

# straight, 1.0 m/s window 0.5..8
L=LOGS['straight']; t=L['t']
w1=(t>2.5)&(t<8.0)
v1=L['v'][w1]
err_lr = np.abs(L['rpm'][:,:3].mean(1)-L['rpm'][:,3:].mean(1))[w1]
RES['straight']={
 'ss_speed_mps': float(v1.mean()), 'ss_speed_err_pct': float(abs(v1.mean()-1.0)*100),
 'left_right_rpm_diff_mean': float(err_lr.mean()),
 'heading_drift_deg_at_8s': float(np.degrees(L['th'][int(8*50)])),
 'max_wheel_spread_rpm': float((L['rpm'].max(1)-L['rpm'].min(1))[w1].max()),
 'peak_current_A': float(L['cur'].max()), 'max_duty': float(np.abs(L['duty']).max()),
 'speed_1p5_mps': float(L['v'][(t>9.5)&(t<10.9)].mean()),
}
L=LOGS['pivot']; t=L['t']
w2=(t>1.8)&(t<4.9)
RES['pivot']={
 'left_rpm': float(L['rpm'][w2,:3].mean()), 'right_rpm': float(L['rpm'][w2,3:].mean()),
 'forward_speed_mps': float(abs(L['v'][w2]).mean()),
 'yaw_rate_rad_s': float(L['w'][w2].mean()), 'yaw_cmd_rad_s':1.0,
 'yaw_rate_loss_pct': float((1-L['w'][w2].mean()/1.0)*100),
 'peak_current_A': float(L['cur'].max()), 'x_drift_m': float(np.abs(L['x']).max()),
}
L=LOGS['arc']; t=L['t']; w3=(t>2.5)&(t<12)
RES['arc']={'left_rpm':float(L['rpm'][w3,:3].mean()),'right_rpm':float(L['rpm'][w3,3:].mean()),
            'v_mps':float(L['v'][w3].mean())}
L=LOGS['slope_payload']; t=L['t']; w4=(t>3)&(t<10)
RES['slope_payload']={'speed_mps':float(L['v'][w4].mean()),'mean_current_A':float(np.abs(L['cur'][w4]).mean()),
   'peak_current_A':float(np.abs(L['cur']).max()),'duty_mean':float(L['duty'][w4].mean()),
   'torque_per_wheel_Nm':float(KT*np.abs(L['cur'][w4]).mean()), 'rated_Nm':T_RATED}
for nm in ['open_loop','low_batt']:
    L=LOGS[nm]; t=L['t']; w=(t>3)&(t<8)
    RES[nm]={'speed_mps':float(L['v'][w].mean()),'err_pct':float((L['v'][w].mean()-1.0)*100),
             'wheel_spread_rpm':float((L['rpm'].max(1)-L['rpm'].min(1))[w].mean()),
             'heading_drift_deg_at_8s': float(np.degrees(L['th'][400]))}
json.dump(RES, open('data/summary.json','w'), indent=2)
print(json.dumps(RES, indent=2))
