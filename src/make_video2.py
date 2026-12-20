"""Full ~100 s recording: title card, then 6 scenarios each with live dashboard, playing at 1x (slow-mo for pivot)."""
import numpy as np, matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
import subprocess, os, shutil, json
D=np.load('data/all_runs.npz')
NAMES=["FL","ML","RL","FR","MR","RR"]; C=['#1b9e77','#d95f02','#7570b3','#e7298a','#66a61e','#e6ab02']
FPS=10
os.makedirs('video/frames',exist_ok=True)
for f in os.listdir('video/frames'): os.remove('video/frames/'+f)
plt.rcParams.update({'font.size':9,'axes.grid':True,'grid.alpha':.3})
fi=[0]
def save(fig):
    fig.savefig(f'video/frames/f{fi[0]:05d}.png'); fi[0]+=1
def title_card(lines, secs, sub=None):
    fig=plt.figure(figsize=(12.8,7.2),dpi=80); fig.patch.set_facecolor('#1f2a18')
    fig.text(.5,.62,lines,ha='center',va='center',color='white',fontsize=30,fontweight='bold')
    if sub: fig.text(.5,.36,sub,ha='center',va='center',color='#cfe3a8',fontsize=15,family='monospace')
    for _ in range(int(secs*FPS)): save(fig)
    plt.close(fig)

def scenario(run, title, note, speed=1.0, xlim=None, ylim=None, tmax=None, compare=None):
    g=lambda k: D[f'{run}_{k}']
    t=g('t'); x=g('x'); y=g('y'); th=g('th'); rpm=g('rpm'); sp=g('rpm_sp'); duty=g('duty'); cur=g('cur')
    vc=g('v_cmd'); wc=g('w_cmd'); v=g('v'); w=g('w'); N=len(t)
    if tmax: N=int(tmax*50)
    fig=plt.figure(figsize=(12.8,7.2),dpi=80)
    gs=fig.add_gridspec(3,3,width_ratios=[1.2,1.2,1.1],hspace=.55,wspace=.28)
    axp=fig.add_subplot(gs[:,0]); axr=fig.add_subplot(gs[0,1]); axd=fig.add_subplot(gs[1,1]); axc=fig.add_subplot(gs[2,1]); axt=fig.add_subplot(gs[:,2])
    frames=int(t[N-1]/speed*FPS)
    for f in range(frames+1):
        k=min(int(f/FPS*speed*50),N-1)
        for a in (axp,axr,axd,axc,axt): a.clear()
        axt.axis('off')
        axp.plot(x[:k+1],y[:k+1],'b',lw=1.8); axp.set_aspect('equal')
        axp.set_xlim(*(xlim or (-1,14))); axp.set_ylim(*(ylim or (-6,6)))
        c,s=np.cos(th[k]),np.sin(th[k]); R=np.array([[c,-s],[s,c]])
        scale=max(1,(axp.get_xlim()[1]-axp.get_xlim()[0])/15)
        pts=np.array([[.5,.325],[.5,-.325],[-.5,-.325],[-.5,.325]])*scale
        axp.add_patch(Polygon(pts@R.T+[x[k],y[k]],closed=True,fc='#6b7b3a',ec='k',zorder=3))
        for dx,dy in [(.33,.36),(0,.36),(-.33,.36),(.33,-.36),(0,-.36),(-.33,-.36)]:
            cx,cy=(np.array([dx,dy])*scale)@R.T+[x[k],y[k]]
            axp.add_patch(Polygon((np.array([[.12,.04],[.12,-.04],[-.12,-.04],[-.12,.04]])*scale)@R.T+[cx,cy],closed=True,fc='k',zorder=4))
        axp.arrow(x[k],y[k],.7*scale*c,.7*scale*s,head_width=.18*scale,color='r',zorder=5)
        axp.set_title('Top view (encoder odometry)')
        for i in range(6): axr.plot(t[:k+1],rpm[:k+1,i],color=C[i],lw=1,label=NAMES[i])
        axr.plot(t[:k+1],sp[:k+1,0],'k:',lw=1); axr.plot(t[:k+1],sp[:k+1,3],'k:',lw=1)
        axr.set_xlim(0,t[N-1]); axr.set_ylim(-110,110); axr.set_title('Wheel RPM (encoders) vs setpoint'); axr.legend(ncol=6,fontsize=6,loc='lower left')
        axd.plot(t[:k+1],vc[:k+1],'k--',label='v cmd'); axd.plot(t[:k+1],v[:k+1],'b',label='v'); axd.plot(t[:k+1],wc[:k+1],'m--',label='w cmd'); axd.plot(t[:k+1],w[:k+1],'r',label='w')
        axd.set_xlim(0,t[N-1]); axd.set_ylim(-1.2,1.7); axd.set_title('Command (v m/s, w rad/s) vs achieved'); axd.legend(ncol=4,fontsize=6,loc='upper right')
        for i in range(6): axc.plot(t[:k+1],duty[:k+1,i],color=C[i],lw=1)
        axc.set_xlim(0,t[N-1]); axc.set_ylim(-1.05,1.05); axc.set_title('PID output: PWM duty (6 channels)'); axc.set_xlabel('time (s)')
        txt=(f"{title}\n{note}\n\nt = {t[k]:5.2f} s  (playback {speed:g}x)\n\n"
             f"CMD   v = {vc[k]:+.2f} m/s  w = {wc[k]:+.2f} rad/s\nREAL  v = {v[k]:+.2f} m/s  w = {w[k]:+.2f} rad/s\n\n"
             f"SETPOINT RPM  L {sp[k,0]:+6.1f}  R {sp[k,3]:+6.1f}\n\nWHEEL   RPM    DUTY   AMPS\n")
        for i in range(6): txt+=f"  {NAMES[i]}  {rpm[k,i]:+6.1f}  {duty[k,i]:+5.2f}  {abs(cur[k,i]):4.2f}\n"
        txt+=f"\nheading = {np.degrees(th[k]):+7.1f} deg\nx={x[k]:+6.2f} m  y={y[k]:+6.2f} m\n\nPID Kp 0.006  Ki 0.10 @ 50 Hz\n24 V DC motor (BLDC equiv.)\nEncoder 4096 counts/rev"
        axt.text(0,1,txt,va='top',family='monospace',fontsize=8.8,bbox=dict(fc='#f3f6ea',ec='#555'))
        fig.suptitle('ACC2N_AGV_0.1a  Mechatronics: motor control of the 6 hub motors',fontweight='bold')
        save(fig)
    plt.close(fig)

S=json.load(open('data/summary.json'))
title_card('ACC2N_AGV_0.1a\nMechatronics: Motor Control',5,'6 hub motors | PID + encoder feedback | driven by (v, w)\nSoftware simulation: Python / NumPy / Matplotlib')
title_card('Scenario 1: Straight driving',3,'v = 1.0 m/s then 1.5 m/s, w = 0\nAll 6 wheels must match, heading must not drift')
scenario('straight','SCENARIO 1: STRAIGHT','v 1.0 -> 1.5 m/s, w = 0',speed=0.8,xlim=(-1,18),ylim=(-9,9))
title_card('Scenario 2: Turn on the spot',3,'w = +1.0 then -1.0 rad/s, v = 0\nLeft wheels reverse, right wheels forward (skid steer)')
scenario('pivot','SCENARIO 2: PIVOT','v = 0, w = +/-1.0 rad/s',speed=0.8,xlim=(-3,3),ylim=(-3,3))
title_card('Scenario 3: Arc',3,'v = 1.0 m/s, w = 0.5 rad/s\nRight side faster than left side')
scenario('arc','SCENARIO 3: ARC','v = 1.0, w = 0.5',speed=1.0,xlim=(-2,10),ylim=(-2,10))
title_card('Scenario 4: Combined mission',3,'Straight, arc, straight, pivot, reverse')
scenario('mission','SCENARIO 4: MISSION','straight/arc/pivot/reverse',speed=1.0)
title_card('Scenario 5: 15 degree slope + 20 kg payload',3,f"Mean torque per wheel {S['slope_payload']['torque_per_wheel_Nm']:.2f} N.m (rating 6.0)\nSpeed still tracks 1.0 m/s")
scenario('slope_payload','SCENARIO 5: 15 deg + 20 kg','v = 1.0 m/s uphill',speed=1.0,xlim=(-1,12),ylim=(-6,6))
title_card('Scenario 6: Why feedback matters',3,f"Open loop (no PID): {S['open_loop']['err_pct']:+.1f}% speed error, {S['open_loop']['heading_drift_deg_at_8s']:+.1f} deg drift in 8 s\nPID loop: {S['straight']['ss_speed_err_pct']:.6f}% error, {S['straight']['heading_drift_deg_at_8s']:+.2f} deg")
scenario('open_loop','SCENARIO 6: OPEN LOOP','PID disabled (kp = ki = 0)',speed=0.8,xlim=(-1,18),ylim=(-9,9))
title_card('Result: all targets met',6,'speed error < 0.01%  |  pivot yaw 1.006 rad/s\nheading drift 0.06 deg  |  peak current 3 A of 15 A\nThank you')
subprocess.run(['ffmpeg','-y','-loglevel','error','-framerate',str(FPS),'-i','video/frames/f%05d.png','-c:v','libx264','-pix_fmt','yuv420p','-crf','28','video/mechatronics_simulation.mp4'],check=True)
shutil.rmtree('video/frames'); print('frames',fi[0],'secs',fi[0]/FPS)
