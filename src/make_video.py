"""Renders the 'screen recording': live dashboard of the mission run (vehicle top view, 6 wheel RPMs, PID duty, v/w)."""
import numpy as np, matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
import subprocess, os, shutil
D=np.load('data/all_runs.npz'); g=lambda k: D['mission_'+k]
t=g('t'); x=g('x'); y=g('y'); th=g('th'); rpm=g('rpm'); sp=g('rpm_sp'); duty=g('duty'); cur=g('cur')
vc=g('v_cmd'); wc=g('w_cmd'); v=g('v'); w=g('w')
NAMES=["FL","ML","RL","FR","MR","RR"]; C=['#1b9e77','#d95f02','#7570b3','#e7298a','#66a61e','#e6ab02']
FPS=25; N=len(t); frames=int(t[-1]*FPS)
os.makedirs('video/frames',exist_ok=True)
for f in os.listdir('video/frames'): os.remove('video/frames/'+f)
plt.rcParams.update({'font.size':9,'axes.grid':True,'grid.alpha':.3})
fig=plt.figure(figsize=(13.6,7.2),dpi=100)
gs=fig.add_gridspec(3,3,width_ratios=[1.2,1.2,1.1],hspace=.55,wspace=.28)
axp=fig.add_subplot(gs[:,0]); axr=fig.add_subplot(gs[0,1]); axd=fig.add_subplot(gs[1,1]); axc=fig.add_subplot(gs[2,1]); axt=fig.add_subplot(gs[:,2]); axt.axis('off')
for f in range(frames+1):
    k=min(int(f/FPS*50),N-1)
    for a in (axp,axr,axd,axc): a.clear()
    # top view
    axp.plot(x[:k+1],y[:k+1],'b',lw=1.8); axp.set_aspect('equal'); axp.set_xlim(-1,14); axp.set_ylim(-6,6)
    c,s=np.cos(th[k]),np.sin(th[k]); L,Wd=1.0,0.65
    pts=np.array([[L/2,Wd/2],[L/2,-Wd/2],[-L/2,-Wd/2],[-L/2,Wd/2]]); R=np.array([[c,-s],[s,c]])
    P=pts@R.T+[x[k],y[k]]; axp.add_patch(Polygon(P,closed=True,fc='#6b7b3a',ec='k'))
    for j,(dx,dy) in enumerate([(0.33,0.36),(0,0.36),(-0.33,0.36),(0.33,-0.36),(0,-0.36),(-0.33,-0.36)]):
        cx,cy=np.array([dx,dy])@R.T+[x[k],y[k]]; axp.add_patch(Rectangle((cx-0.12,cy-0.04),0.24,0.08,angle=np.degrees(th[k]),rotation_point='center',fc=C[j] if False else 'k'))
    axp.arrow(x[k],y[k],0.8*c,0.8*s,head_width=.2,color='r'); axp.set_title('Top view (encoder odometry)')
    # rpm
    for i in range(6): axr.plot(t[:k+1],rpm[:k+1,i],color=C[i],lw=1,label=NAMES[i])
    axr.plot(t[:k+1],sp[:k+1,0],'k:',lw=1); axr.plot(t[:k+1],sp[:k+1,3],'k:',lw=1)
    axr.set_xlim(0,t[-1]); axr.set_ylim(-110,110); axr.set_title('Wheel RPM (encoders) vs setpoint'); axr.legend(ncol=6,fontsize=6,loc='lower left')
    axd.plot(t[:k+1],vc[:k+1],'k--',label='v cmd'); axd.plot(t[:k+1],v[:k+1],'b',label='v'); axd.plot(t[:k+1],wc[:k+1],'m--',label='w cmd'); axd.plot(t[:k+1],w[:k+1],'r',label='w')
    axd.set_xlim(0,t[-1]); axd.set_ylim(-1.2,1.7); axd.set_title('Command (v m/s, w rad/s) vs achieved'); axd.legend(ncol=4,fontsize=6,loc='upper right')
    for i in range(6): axc.plot(t[:k+1],duty[:k+1,i],color=C[i],lw=1)
    axc.set_xlim(0,t[-1]); axc.set_ylim(-1.05,1.05); axc.set_title('PID output: PWM duty (6 channels)'); axc.set_xlabel('time (s)')
    axt.clear(); axt.axis('off')
    mode='IDLE' if (vc[k]==0 and wc[k]==0) else ('PIVOT' if vc[k]==0 else ('ARC' if wc[k]!=0 else ('REVERSE' if vc[k]<0 else 'STRAIGHT')))
    txt=(f"ACC2N_AGV_0.1a  MECHATRONICS\nMotor control: 6 hub motors, PID + encoder\n\n"
         f"t = {t[k]:5.2f} s     mode: {mode}\n\n"
         f"CMD   v = {vc[k]:+.2f} m/s   w = {wc[k]:+.2f} rad/s\nREAL  v = {v[k]:+.2f} m/s   w = {w[k]:+.2f} rad/s\n\n"
         f"SETPOINT RPM  L {sp[k,0]:+6.1f}   R {sp[k,3]:+6.1f}\n\nWHEEL   RPM    DUTY   AMPS\n")
    for i in range(6): txt+=f"  {NAMES[i]}   {rpm[k,i]:+6.1f}  {duty[k,i]:+5.2f}  {abs(cur[k,i]):4.2f}\n"
    txt+=f"\nheading = {np.degrees(th[k]):+7.1f} deg\nx = {x[k]:+6.2f} m  y = {y[k]:+6.2f} m\n\nPID: Kp 0.006  Ki 0.10  @ 50 Hz\nMotor: 24 V DC model (BLDC equiv.)\nEncoder: 4096 counts/rev"
    axt.text(0,1,txt,va='top',family='monospace',fontsize=9.2,bbox=dict(fc='#f3f6ea',ec='#555'))
    fig.suptitle('Mechatronics simulation: skid-steer 6x6 motor control',fontweight='bold')
    fig.savefig(f'video/frames/f{f:05d}.png')
    if f in (int(5*FPS),int(13*FPS)): shutil.copy(f'video/frames/f{f:05d}.png',f'figures/07_dashboard_t{f/FPS:.0f}s.png')
subprocess.run(['ffmpeg','-y','-loglevel','error','-framerate',str(FPS),'-i','video/frames/f%05d.png','-c:v','libx264','-pix_fmt','yuv420p','-crf','26','video/mechatronics_simulation.mp4'],check=True)
shutil.rmtree('video/frames')
print('video ok')
