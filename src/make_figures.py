import numpy as np, matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, FancyArrowPatch
import json, os
D = np.load('data/all_runs.npz'); S = json.load(open('data/summary.json'))
def g(run,k): return D[f'{run}_{k}']
NAMES=["FL","ML","RL","FR","MR","RR"]
C=['#1b9e77','#d95f02','#7570b3','#e7298a','#66a61e','#e6ab02']
plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.3,'figure.dpi':130})
os.makedirs('figures',exist_ok=True)

# 1 Block diagram
fig,ax=plt.subplots(figsize=(12,5)); ax.axis('off'); ax.set_xlim(0,12); ax.set_ylim(0,5)
def box(x,y,w,h,t,c='#dbe9f6'):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.05",fc=c,ec='#244',lw=1.3)); ax.text(x+w/2,y+h/2,t,ha='center',va='center',fontsize=9)
def arr(x1,y1,x2,y2,t=''):
    ax.add_patch(FancyArrowPatch((x1,y1),(x2,y2),arrowstyle='->',mutation_scale=14,lw=1.4,color='#222'))
    if t: ax.text((x1+x2)/2,(y1+y2)/2+.13,t,ha='center',fontsize=7.5)
box(.1,2.1,1.4,.9,'Operator /\nNav stack\n(v, w) 20 Hz','#fde9c8')
box(2.0,2.1,1.5,.9,'Skid-steer\nkinematics\nvL, vR -> RPM*')
box(4.0,2.1,1.2,.9,'Slew limit\n1 m/s²')
box(5.6,2.1,1.2,.9,'PID x6\n50 Hz\n+ feed-fwd','#c9e8c9')
box(7.2,2.1,1.3,.9,'PWM + H-bridge\n24 V, 15 A\n(6 channels)')
box(8.9,2.1,1.2,.9,'Hub motor\n24 V DC\n100 W, 6 N·m','#f4cccc')
box(10.3,2.1,1.5,.9,'Wheel +\nvehicle\n(skid, slope)','#f4cccc')
box(8.0,0.3,1.8,.9,'Encoder\n4096 cnt/rev\n-> RPM (50 Hz)','#e6d9f2')
box(2.0,3.8,2.4,.9,'Yaw-rate PI (outer)\ntrims w from IMU gyro','#e6d9f2')
box(10.0,3.8,1.8,.9,'IMU gyro\n100 Hz, I2C','#e6d9f2')
for a in [(1.5,2.55,2.0,2.55),(3.5,2.55,4.0,2.55),(5.2,2.55,5.6,2.55),(6.8,2.55,7.2,2.55),(8.5,2.55,8.9,2.55),(10.1,2.55,10.3,2.55)]: arr(*a)
arr(9.5,2.1,9.2,1.2,'shaft'); arr(8.0,.75,6.2,2.1,'RPM feedback'); arr(11.0,3.0,11.0,3.8); arr(10.0,4.25,4.4,4.25,'gyro w'); arr(3.2,3.8,2.8,3.0,'w trim')
ax.text(.1,.4,'* RPM setpoint per side: left wheels share vL, right wheels share vR.\n  Six PID loops run in parallel (FL ML RL FR MR RR).',fontsize=8)
ax.set_title('Mechatronics: 6-wheel motor control architecture',fontweight='bold')
plt.savefig('figures/01_block_diagram.png',bbox_inches='tight'); plt.close()

# 2 Straight
t=g('straight','t'); fig,ax=plt.subplots(3,1,figsize=(10,8),sharex=True)
ax[0].plot(t,g('straight','v_cmd'),'k--',label='v command'); ax[0].plot(t,g('straight','v'),'b',label='v measured (encoders)')
ax[0].set_ylabel('m/s'); ax[0].legend(); ax[0].set_title('Straight driving: 1.0 m/s then 1.5 m/s then stop')
for i in range(6): ax[1].plot(t,g('straight','rpm')[:,i],color=C[i],label=NAMES[i],lw=1)
ax[1].plot(t,g('straight','rpm_sp')[:,0],'k--',lw=1.2,label='setpoint'); ax[1].set_ylabel('wheel RPM'); ax[1].legend(ncol=7,fontsize=7)
ax[2].plot(t,g('straight','duty')); ax[2].set_ylabel('PWM duty'); ax[2].set_xlabel('time (s)')
plt.tight_layout(); plt.savefig('figures/02_straight_driving.png'); plt.close()

# 3 Pivot
t=g('pivot','t'); fig,ax=plt.subplots(3,1,figsize=(10,8),sharex=True)
ax[0].plot(t,g('pivot','w_cmd'),'k--',label='w command'); ax[0].plot(t,g('pivot','w'),'r',label='yaw rate achieved'); ax[0].set_ylabel('rad/s'); ax[0].legend()
ax[0].set_title('Turn on the spot (pivot): +1.0 rad/s then -1.0 rad/s')
for i in range(6): ax[1].plot(t,g('pivot','rpm')[:,i],color=C[i],label=NAMES[i],lw=1)
ax[1].set_ylabel('wheel RPM'); ax[1].legend(ncol=6,fontsize=7)
ax[2].plot(np.degrees(g('pivot','th')),label='heading'); ax[2].clear(); ax[2].plot(t,np.degrees(g('pivot','th')),'g'); ax[2].set_ylabel('heading (deg)'); ax[2].set_xlabel('time (s)')
plt.tight_layout(); plt.savefig('figures/03_pivot_turn.png'); plt.close()

# 4 Mission path + 5 wheel rpm
fig,ax=plt.subplots(1,2,figsize=(12,5))
ax[0].plot(g('mission','x'),g('mission','y'),'b',lw=2); ax[0].plot(0,0,'go',ms=9,label='start'); ax[0].plot(g('mission','x')[-1],g('mission','y')[-1],'rs',ms=9,label='end')
ax[0].set_aspect('equal'); ax[0].set_title('Mission path from encoder odometry (m)'); ax[0].legend(); ax[0].set_xlabel('x (m)'); ax[0].set_ylabel('y (m)')
t=g('mission','t'); ax[1].plot(t,g('mission','rpm')[:,:3].mean(1),'b',label='left side RPM'); ax[1].plot(t,g('mission','rpm')[:,3:].mean(1),'r',label='right side RPM')
ax[1].plot(t,g('mission','rpm_sp')[:,0],'b:',lw=1); ax[1].plot(t,g('mission','rpm_sp')[:,3],'r:',lw=1)
ax[1].set_title('Left / right wheel speed in the mission'); ax[1].set_xlabel('time (s)'); ax[1].legend()
plt.tight_layout(); plt.savefig('figures/04_mission_path.png'); plt.close()

# 5 PID vs open loop
fig,ax=plt.subplots(1,2,figsize=(12,4.5))
for nm,c,l in [('straight','b','PID closed loop'),('open_loop','r','open loop (no feedback)')]:
    ax[0].plot(g(nm,'t'),g(nm,'v'),c,label=l)
    ax[1].plot(g(nm,'t'),np.degrees(g(nm,'th')),c,label=l)
ax[0].axhline(1.0,color='k',ls='--',lw=.8); ax[0].set_xlim(0,9); ax[0].set_ylim(0,1.2); ax[0].set_title('Speed (target 1.0 m/s)'); ax[0].set_xlabel('time (s)'); ax[0].legend()
ax[1].set_xlim(0,9); ax[1].set_title('Heading drift while driving straight'); ax[1].set_ylabel('deg'); ax[1].set_xlabel('time (s)'); ax[1].legend()
plt.tight_layout(); plt.savefig('figures/05_pid_vs_open_loop.png'); plt.close()

# 6 slope+payload+battery
fig,ax=plt.subplots(1,3,figsize=(14,4.2))
t=g('slope_payload','t'); ax[0].plot(t,g('slope_payload','v'),'b'); ax[0].plot(t,g('slope_payload','v_cmd'),'k--'); ax[0].set_title('15° slope, 20 kg payload: speed'); ax[0].set_xlabel('time (s)')
ax[1].plot(t,np.abs(g('slope_payload','cur')).mean(1),'r',label='slope + payload'); ax[1].plot(g('straight','t')[:len(t)],np.abs(g('straight','cur')).mean(1)[:len(t)],'g',label='flat, no payload')
ax[1].set_title('Mean motor current (A)'); ax[1].legend(); ax[1].set_xlabel('time (s)')
ax[2].plot(g('straight','t'),g('straight','v'),'b',label='25.9 V'); ax[2].plot(g('low_batt','t'),g('low_batt','v'),'r--',label='21 V (empty)'); ax[2].set_title('Battery sag: same speed at 21 V'); ax[2].legend(); ax[2].set_xlabel('time (s)'); ax[2].set_xlim(0,12)
plt.tight_layout(); plt.savefig('figures/06_slope_payload_battery.png'); plt.close()

# 7 Gain table
import sys
sys.path.insert(0,'src')
print('figures done')
