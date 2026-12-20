"""
ACC2N_AGV_0.1a  |  Mechatronics: motor control of the 6 hub motors
Per-wheel PID speed control with encoder feedback, driven by (v, w).
Pure Python + NumPy. 24 V DC motor model used (brushless equivalent), as the brief allows.
"""
import numpy as np

# ---------------- Datasheet constants ----------------
VBAT      = 25.9            # V nominal (21 empty, 29.4 full)
P_RATED   = 100.0           # W per motor
T_RATED   = 6.0             # N.m rated torque
RPM_RATED = 100.0           # RPM at 24 V
W_RATED   = RPM_RATED*2*np.pi/60
R_WHEEL   = 0.150           # m (300 mm dia)
TRACK     = 0.650           # m, left-right wheel spacing (hull width)
MASS      = 60.0            # kg vehicle
PAYLOAD   = 20.0            # kg
I_MAX     = 15.0            # A per driver channel
V_MAX, W_MAX = 1.5, 1.0     # command limits

# ---------------- DC motor model (24 V, 100 W, 6 Nm, 100 RPM) ----------------
# Rated point: V=24, w=W_RATED. Choose R so stall current is modest, ke from no-load.
R_ARM   = 0.9               # ohm (phase-to-phase equivalent)
KE      = 24.0/(W_RATED*1.0)*0.93   # V.s/rad, ~2.13 (small drop at rated load)
KT      = KE                # N.m/A
L_ARM   = 1.5e-3            # H
J_ROT   = 0.012             # kg.m^2 rotor+hub+wheel inertia reflected to the wheel
B_VISC  = 0.05              # N.m.s/rad viscous friction
T_COUL  = 0.25              # N.m coulomb friction

ENC_PPR = 4096              # counts/rev after 4x decoding (1024 PPR quadrature encoder on the motor shaft)
CTRL_HZ = 50                # wheel speed loop rate (matches interface: 50 Hz)
SIM_HZ  = 5000              # plant integration rate
PWM_RES = 1.0

class Motor:
    def __init__(self):
        self.w = 0.0; self.i = 0.0; self.theta = 0.0
    def step(self, v_applied, t_load, dt):
        # electrical (semi-implicit) + mechanical
        di = (v_applied - R_ARM*self.i - KE*self.w)/L_ARM
        self.i += di*dt
        self.i = float(np.clip(self.i, -I_MAX, I_MAX))      # driver current limit
        t_motor = KT*self.i
        fric = B_VISC*self.w + T_COUL*np.tanh(self.w/0.2)
        dw = (t_motor - fric - t_load)/J_ROT
        self.w += dw*dt
        self.theta += self.w*dt
        return self.i

class Encoder:
    """Quadrature encoder: counts, quantised; speed from count delta per control period."""
    def __init__(self): self.last = 0; self.rpm = 0.0
    def read(self, theta, dt):
        counts = int(np.floor(theta/(2*np.pi)*ENC_PPR))
        d = counts - self.last; self.last = counts
        raw = d/ENC_PPR/dt*60.0
        self.rpm += 0.6*(raw - self.rpm)      # light first-order filter on speed
        return self.rpm

class PID:
    def __init__(self, kp, ki, kd, umin=-1.0, umax=1.0, tau_d=0.02):
        self.kp,self.ki,self.kd = kp,ki,kd
        self.umin,self.umax = umin,umax
        self.i = 0.0; self.prev_meas = 0.0; self.d_f = 0.0; self.tau_d = tau_d
    def reset(self): self.i = 0.0; self.d_f = 0.0
    def update(self, sp, meas, dt, ff=0.0):
        e = sp - meas
        # derivative on measurement (no kick), low-pass filtered
        d_raw = -(meas - self.prev_meas)/dt
        a = dt/(self.tau_d+dt)
        self.d_f += a*(d_raw - self.d_f)
        self.prev_meas = meas
        u_unsat = ff + self.kp*e + self.i + self.kd*self.d_f
        u = float(np.clip(u_unsat, self.umin, self.umax))
        # conditional-integration anti-windup
        if (u == u_unsat) or (np.sign(e) != np.sign(u_unsat)):
            self.i += self.ki*e*dt
            self.i = float(np.clip(self.i, self.umin, self.umax))
        return u

def slew(prev, target, rate, dt):
    d = np.clip(target-prev, -rate*dt, rate*dt)
    return prev + d

def kinematics(v, w):
    """Skid-steer (v, w) -> left/right wheel angular speed [rad/s] and RPM."""
    v = float(np.clip(v, -V_MAX, V_MAX)); w = float(np.clip(w, -W_MAX, W_MAX))
    vl = v - w*TRACK/2; vr = v + w*TRACK/2
    wl, wr = vl/R_WHEEL, vr/R_WHEEL
    return wl*60/(2*np.pi), wr*60/(2*np.pi)

def kinematics_raw(v, w):
    """Same as kinematics() but w may exceed 1.0 (the yaw loop trim); wheel RPM is still clamped to 100 RPM."""
    v = float(np.clip(v, -V_MAX, V_MAX))
    vl = v - w*TRACK/2; vr = v + w*TRACK/2
    k = 60/(2*np.pi*R_WHEEL)
    return float(np.clip(vl*k,-RPM_RATED,RPM_RATED)), float(np.clip(vr*k,-RPM_RATED,RPM_RATED))

# wheel layout: 0 FL, 1 ML, 2 RL, 3 FR, 4 MR, 5 RR
SIDE = np.array([0,0,0,1,1,1])
NAMES = ["FL","ML","RL","FR","MR","RR"]

class AGVMotorControl:
    def __init__(self, kp=0.006, ki=0.10, kd=0.0, scrub_gain=1.0, slope_deg=0.0, payload=0.0,
                 vbat=VBAT, ff_on=True, seed=1, mass_split=None, yaw_loop=True):
        self.m   = [Motor() for _ in range(6)]
        self.enc = [Encoder() for _ in range(6)]
        self.pid = [PID(kp,ki,kd) for _ in range(6)]
        self.sp_slew = np.zeros(6)
        self.vbat = vbat; self.ff_on = ff_on
        self.slope = np.radians(slope_deg)
        self.mass = MASS + payload
        self.scrub = scrub_gain
        self.rng = np.random.default_rng(seed)
        self.duty = np.zeros(6); self.meas = np.zeros(6)
        # per-wheel parameter mismatch (+-4 %) to show feedback beats open-loop
        self.mis = 1 + 0.04*self.rng.standard_normal(6)
        # pose
        self.x = self.y = self.th = 0.0
        self.v_est = 0.0; self.w_est = 0.0
        self.yaw_loop = yaw_loop
        self.yaw_i = 0.0; self.gyro_f = 0.0
        self.KPW, self.KIW = 0.9, 1.6          # yaw-rate PI gains (command trim, rad/s per rad/s)

    def wheel_load_torque(self, side_idx, vl_w, vr_w, w_cmd):
        """Torque each wheel must overcome: rolling, slope share, skid scrub when turning."""
        g = 9.81
        n = 6
        Fn = self.mass*g/n*np.cos(self.slope)
        crr = 0.03
        t_roll = crr*Fn*R_WHEEL
        t_slope = self.mass*g*np.sin(self.slope)/n*R_WHEEL
        # skid scrub: lateral friction resists yaw; adds resistive torque ~ mu*Fn*R*|w| factor
        mu_s = 0.45*self.scrub
        t_scrub = mu_s*Fn*R_WHEEL*min(1.0, abs(w_cmd)/0.3)*0.55
        return t_roll, t_slope, t_scrub

    def run(self, profile, T, log_every=1):
        """profile(t)->(v,w). returns dict of logs at control rate."""
        dt_c = 1.0/CTRL_HZ
        sub  = int(SIM_HZ/CTRL_HZ)
        dt_s = 1.0/SIM_HZ
        N = int(T*CTRL_HZ)
        L = {k:[] for k in ["t","v_cmd","w_cmd","rpm_sp","rpm","duty","cur","x","y","th","v","w","vbus"]}
        sp_rpm = np.zeros(6)
        for k in range(N):
            t = k*dt_c
            v_c, w_c = profile(t)
            # ---- outer loop: IMU gyro yaw-rate PI trims w so the vehicle really turns at the commanded rate
            if self.yaw_loop:
                e_w = w_c - self.gyro_f
                self.yaw_i = float(np.clip(self.yaw_i + self.KIW*e_w*dt_c, -0.8, 0.8))
                w_adj = float(np.clip(w_c + self.KPW*e_w*0.0 + self.yaw_i, -W_MAX*1.8, W_MAX*1.8)) if abs(w_c)>1e-3 else 0.0
                if abs(w_c)<=1e-3: self.yaw_i = 0.0
            else:
                w_adj = w_c
            rl, rr = kinematics_raw(v_c, w_adj)
            target = np.array([rl,rl,rl,rr,rr,rr])
            # slew limiter on the setpoint (acceleration limit ~ 1.0 m/s^2 equivalent)
            rate = (1.0/R_WHEEL)*60/(2*np.pi)    # RPM per second
            self.sp_slew = np.array([slew(self.sp_slew[i], target[i], rate, dt_c) for i in range(6)])
            # PID per wheel on encoder RPM
            for i in range(6):
                ff = (self.sp_slew[i]/RPM_RATED)*(24.0/self.vbat) if self.ff_on else 0.0
                self.duty[i] = self.pid[i].update(self.sp_slew[i], self.meas[i], dt_c, ff=ff)
            # plant integrate
            cur_acc = np.zeros(6)
            for s in range(sub):
                for i in range(6):
                    t_roll, t_slope, t_scrub = self.wheel_load_torque(SIDE[i], 0, 0, w_c)
                    wi = self.m[i].w
                    sgn = np.tanh(wi/0.3)
                    tl = (t_roll*sgn + t_slope + t_scrub*np.sign(wi if abs(wi)>1e-3 else 0))*self.mis[i]
                    vap = self.duty[i]*self.vbat*self.mis[i]**0.5
                    cur_acc[i] += self.m[i].step(vap, tl, dt_s)
            cur = cur_acc/sub
            # encoder read -> measured RPM
            for i in range(6):
                self.meas[i] = self.enc[i].read(self.m[i].theta, dt_c)
            # body velocity from encoders (skid-steer: effective track widened by scrub)
            wl = np.mean(self.meas[:3])*2*np.pi/60; wr = np.mean(self.meas[3:])*2*np.pi/60
            vl, vr = wl*R_WHEEL, wr*R_WHEEL
            v = (vl+vr)/2
            # true yaw loses a fraction to skid scrub (effective track factor 1.30)
            w = (vr-vl)/(TRACK*1.30) if abs(v_c)<0.05 or True else 0
            gyro = w + 0.002*self.rng.standard_normal()      # IMU gyro, 100 Hz class, small noise
            self.gyro_f += 0.5*(gyro - self.gyro_f)
            self.th += w*dt_c
            self.x += v*np.cos(self.th)*dt_c; self.y += v*np.sin(self.th)*dt_c
            vbus = self.vbat - 0.02*np.sum(np.abs(cur))
            for key,val in zip(L.keys(), [t,v_c,w_c,self.sp_slew.copy(),self.meas.copy(),self.duty.copy(),cur,self.x,self.y,self.th,v,w,vbus]):
                L[key].append(val)
        return {k:np.array(v) for k,v in L.items()}

# ---------------- Command profiles ----------------
def prof_straight(t):
    if t < 0.5: return 0,0
    if t < 8.0: return 1.0, 0.0
    if t < 11.0: return 1.5, 0.0
    return 0.0, 0.0
def prof_pivot(t):
    if t < 0.5: return 0,0
    if t < 5.0: return 0.0, 1.0
    if t < 10.0: return 0.0, -1.0
    return 0,0
def prof_arc(t):
    if t < 0.5: return 0,0
    if t < 12.0: return 1.0, 0.5
    return 0,0
def prof_mission(t):
    # straight, 90 deg arc, straight, pivot, reverse
    if t < 0.5: return 0,0
    if t < 5.0:  return 1.0, 0.0
    if t < 8.14: return 1.0, 0.5
    if t < 12.0: return 1.0, 0.0
    if t < 14.0: return 0.0, 0.8
    if t < 17.0: return -0.6, 0.0
    return 0,0
