import json
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib import colors
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Image, PageBreak, Table, TableStyle, KeepTogether
from PIL import Image as PI
S=json.load(open('data/summary.json'))
ss=getSampleStyleSheet()
H1=ParagraphStyle('H1',parent=ss['Heading1'],textColor=colors.HexColor('#2f3d1f'),fontSize=16,spaceAfter=6)
H2=ParagraphStyle('H2',parent=ss['Heading2'],textColor=colors.HexColor('#2f3d1f'),fontSize=12,spaceAfter=4)
B=ParagraphStyle('B',parent=ss['BodyText'],fontSize=10,leading=14)
CAP=ParagraphStyle('C',parent=B,fontSize=8.5,textColor=colors.grey,spaceAfter=8)
TT=ParagraphStyle('TT',parent=ss['Title'],fontSize=34,textColor=colors.HexColor('#2f3d1f'),spaceAfter=10)
CEN=ParagraphStyle('CEN',parent=B,alignment=1,fontSize=13,leading=20)
def img(path,w=170*mm):
    iw,ih=PI.open(path).size; return Image(path,width=w,height=w*ih/iw)
GH="https://github.com/damisasj01-lab/ACC2N_AGV_0.1a_Suleiman_Mechatronics"
doc=SimpleDocTemplate('report/ACC2N_AGV_0.1a_Suleiman_Mechatronics.pdf',pagesize=A4,leftMargin=18*mm,rightMargin=18*mm,topMargin=16*mm,bottomMargin=16*mm,title='ACC2N_AGV_0.1a Mechatronics',author='Suleiman Jovani Damisa')
st=[]
# Front page
st+= [Spacer(1,50*mm),Paragraph('ACC<super>2</super>N_AGV_0.1a',TT),Paragraph('Autonomous Ground Vehicle design task<br/>Accidental Nerds selection | Individual work',CEN),Spacer(1,18*mm),
 Paragraph('<b>Motor Control of the 6 Hub Motors</b><br/>PID speed control with encoder feedback, driven by the v and w command',CEN),Spacer(1,22*mm),
 Paragraph('<b>Full name:</b> Suleiman Jovani Damisa<br/><b>Department:</b> Mechatronics Engineering<br/><b>GitHub:</b><br/><font size=10>'+GH+'</font>',CEN),PageBreak()]
# 1 What I designed
st+=[Paragraph('1. What I designed',H1),
Paragraph('The task for Mechatronics is speed control of the six hub motors with encoder feedback (PID), driven by the v and w command, with simulations of straight driving and turning. I designed and simulated a complete motor control system for the 6x6 skid-steer AGV, using the datasheet numbers.',B),Spacer(1,3*mm),
Paragraph('How it works',H2),
Paragraph('<b>1. Command in.</b> The controller receives linear speed v (-1.5 to 1.5 m/s) and turn rate w (-1.0 to 1.0 rad/s), 20 times per second, as set by the interface rules.<br/>'
'<b>2. Skid-steer kinematics.</b> Left wheels run at vL = v - w&middot;b/2 and right wheels at vR = v + w&middot;b/2 (wheel radius 0.15 m, track b = 0.65 m). These are converted to RPM. The three wheels on each side share one setpoint, so the vehicle can turn on the spot when v = 0.<br/>'
'<b>3. Slew limiter.</b> Setpoints can change by at most 1 m/s per second, which protects traction and the load.<br/>'
'<b>4. Six PID loops at 50 Hz.</b> Each wheel has its own PID. The encoder (4096 counts per revolution) gives the real RPM. The PID output is a PWM duty for one channel of the 24 V, 15 A motor driver. The loop has feed-forward (fast response), derivative on measurement (no kick), and conditional-integration anti-windup.<br/>'
'<b>5. Yaw-rate outer loop.</b> In skid steering the wheels scrub the ground, so the vehicle turns less than the wheel speeds suggest. A PI loop using the IMU gyro (100 Hz) trims w until the real yaw rate matches the command.<br/>'
'<b>6. Battery compensation.</b> The feed-forward is scaled by 24 V / battery voltage, so the speed stays the same from 29.4 V down to 21 V.',B),Spacer(1,3*mm),
Paragraph('Key parameters',H2)]
data=[['Item','Value'],['Motor model','24 V DC model (brushless equivalent), 100 W, 6 N.m, 100 RPM'],['Wheel / track','0.30 m diameter / 0.65 m'],['Speed loop rate','50 Hz (matches the wheel speed interface)'],['Gains','Kp = 0.006, Ki = 0.10, Kd = 0 (duty per RPM)'],['Encoder','4096 counts/rev per motor, filtered speed'],['Driver limit','15 A per channel (peak seen: 3 A)'],['RPM for 1.0 / 1.5 m/s','63.7 / 95.5 RPM (inside the 100 RPM limit)']]
t=Table(data,colWidths=[45*mm,125*mm]); t.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),colors.HexColor('#2f3d1f')),('TEXTCOLOR',(0,0),(-1,0),colors.white),('GRID',(0,0),(-1,-1),.4,colors.grey),('FONTSIZE',(0,0),(-1,-1),9),('VALIGN',(0,0),(-1,-1),'TOP')])); st+=[t,PageBreak()]
# 2 Design screenshots
st+=[Paragraph('2. Design screenshots',H1),img('figures/01_block_diagram.png'),Paragraph('Figure 1. Control architecture: command, kinematics, slew limiter, six PIDs, PWM driver, motor, encoder feedback, and IMU yaw loop.',CAP),
Paragraph('The design is in code (Python). The motor model is a 24 V DC motor with armature resistance and inductance, rotor inertia, viscous and Coulomb friction, and a 15 A driver current limit. Each wheel has about 4 % random parameter mismatch to prove that feedback works when motors are not identical. The ESP32 firmware version of the same algorithm is in the repository (firmware folder).',B),PageBreak()]
# 3 Simulation screenshots
st+=[Paragraph('3. Simulation screenshots and results',H1),
Paragraph('<b>Straight driving.</b> All six wheels follow the same setpoint. At 1.0 m/s the speed error is under 0.001 %%, the heading drifts only %.2f degrees in 8 s, and the wheels differ by less than 1 RPM. At the 1.5 m/s maximum the vehicle reaches 1.500 m/s.'%abs(S['straight']['heading_drift_deg_at_8s']),B),img('figures/02_straight_driving.png',150*mm),Paragraph('Figure 2. Straight driving: speed, wheel RPM, and PWM duty.',CAP),PageBreak(),
Paragraph('<b>Turning on the spot.</b> With v = 0 and w = 1.0 rad/s, the left wheels reverse and the right wheels go forward. Without the yaw loop the vehicle only managed 0.77 rad/s (23 %% lost to skid scrub). With the IMU yaw loop it reaches %.3f rad/s and moves only %.4f m sideways.'%(S['pivot']['yaw_rate_rad_s'],S['pivot']['x_drift_m']),B),img('figures/03_pivot_turn.png',150*mm),Paragraph('Figure 3. Pivot turn: +1.0 then -1.0 rad/s.',CAP),PageBreak(),
Paragraph('<b>Combined mission.</b> Straight, arc, straight, pivot and reverse in one run. The path is drawn from the encoder odometry.',B),img('figures/04_mission_path.png'),Paragraph('Figure 4. Mission path and left/right wheel speed.',CAP),
Paragraph('<b>Why feedback matters.</b> The same run with the PID switched off (open loop) has a %+.1f %% speed error and %.1f degrees of heading drift in 8 s, because the motors are slightly different from each other.'%(S['open_loop']['err_pct'],abs(S['open_loop']['heading_drift_deg_at_8s'])),B),img('figures/05_pid_vs_open_loop.png',160*mm),Paragraph('Figure 5. Closed loop vs open loop.',CAP),PageBreak(),
Paragraph('<b>Hard cases: slope with payload, and a low battery.</b> On the 15 degree slope with the 20 kg payload (80 kg total) the vehicle still holds 1.0 m/s. Each motor works at %.2f N.m, just above the 6 N.m rating, so this is the limit of the datasheet motor and I flag it as a design finding. Current is only %.1f A of the 15 A driver limit. At 21 V (empty battery) the speed is unchanged.'%(S['slope_payload']['torque_per_wheel_Nm'],S['slope_payload']['mean_current_A']),B),img('figures/06_slope_payload_battery.png'),Paragraph('Figure 6. Slope + payload, motor current, and battery sag.',CAP),
Paragraph('Live dashboard (screen recording frames)',H2),img('figures/08_dashboard_pivot.png',150*mm),Paragraph('Figure 7. Dashboard frame during the pivot test (from the recording).',CAP),PageBreak()]
# results table
rows=[['Test','Result'],['Straight 1.0 m/s','error < 0.001 %%, drift %.2f deg / 8 s'%abs(S['straight']['heading_drift_deg_at_8s'])],['Straight 1.5 m/s','%.3f m/s'%S['straight']['speed_1p5_mps']],['Pivot w = 1.0 rad/s','%.3f rad/s achieved'%S['pivot']['yaw_rate_rad_s']],['Arc v=1.0, w=0.5','L %.1f RPM, R %.1f RPM'%(S['arc']['left_rpm'],S['arc']['right_rpm'])],['15 deg + 20 kg','holds 1.0 m/s, %.2f N.m per motor'%S['slope_payload']['torque_per_wheel_Nm']],['21 V battery','%.3f m/s'%S['low_batt']['speed_mps']],['Open loop (no PID)','%+.1f %% speed, %.1f deg drift'%(S['open_loop']['err_pct'],abs(S['open_loop']['heading_drift_deg_at_8s']))]]
t=Table(rows,colWidths=[55*mm,115*mm]); t.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),colors.HexColor('#2f3d1f')),('TEXTCOLOR',(0,0),(-1,0),colors.white),('GRID',(0,0),(-1,-1),.4,colors.grey),('FONTSIZE',(0,0),(-1,-1),9)]))
st+=[Paragraph('4. Summary of results',H1),t,Spacer(1,6*mm),
Paragraph('5. Software used',H1),
Paragraph('Python 3 with NumPy (simulation), Matplotlib (figures and the dashboard recording), FFmpeg (video encoding), ReportLab (this report), Arduino C++ for the reference ESP32 firmware (not run on hardware). The motor is a 24 V DC motor model, because the brief allows this when the simulator has no brushless motor.',B),Spacer(1,4*mm),
Paragraph('6. Sources',H1),
Paragraph('Skid-steer kinematics and PID with anti-windup are standard methods: Siegwart, Nourbakhsh and Scaramuzza, <i>Introduction to Autonomous Mobile Robots</i>; Astrom and Murray, <i>Feedback Systems</i>. Vehicle numbers come from the ACC2N_AGV_0.1a datasheet. The code, tuning and simulation are my own work.',B)]
doc.build(st); print('ok')
