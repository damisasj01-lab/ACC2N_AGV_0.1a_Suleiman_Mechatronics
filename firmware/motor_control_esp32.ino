// ACC2N_AGV_0.1a | Mechatronics | ESP32 motor control (reference firmware, same algorithm as the Python simulation)
// 6 hub motors, per-wheel PID on encoder RPM @50 Hz, driven by (v, w) @20 Hz, IMU yaw-rate outer loop.
// NOTE: written to match the simulation; not run on hardware (software-only task).
#include <Arduino.h>

const float R_WHEEL = 0.150f, TRACK = 0.650f;
const float V_MAX = 1.5f, W_MAX = 1.0f, RPM_MAX = 100.0f;
const float VBAT_NOM = 25.9f;
const int   ENC_CPR = 4096;          // counts per rev (4x quadrature)
const float DT = 0.02f;              // 50 Hz speed loop
const float KP = 0.006f, KI = 0.10f; // tuned in simulation
const float SLEW_RPM_PER_S = (1.0f / R_WHEEL) * 60.0f / (2 * PI); // 1 m/s^2

// wheel order: FL ML RL FR MR RR (0..2 left, 3..5 right)
const int PWM_PIN[6] = {12,13,14,15,16,17};   // LEDC PWM -> H-bridge
const int DIR_PIN[6] = {18,19,21,22,23,25};
const int ENA_PIN[6] = {26,27,32,33,34,35};   // encoder A (B on interrupt partner pins in real wiring)
volatile long enc_count[6];
long enc_last[6];
float rpm_meas[6], rpm_sp[6], rpm_slew[6], integ[6], duty[6];
float v_cmd = 0, w_cmd = 0, gyro_z = 0, yaw_i = 0;
bool estop = false;

void IRAM_ATTR isr0(){ enc_count[0]++; } // ...one ISR per channel in the full build

float clampf(float x,float lo,float hi){ return x<lo?lo:(x>hi?hi:x); }

void setupPins(){
  for(int i=0;i<6;i++){
    pinMode(DIR_PIN[i],OUTPUT);
    ledcSetup(i,20000,10);            // 20 kHz, 10-bit PWM
    ledcAttachPin(PWM_PIN[i],i);
  }
}

void speedLoop(){                     // call every 20 ms
  if(estop){ for(int i=0;i<6;i++){ ledcWrite(i,0); integ[i]=0; } return; }
  // outer yaw loop (IMU gyro) trims w so the vehicle really turns at the commanded rate
  float e_w = w_cmd - gyro_z;
  yaw_i = (fabs(w_cmd)>1e-3) ? clampf(yaw_i + 1.6f*e_w*DT,-0.8f,0.8f) : 0.0f;
  float w_adj = (fabs(w_cmd)>1e-3) ? w_cmd + yaw_i : 0.0f;
  float vl = clampf(v_cmd,-V_MAX,V_MAX) - w_adj*TRACK/2;
  float vr = clampf(v_cmd,-V_MAX,V_MAX) + w_adj*TRACK/2;
  float k = 60.0f/(2*PI*R_WHEEL);
  float tgt[6] = {vl*k,vl*k,vl*k,vr*k,vr*k,vr*k};
  for(int i=0;i<6;i++){
    tgt[i] = clampf(tgt[i],-RPM_MAX,RPM_MAX);
    rpm_sp[i] = rpm_slew[i] += clampf(tgt[i]-rpm_slew[i],-SLEW_RPM_PER_S*DT,SLEW_RPM_PER_S*DT);
    long c = enc_count[i]; long d = c - enc_last[i]; enc_last[i] = c;
    float raw = (float)d / ENC_CPR / DT * 60.0f;
    rpm_meas[i] += 0.4f*(raw - rpm_meas[i]);                      // filtered speed
    float vbat = VBAT_NOM;                                         // use measured battery V in the real build
    float ff = (rpm_sp[i]/RPM_MAX)*(24.0f/vbat);                   // feed-forward
    float e = rpm_sp[i]-rpm_meas[i];
    float u_un = ff + KP*e + integ[i];
    float u = clampf(u_un,-1,1);
    if(u==u_un || (e>0)!=(u_un>0)) integ[i] = clampf(integ[i]+KI*e*DT,-1,1);  // anti-windup
    duty[i]=u;
    digitalWrite(DIR_PIN[i], u>=0);
    ledcWrite(i,(int)(fabs(u)*1023));
  }
}

void setup(){ Serial.begin(115200); setupPins(); }
unsigned long t_last=0;
void loop(){
  // v,w arrive over WiFi at 20 Hz (parse into v_cmd,w_cmd); gyro_z from the IMU at 100 Hz
  if(millis()-t_last >= 20){ t_last += 20; speedLoop(); }
}
