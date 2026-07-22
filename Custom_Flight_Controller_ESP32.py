#include <Wire.h>
#include <ESP32Servo.h>

volatile float gx, gy, gz;
float gx_bias, gy_bias, gz_bias, ax_bias, ay_bias, az_bias;  // use of this variables

int esc_hz = 500;

float kp_ang_r = 2.0, kp_ang_p = 2.0;// why no yaw
float ki_ang_r = 0.5, ki_ang_p = 0.5;
float kd_ang_r = 0.007, kd_ang_p = 0.007;

float kp_rt_r = 0.625, ki_rt_r = 2.1, kd_rt_r = 0.0088;
float kp_rt_p = 0.625, ki_rt_p = 2.1, kd_rt_p = 0.0088;
float kp_rt_y = 4.0,   ki_rt_y = 3.0, kd_rt_y = 0.0;

uint32_t cyc_timer;
float dt = 0.004;
 
Servo m1, m2, m3, m4;
const int m1_pin = 13, m2_pin = 12, m3_pin = 16, m4_pin = 27;

volatile uint32_t now_us;
volatile uint32_t edge1=0, edge2=0, edge3=0, edge4=0, edge5=0, edge6=0;
volatile uint32_t rise1, rise2, rise3, rise4, rise5, rise6;
volatile int rx[6];
const int rx1=34, rx2=35, rx3=32, rx4=33, rx5=25, rx6=26;

volatile float pt_r, it_r, dt_r, pid_r;
volatile float pt_p, it_p, dt_p, pid_p;
volatile float pt_y, it_y, dt_y, pid_y;

int idle_pw = 1170, cutoff_pw = 1000;

volatile float sp_rt_r, sp_rt_p, sp_rt_y;  // use of this
volatile float err_rt_r, err_rt_p, err_rt_y;
volatile float cmd_r, cmd_t, cmd_p, cmd_y;
volatile float prev_err_rt_r, prev_err_rt_p, prev_err_rt_y;
volatile float prev_it_rt_r,  prev_it_rt_p,  prev_it_rt_y;

volatile float ax, ay, az;
volatile float ang_r, ang_p;

// Kalman filter state
volatile float kal_r = 0, kal_unc_r = 4.0;   // uncertainty = 2*2
volatile float kal_p = 0, kal_unc_p = 4.0;
volatile float kal_gain_r, kal_gain_p;

// Complementary filter (kept for Serial comparison)
float cf_r = 0.0f, cf_p = 0.0f;

volatile float sp_ang_r, sp_ang_p;
volatile float err_ang_r, err_ang_p;
volatile float prev_err_ang_r, prev_err_ang_p;
volatile float prev_it_ang_r,  prev_it_ang_p;

volatile float pw1, pw2, pw3, pw4;

// ── helpers ──────────────────────────────────────────────────────────────────
inline float clamp400(float v) { return v>400?400:(v<-400?-400:v); }
inline float clamp20(float v)  { return v>20?20:(v<-20?-20:v); }

void blink_led(int pin, int n, int ms) {
  for (int i=0; i<n; i++) { digitalWrite(pin,HIGH); delay(ms); digitalWrite(pin,LOW); delay(ms); }
}

// ── RC interrupt ──────────────────────────────────────────────────────────────
void rx_isr() {
  now_us = micros();
  if (digitalRead(rx1)) { if (!edge1){edge1=1;rise1=now_us;} } else if (edge1){edge1=0;rx[0]=now_us-rise1;}
  if (digitalRead(rx2)) { if (!edge2){edge2=1;rise2=now_us;} } else if (edge2){edge2=0;rx[1]=now_us-rise2;}
  if (digitalRead(rx3)) { if (!edge3){edge3=1;rise3=now_us;} } else if (edge3){edge3=0;rx[2]=now_us-rise3;}
  if (digitalRead(rx4)) { if (!edge4){edge4=1;rise4=now_us;} } else if (edge4){edge4=0;rx[3]=now_us-rise4;}
  if (digitalRead(rx5)) { if (!edge5){edge5=1;rise5=now_us;} } else if (edge5){edge5=0;rx[4]=now_us-rise5;}
  if (digitalRead(rx6)) { if (!edge6){edge6=1;rise6=now_us;} } else if (edge6){edge6=0;rx[5]=now_us-rise6;}
}

// ── setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  pinMode(15, OUTPUT);
  blink_led(15, 9, 100);

  pinMode(rx1,INPUT_PULLUP); pinMode(rx2,INPUT_PULLUP);// why pull up
  pinMode(rx3,INPUT_PULLUP); pinMode(rx4,INPUT_PULLUP);
  pinMode(rx5,INPUT_PULLUP); pinMode(rx6,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(rx1), rx_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(rx2), rx_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(rx3), rx_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(rx4), rx_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(rx5), rx_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(rx6), rx_isr, CHANGE);
  delay(100);

  Wire.setClock(400000); Wire.begin(); delay(250);
  Wire.beginTransmission(0x68); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();

  ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2); ESP32PWM::allocateTimer(3);
  delay(1000);

  m1.attach(m1_pin,1000,2000); delay(1000); m1.setPeriodHertz(esc_hz); delay(100);
  m2.attach(m2_pin,1000,2000); delay(1000); m2.setPeriodHertz(esc_hz); delay(100);
  m3.attach(m3_pin,1000,2000); delay(1000); m3.setPeriodHertz(esc_hz); delay(100);
  m4.attach(m4_pin,1000,2000); delay(1000); m4.setPeriodHertz(esc_hz); delay(100);

  m1.writeMicroseconds(1000); m2.writeMicroseconds(1000);
  m3.writeMicroseconds(1000); m4.writeMicroseconds(1000);
  delay(500);

  blink_led(15, 2, 500);

  gx_bias= 0.27; gy_bias=-0.85; gz_bias=-2.09;
  ax_bias= 0.03; ay_bias= 0.01; az_bias=-0.07;

  cyc_timer = micros();
}

// ── loop ──────────────────────────────────────────────────────────────────────
void loop() {

  // --- Read IMU (DLPF 0x05 for accel, 0x08 gyro range ±500°/s) ---
  Wire.beginTransmission(0x68); Wire.write(0x1A); Wire.write(0x05); Wire.endTransmission();
  Wire.beginTransmission(0x68); Wire.write(0x1C); Wire.write(0x10); Wire.endTransmission();
  Wire.beginTransmission(0x68); Wire.write(0x3B); Wire.endTransmission();
  Wire.requestFrom(0x68, 6);
  int16_t axr = Wire.read()<<8|Wire.read();
  int16_t ayr = Wire.read()<<8|Wire.read();
  int16_t azr = Wire.read()<<8|Wire.read();
  Wire.beginTransmission(0x68); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();
  Wire.beginTransmission(0x68); Wire.write(0x43); Wire.endTransmission();
  Wire.requestFrom(0x68, 6);
  int16_t gxr = Wire.read()<<8|Wire.read();
  int16_t gyr = Wire.read()<<8|Wire.read();
  int16_t gzr = Wire.read()<<8|Wire.read();

  gx = (float)gxr/65.5 - gx_bias;
  gy = (float)gyr/65.5 - gy_bias;
  gz = (float)gzr/65.5 - gz_bias;
  ax = (float)axr/4096  - ax_bias;
  ay = (float)ayr/4096  - ay_bias;
  az = (float)azr/4096  - az_bias;

  ang_r =  atan(ay/sqrt(ax*ax+az*az))*57.29;
  ang_p = -atan(ax/sqrt(ay*ay+az*az))*57.29;

  // --- Kalman filter (Roll) ---
  kal_r     += dt * gx;                        // predict state
  kal_unc_r += dt*dt * 16.0f;                  // predict uncertainty (4 deg/s variance)
  kal_gain_r = kal_unc_r / (kal_unc_r + 9.0f); // gain  (3 deg std dev => 9 variance)
  kal_r     += kal_gain_r * (ang_r - kal_r);   // update state
  kal_unc_r *= (1.0f - kal_gain_r);            // update uncertainty
  kal_r      = clamp20(kal_r);

  // --- Kalman filter (Pitch) ---
  kal_p     += dt * gy;
  kal_unc_p += dt*dt * 16.0f;
  kal_gain_p = kal_unc_p / (kal_unc_p + 9.0f);
  kal_p     += kal_gain_p * (ang_p - kal_p);
  kal_unc_p *= (1.0f - kal_gain_p);
  kal_p      = clamp20(kal_p);

  // --- Complementary filter (kept for Serial comparison only) ---
  cf_r = clamp20(0.991f*(cf_r + gx*dt) + 0.009f*ang_r);
  cf_p = clamp20(0.991f*(cf_p + gy*dt) + 0.009f*ang_p);

  // --- RC inputs ---
  sp_ang_r = 0.1f  * (rx[0] - 1500);
  sp_ang_p = 0.1f  * (rx[1] - 1500);
  cmd_t    = rx[2];
  sp_rt_y  = 0.15f * (rx[3] - 1500);

  // --- Angle PID → rate setpoint (Roll) using Kalman angle ---
  err_ang_r = sp_ang_r - kal_r;
  pt_r = kp_ang_r * err_ang_r;
  it_r = clamp400(prev_it_ang_r + ki_ang_r*(err_ang_r+prev_err_ang_r)*(dt/2));
  dt_r = kd_ang_r*(err_ang_r - prev_err_ang_r)/dt;
  sp_rt_r   = clamp400(pt_r + it_r + dt_r);
  prev_err_ang_r = err_ang_r; prev_it_ang_r = it_r;

  // --- Angle PID → rate setpoint (Pitch) using Kalman angle ---
  err_ang_p = sp_ang_p - kal_p;
  pt_p = kp_ang_p * err_ang_p;
  it_p = clamp400(prev_it_ang_p + ki_ang_p*(err_ang_p+prev_err_ang_p)*(dt/2));
  dt_p = kd_ang_p*(err_ang_p - prev_err_ang_p)/dt;
  sp_rt_p   = clamp400(pt_p + it_p + dt_p);
  prev_err_ang_p = err_ang_p; prev_it_ang_p = it_p;

  // --- Rate PID (Roll) ---
  err_rt_r = sp_rt_r - gx;
  pt_r = kp_rt_r * err_rt_r;
  it_r = clamp400(prev_it_rt_r + ki_rt_r*(err_rt_r+prev_err_rt_r)*(dt/2));
  dt_r = kd_rt_r*(err_rt_r - prev_err_rt_r)/dt;
  cmd_r = clamp400(pt_r + it_r + dt_r);
  prev_err_rt_r = err_rt_r; prev_it_rt_r = it_r;

  // --- Rate PID (Pitch) ---
  err_rt_p = sp_rt_p - gy;
  pt_p = kp_rt_p * err_rt_p;
  it_p = clamp400(prev_it_rt_p + ki_rt_p*(err_rt_p+prev_err_rt_p)*(dt/2));
  dt_p = kd_rt_p*(err_rt_p - prev_err_rt_p)/dt;
  cmd_p = clamp400(pt_p + it_p + dt_p);
  prev_err_rt_p = err_rt_p; prev_it_rt_p = it_p;

  // --- Rate PID (Yaw) ---
  err_rt_y = sp_rt_y - gz;
  pt_y = kp_rt_y * err_rt_y;
  it_y = clamp400(prev_it_rt_y + ki_rt_y*(err_rt_y+prev_err_rt_y)*(dt/2));
  dt_y = kd_rt_y*(err_rt_y - prev_err_rt_y)/dt;
  cmd_y = clamp400(pt_y + it_y + dt_y);
  prev_err_rt_y = err_rt_y; prev_it_rt_y = it_y;

  // --- Throttle cap ---
  if (cmd_t > 1800) cmd_t = 1800;

  // --- Motor mixing ---
  // pw1=FR(CCW)  pw2=RR(CW)  pw3=RL(CCW)  pw4=FL(CW)
  pw1 = cmd_t - cmd_r - cmd_p - cmd_y;
  pw2 = cmd_t - cmd_r + cmd_p + cmd_y;
  pw3 = cmd_t + cmd_r + cmd_p - cmd_y;
  pw4 = cmd_t + cmd_r - cmd_p + cmd_y;

  if (pw1>2000) pw1=1999; if (pw2>2000) pw2=1999;
  if (pw3>2000) pw3=1999; if (pw4>2000) pw4=1999;
  if (pw1<idle_pw) pw1=idle_pw; if (pw2<idle_pw) pw2=idle_pw;
  if (pw3<idle_pw) pw3=idle_pw; if (pw4<idle_pw) pw4=idle_pw;

  // --- Disarm when throttle low ---
  if (rx[2] < 1030) {
    pw1=pw2=pw3=pw4=cutoff_pw;
    prev_err_rt_r=prev_err_rt_p=prev_err_rt_y=0;
    prev_it_rt_r =prev_it_rt_p =prev_it_rt_y =0;
    prev_err_ang_r=prev_err_ang_p=0;
    prev_it_ang_r =prev_it_ang_p =0;
  }

  m1.writeMicroseconds(pw1); m2.writeMicroseconds(pw2);
  m3.writeMicroseconds(pw3); m4.writeMicroseconds(pw4);

  // --- Serial debug ---
  Serial.printf("RX:%d %d %d %d %d-%d | ", rx[0],rx[1],rx[2],rx[3],rx[4],rx[5]);
  Serial.printf("MOT:%d %d %d %d | ", (int)pw1,(int)pw2,(int)pw3,(int)pw4);
  Serial.printf("SP:%.2f %.2f %.2f | ", sp_rt_r,sp_rt_p,sp_rt_y);
  Serial.printf("ACC:%.3f %.3f %.3f | ", ax,ay,az);
  Serial.printf("GYR:%.3f %.3f %.3f | ", gx,gy,gz);
  Serial.printf("PID:%.2f %.2f %.2f | ", cmd_p,cmd_r,cmd_y);
  Serial.printf("ANG:R%.2f P%.2f | ", ang_r,ang_p);
  Serial.printf("KAL:R%.2f P%.2f | ", kal_r,kal_p);
  Serial.printf("CF:R%.2f P%.2f\n", cf_r,cf_p);

  // Serial plotter — Kalman vs Complementary comparison
  Serial.printf("%.2f %.2f %.2f %.2f\n", kal_r,kal_p,cf_r,cf_p);

  while (micros() - cyc_timer < (uint32_t)(dt*1000000));
  cyc_timer = micros();
}
