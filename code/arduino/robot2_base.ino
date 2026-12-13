/*
 * ROBOT BASE cho Jetson Nano / ROS2  —  bản có BÙ VỊ TRÍ (đi thẳng)  —  ROBOT 2
 * Arduino Uno + L298N + 2× JGB37-520 12V 110rpm (encoder Hall)
 *
 * Arduino chỉ làm "lớp cơ sở": nhận RPM mục tiêu từ Jetson, chạy PID từng bánh,
 * gửi số xung encoder về. Động học, odometry, Nav2... chạy trên Jetson.
 *
 * MỚI so với bản cũ:
 *   PID vận tốc chỉ giữ cho TỐC ĐỘ đúng; phần quãng đường bị hụt lúc khởi động /
 *   khi gặp ma sát không bao giờ được bù lại -> 2 bánh đi lệch quãng đường -> xe lệch hướng.
 *   Thêm vòng BÙ VỊ TRÍ: mỗi bánh theo dõi "số xung lẽ ra phải đi" (tích phân RPM mục tiêu)
 *   trừ "số xung thực tế". Sai lệch này (posErr) được cộng vào PWM qua hệ số Kpos,
 *   nên 2 bánh luôn đi ĐÚNG quãng đường được yêu cầu -> xe giữ hướng.
 *
 * ===== GIAO THỨC SERIAL (115200, mỗi lệnh 1 dòng, kết thúc '\n') =====
 *  Jetson -> Arduino:
 *    V,<rpmL>,<rpmR>     đặt RPM mục tiêu (có dấu), vd: V,40.0,-40.0
 *    S                   dừng (phanh)
 *    R                   reset bộ đếm encoder
 *    P,<kp>,<ki>,<kd>    chỉnh PID vận tốc
 *    K,<kpos>            chỉnh hệ số bù vị trí (0 = tắt, giống bản cũ)
 *  Arduino -> Jetson (mỗi 50 ms):
 *    E,<countL>,<countR>,<rpmL>,<rpmR>,<pwmL>,<pwmR>,<posErrL>,<posErrR>
 *    (base_driver.py chỉ dùng 2 trường đầu nên vẫn tương thích)
 *  Thông báo khác bắt đầu bằng '#', vd: "# READY", "# STALL L", "# TIMEOUT"
 *
 *  An toàn: không nhận lệnh V trong CMD_TIMEOUT_MS -> tự dừng.
 *
 * ===== KHÁC ROBOT 1 (23/11/2026) =====
 *  - Uno đầu tiên của robot 2 hỏng chân D2 -> đã thay Uno khác, encoder R kênh A dùng lại D2.
 *    (Nếu lại phải dùng Uno hỏng D2: xem encoder_test.ino, cách chuyển A sang D12 bằng PCINT4.)
 *  - Motor kênh L quay ngược -> MOT_L = -1 (nếu đã đổi dây OUT1/OUT2 thì đặt MOT_L = 1).
 *  - Chiều encoder: DIR_L = 1, DIR_R = 1 (24/11: DIR_R = -1 làm R báo âm khi chạy tiến -> REVERSED R).
 *
 * ===== ĐẤU DÂY =====
 *  L298N:  ENA->D5 IN1->D8 IN2->D9 (kênh L) | ENB->D6 IN3->D10 IN4->D11 (kênh R)
 *  Encoder kênh L A->D3 B->D7 | Encoder kênh R A->D2 B->D4 | VCC 5V, GND chung
 *  Lưu ý: trên xe thực tế kênh L = bánh PHẢI, kênh R = bánh TRÁI
 *         (đã xử lý bằng swap_lr:=true trong base_driver.py).
 */

// ================= CHÂN =================
const uint8_t ENA = 5, IN1 = 8,  IN2 = 9;
const uint8_t ENB = 6, IN3 = 10, IN4 = 11;
const uint8_t ENC_L_A = 3, ENC_L_B = 7;
const uint8_t ENC_R_A = 2, ENC_R_B = 4;

// ================= ENCODER =================
const float  COUNTS_PER_REV = 2024.0;   // đo thực tế (L=2021, R=2028)
const int8_t DIR_L = 1, DIR_R = 1;     // robot 2 (24/11): chạy V,30,30 -> R báo âm -> DIR_R = 1
const int8_t MOT_L = -1, MOT_R = 1;    // robot 2: motor kênh L ngược (đổi dây OUT1/OUT2 thì đặt 1)

// ================= ĐIỀU KHIỂN =================
float Kp = 2.0, Ki = 12.0, Kd = 0.0;
float Kpos = 0.4;                       // PWM cộng thêm cho mỗi xung bị hụt (0 = tắt)
const float POS_ERR_MAX = 250.0;        // giới hạn sai lệch vị trí (xung), ~1/8 vòng
const unsigned long CTRL_MS = 50;       // 20 Hz
const float ALPHA = 0.5;                // lọc RPM
const float RPM_MAX = 80.0;             // giới hạn theo bánh yếu
const float RAMP_RPM_S = 80.0;          // 0 -> 40rpm trong 0.5 s
const unsigned long CMD_TIMEOUT_MS = 500;

// Feedforward: PWM = OFF + SLOPE*|rpm|
float ffOffL = 2.0,  ffSlopeL = 2.2;
float ffOffR = 2.0,  ffSlopeR = 2.3;   // robot 2 (24/11): 35 (so cua robot 1) lam kenh R (banh trai) vot truoc ~50 xung luc khoi dong -> xe lech phai

// Bảo vệ kẹt motor
const int   STALL_PWM = 230;
const float STALL_RPM = 3.0;
const unsigned long STALL_MS = 800;

// ================= BIẾN =================
volatile long countL = 0, countR = 0;
long  prevL = 0, prevR = 0;
float rpmL = 0, rpmR = 0;
float tgtL = 0, tgtR = 0;               // mục tiêu từ Jetson
float rampL = 0, rampR = 0;             // mục tiêu sau ramp
float iL = 0, iR = 0, eLprev = 0, eRprev = 0;
float posErrL = 0, posErrR = 0;         // xung "lẽ ra phải đi" - xung thực tế
int   pwmL = 0, pwmR = 0;
unsigned long stallL = 0, stallR = 0;
// Phát hiện QUAY NGƯỢC CHIỀU (đấu ngược dây motor / encoder)
const float REV_RPM = 8.0;
const unsigned long REV_MS = 400;
unsigned long revL = 0, revR = 0;
float prevAbsL = 0, prevAbsR = 0;

// Phanh ngắn khi chuyển từ chạy -> dừng, sau đó thả trôi
const unsigned long BRAKE_MS = 600;
unsigned long brakeUntilL = 0, brakeUntilR = 0;
bool runL = false, runR = false;
unsigned long lastCtrl = 0, lastCmd = 0;
bool  timedOut = true;

char  rxBuf[48];
uint8_t rxLen = 0;

// ================= NGẮT ENCODER =================
void isrLeft() {                         // kênh L: A=D3, B=D7
  uint8_t p = PIND;
  bool a = p & _BV(3), b = p & _BV(7);
  countL += (a == b) ? DIR_L : -DIR_L;
}
void isrRight() {                        // kênh R: A=D2, B=D4
  uint8_t p = PIND;
  bool a = p & _BV(2), b = p & _BV(4);
  countR += (a == b) ? DIR_R : -DIR_R;
}

// ================= MOTOR =================
void setMotor(uint8_t en, uint8_t inA, uint8_t inB, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW);  analogWrite(en, pwm);  }
  else if (pwm < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); analogWrite(en, -pwm); }
  else              { analogWrite(en, 0); digitalWrite(inA, LOW); digitalWrite(inB, LOW); }
}
// Ramp bất đối xứng: TĂNG tốc mềm, GIẢM tốc / ĐỔI CHIỀU tức thì
float rampTo(float cur, float tgt, float step) {
  if (tgt * cur < 0) cur = 0;
  if (fabs(tgt) <= fabs(cur)) return tgt;
  return cur + constrain(tgt - cur, -step, step);
}

void brakeMotor(uint8_t en, uint8_t inA, uint8_t inB) {
  digitalWrite(inA, HIGH); digitalWrite(inB, HIGH); analogWrite(en, 255);
}

float ffPWM(float t, float off, float slope) {
  if (t == 0) return 0;
  float m = off + slope * fabs(t);
  return (t > 0) ? m : -m;
}

int pidStep(float target, float meas, float &integ, float &ePrev, float dt, float ff) {
  if (target == 0) { integ = 0; ePrev = 0; return 0; }
  float e = target - meas;
  float d = (e - ePrev) / dt;
  ePrev = e;
  float uNoI = ff + Kp * e + Kd * d;
  float newI = integ + Ki * e * dt;
  float u = uNoI + newI;
  if ((u < 255 && u > -255) || (u >= 255 && e < 0) || (u <= -255 && e > 0)) integ = newI;
  return (int)constrain(uNoI + integ, -255, 255);
}

// Cập nhật sai lệch vị trí: + số xung lẽ ra phải đi trong chu kỳ vừa qua - số xung thực tế
float updatePosErr(float err, float rampPrev, long dCount, float dt) {
  if (rampPrev == 0) return 0;
  err += rampPrev / 60.0 * COUNTS_PER_REV * dt - dCount;
  return constrain(err, -POS_ERR_MAX, POS_ERR_MAX);
}

void stopAll() {
  tgtL = tgtR = 0; rampL = rampR = 0;
  iL = iR = eLprev = eRprev = 0;
  posErrL = posErrR = 0;
  pwmL = pwmR = 0; stallL = stallR = 0;
}

// ================= XỬ LÝ LỆNH =================
float field(const char *s, uint8_t n) {
  while (n && *s) { if (*s == ',') n--; s++; }
  return atof(s);
}

void handleLine(char *s) {
  char c = toupper(s[0]);
  if (c == 'V') {
    float l = constrain(field(s, 1), -RPM_MAX, RPM_MAX);
    float r = constrain(field(s, 2), -RPM_MAX, RPM_MAX);
    // Đổi chiều -> reset tích phân và sai lệch vị trí bánh đó
    if ((l > 0 && tgtL < 0) || (l < 0 && tgtL > 0)) { iL = 0; eLprev = 0; posErrL = 0; }
    if ((r > 0 && tgtR < 0) || (r < 0 && tgtR > 0)) { iR = 0; eRprev = 0; posErrR = 0; }
    tgtL = l; tgtR = r;
    lastCmd = millis();
    timedOut = false;
  } else if (c == 'S') {
    stopAll();
    timedOut = true;
  } else if (c == 'R') {
    noInterrupts(); countL = countR = 0; interrupts();
    prevL = prevR = 0;
    Serial.println(F("# RESET"));
  } else if (c == 'P') {
    Kp = field(s, 1); Ki = field(s, 2); Kd = field(s, 3);
    iL = iR = 0;
    Serial.print(F("# PID ")); Serial.print(Kp); Serial.print(' ');
    Serial.print(Ki); Serial.print(' '); Serial.println(Kd);
  } else if (c == 'K') {
    Kpos = field(s, 1);
    posErrL = posErrR = 0;
    Serial.print(F("# KPOS ")); Serial.println(Kpos);
  }
}

void readSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (rxLen > 0) { rxBuf[rxLen] = 0; handleLine(rxBuf); rxLen = 0; }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = ch;
    } else {
      rxLen = 0;
    }
  }
}

// ================= SETUP / LOOP =================
void setup() {
  Serial.begin(115200);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);
  setMotor(ENA, IN1, IN2, 0);
  setMotor(ENB, IN3, IN4, 0);
  Serial.println(F("# READY robot_ros_base (pos-comp)"));
  lastCtrl = millis();
}

void loop() {
  readSerial();

  unsigned long now = millis();

  // Watchdog: mất lệnh từ Jetson -> dừng
  if (!timedOut && now - lastCmd > CMD_TIMEOUT_MS) {
    stopAll();
    timedOut = true;
    Serial.println(F("# TIMEOUT"));
  }

  if (now - lastCtrl < CTRL_MS) return;
  float dt = (now - lastCtrl) / 1000.0;
  lastCtrl = now;

  // Đo RPM
  noInterrupts(); long l = countL, r = countR; interrupts();
  long dCL = l - prevL, dCR = r - prevR;
  float rawL = dCL / COUNTS_PER_REV / dt * 60.0;
  float rawR = dCR / COUNTS_PER_REV / dt * 60.0;
  prevL = l; prevR = r;
  rpmL = ALPHA * rawL + (1 - ALPHA) * rpmL;
  rpmR = ALPHA * rawR + (1 - ALPHA) * rpmR;

  // Sai lệch vị trí (dùng mục tiêu của chu kỳ VỪA QUA, trước khi ramp cập nhật)
  posErrL = updatePosErr(posErrL, rampL, dCL, dt);
  posErrR = updatePosErr(posErrR, rampR, dCR, dt);

  // Ramp
  float st = RAMP_RPM_S * dt;
  rampL = rampTo(rampL, tgtL, st);
  rampR = rampTo(rampR, tgtR, st);

  // PID vận tốc + feedforward + bù vị trí
  pwmL = pidStep(rampL, rpmL, iL, eLprev, dt, ffPWM(rampL, ffOffL, ffSlopeL) + Kpos * posErrL);
  pwmR = pidStep(rampR, rpmR, iR, eRprev, dt, ffPWM(rampR, ffOffR, ffSlopeR) + Kpos * posErrR);

  // Phát hiện quay ngược chiều
  revL = (rampL * rpmL < 0 && fabs(rpmL) > REV_RPM && fabs(rpmL) >= prevAbsL - 0.5) ? revL + CTRL_MS : 0;
  prevAbsL = fabs(rpmL);
  revR = (rampR * rpmR < 0 && fabs(rpmR) > REV_RPM && fabs(rpmR) >= prevAbsR - 0.5) ? revR + CTRL_MS : 0;
  prevAbsR = fabs(rpmR);
  if (revL >= REV_MS || revR >= REV_MS) {
    Serial.println(revL >= REV_MS ? F("# REVERSED L") : F("# REVERSED R"));
    stopAll(); revL = revR = 0;
    timedOut = true;
  }

  // Bảo vệ kẹt
  stallL = (abs(pwmL) >= STALL_PWM && fabs(rpmL) < STALL_RPM) ? stallL + CTRL_MS : 0;
  stallR = (abs(pwmR) >= STALL_PWM && fabs(rpmR) < STALL_RPM) ? stallR + CTRL_MS : 0;
  if (stallL >= STALL_MS || stallR >= STALL_MS) {
    Serial.println(stallL >= STALL_MS ? F("# STALL L") : F("# STALL R"));
    stopAll();
    timedOut = true;
  }

  // Xuất ra motor: chạy -> PWM | vừa dừng -> phanh BRAKE_MS | sau đó -> thả trôi
  unsigned long tnow = millis();
  if (pwmL != 0) runL = true; else if (runL) { runL = false; brakeUntilL = tnow + BRAKE_MS; }
  if (pwmR != 0) runR = true; else if (runR) { runR = false; brakeUntilR = tnow + BRAKE_MS; }
  if (pwmL == 0 && tnow < brakeUntilL && fabs(rawL) > 1.0) brakeMotor(ENA, IN1, IN2); else setMotor(ENA, IN1, IN2, MOT_L * pwmL);
  if (pwmR == 0 && tnow < brakeUntilR && fabs(rawR) > 1.0) brakeMotor(ENB, IN3, IN4); else setMotor(ENB, IN3, IN4, MOT_R * pwmR);

  // Gửi trạng thái cho Jetson
  Serial.print(F("E,"));
  Serial.print(l);          Serial.print(',');
  Serial.print(r);          Serial.print(',');
  Serial.print(rpmL, 2);    Serial.print(',');
  Serial.print(rpmR, 2);    Serial.print(',');
  Serial.print(pwmL);       Serial.print(',');
  Serial.print(pwmR);       Serial.print(',');
  Serial.print(posErrL, 0); Serial.print(',');
  Serial.println(posErrR, 0);
}
