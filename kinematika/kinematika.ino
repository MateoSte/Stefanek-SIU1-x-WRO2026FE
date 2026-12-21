// =====================================================================
//  kinematika.ino  -  Controlled C.H.A.O.S. v2
//  Gibanja za projekt SIU1 (Uvod u kinematiku). Mjesto: kinematika/ (u korijenu repozitorija)
//
//  Gibanje se bira brojem pritisaka tipke START:
//    1x  jednoliko pravocrtno
//    2x  jednoliko ubrzano, pa odmah jednoliko usporeno (bez stajanja)
//    3x  kruzno
//    4x  slozeno (ubrzaj - ravno - zavoj 90 - ravno - uspori)
//  NEMA posebnog pritiska za start: vec prvi pritisak se broji.
//  Nakon zadnjeg pritiska robot ceka 3 s, prednjim kotacima "mahne" onoliko puta
//  koje je gibanje odabrano, kalibrira ziroskop (1 s; makni ruku, robot miruje)
//  i krece. Tijekom voznje pritisak tipke = STOP. Nakon voznje opet ceka pritiske.
//  Za 5 razlicitih slucajeva promijeni postavke ispod i ponovno ucitaj kod.
// =====================================================================

#include <Wire.h>
#include "../includes/includes.ino"

// ---------------- POSTAVKE (0..255 za PWM) ----------------
const int   PWM_MIN       = 50;    // TODO izmjeriti: najmanji PWM pri kojem robot krene
const unsigned long START_DELAY_MS = 3000;   // cekanje nakon zadnjeg pritiska

// 1x jednoliko
const int   J_PWM         = 150;   // stalni PWM
const float J_MM          = 2000;  // put u mm, zatim koci

// 2x ubrzano / usporeno
const int   U_PWM_MAX     = 200;   // najveci PWM
const unsigned long U_RAMP_MS = 2000;  // trajanje ubrzanja i trajanje usporenja

// 3x kruzno
const float K_KUT         = 55;    // kut servoa 55..90 (73 = ravno, manje = lijevo)
const int   K_PWM         = 120;
const unsigned long K_MS  = 10000; // trajanje

// 4x slozeno
const int   N_PWM         = 170;
const unsigned long N_RAMP_MS = 1200;
const float N_STRAIGHT_MM = 500;   // svaka ravnina
const float N_TURN_DEG    = 90;    // zavoj ulijevo

const float KP_HEADING    = 1.0;   // drzanje smjera, kao u natjecateljskom kodu
const unsigned long MAX_RUN_MS = 20000;   // sigurnost
const int   MOTOR_DUTY_MAX = 1023; // drive.begin(): 20 kHz, 10 bita
const int   TOWER_FWD_DEG = 135;

// ---------------- ENKODER (filtrirani, kao obstacle_run_v2) ----------------
volatile long encFilt = 0;
void IRAM_ATTR encFilteredISR() {
  delayMicroseconds(3);
  if (!digitalRead(ENC_A)) return;                       // smetnja od PWM-a
  int b = digitalRead(ENC_B) + digitalRead(ENC_B) + digitalRead(ENC_B);
  encFilt += (b >= 2) ? 1 : -1;
}
long  encStart = 0;
float runMm() { return labs(encFilt - encStart) * WHEEL_CIRCUMFERENCE_MM / ENC_PULSES_PER_WHEEL_REV; }

// ---------------- MOTOR, SERVO, TORANJ ----------------
void motor(int speed) {               // 0..255, naprijed
  speed = constrain(speed, 0, 255);
  digitalWrite(STBY, HIGH);
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
  ledcWrite(PWMA, speed * MOTOR_DUTY_MAX / 255);
}
void brake()    { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); ledcWrite(PWMA, MOTOR_DUTY_MAX); }
void motorOff() { ledcWrite(PWMA, 0); digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); digitalWrite(STBY, LOW); }
void steerTo(float deg) { steer.angle(constrain(deg, (float)STEER_LEFT, (float)STEER_RIGHT)); }
void towerWriteDeg(int deg) {
  long us = TOWER_MIN_US + (long)deg * (TOWER_MAX_US - TOWER_MIN_US) / TOWER_MAX_DEG;
  ledcWrite(TOWER_PIN, us * ((1L << SERVO_PWM_BITS) - 1) / 20000L);
}

// ---------------- ZIROSKOP (kao obstacle_run_v2) ----------------
float gyroBias = 0, yawDeg = 0;       // + = okret ulijevo
unsigned long lastYawUs = 0;
int16_t gyroZraw() {
  Wire.beginTransmission(ADDR_MPU);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((uint8_t)ADDR_MPU, (uint8_t)2) != 2) return (int16_t)gyroBias;
  uint8_t hi = Wire.read(), lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}
void mpuWrite(uint8_t reg, uint8_t val) { Wire.beginTransmission(ADDR_MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission(); }
void gyroCalibrate() {
  long sum = 0;
  for (int i = 0; i < 500; i++) { sum += gyroZraw(); delay(2); }
  gyroBias = sum / 500.0;
}
void updateYaw() {
  unsigned long now = micros();
  yawDeg += (gyroZraw() - gyroBias) / 65.5 * (now - lastYawUs) * 1e-6;
  lastYawUs = now;
}

// ---------------- TIPKA ----------------
bool buttonDown() { return digitalRead(START_PIN) == LOW; }

bool buttonPressed() {                // jedan pritisak = pritisni i pusti
  if (!buttonDown()) return false;
  delay(30);
  if (!buttonDown()) return false;    // smetnja
  while (buttonDown()) delay(5);
  delay(30);
  return true;
}

// Ceka prvi pritisak, broji pritiske; kad 3 s nema novog, vraca broj.
int countPresses() {
  int n = 0;
  unsigned long last = 0;
  while (true) {
    if (buttonPressed()) { n++; last = millis(); Serial.printf("pritisak %d\n", n); }
    if (n > 0 && millis() - last >= START_DELAY_MS) return n;
    delay(5);
  }
}

// ---------------- VOZNJA ----------------
unsigned long runT0 = 0;
bool runStopped = false;

void beginRun(float steerDeg) {       // robot miruje: servo, kalibracija, nule
  steerTo(steerDeg);
  delay(300);
  gyroCalibrate();
  encStart = encFilt;
  yawDeg = 0; lastYawUs = micros();
  runStopped = false;
  runT0 = millis();
}

bool keepGoing() {                    // u svakoj petlji voznje
  updateYaw();
  delay(2);
  if (runStopped) return false;
  if (buttonDown())                  { runStopped = true; Serial.println("STOP (tipka)"); }
  if (millis() - runT0 > MAX_RUN_MS) { runStopped = true; Serial.println("STOP (predugo)"); }
  return !runStopped;
}

void holdHeading(float target) { steerTo(STEER_CENTER + KP_HEADING * (yawDeg - target)); }

void endRun() {
  brake(); delay(300); motorOff();
  steerTo(STEER_CENTER);
  Serial.printf("Gotovo: %.0f mm u %.2f s (impulsi enkodera: %ld)\n", runMm(), (millis() - runT0) / 1000.0, encFilt - encStart);
  while (buttonDown()) delay(5);      // ako je STOP bio tipkom, pricekaj da se pusti
  delay(100);
}

// Linearna promjena PWM-a od 'from' do 'to' kroz 'ms', uz drzanje smjera.
void ramp(int from, int to, unsigned long ms, float heading) {
  unsigned long t0 = millis();
  while (keepGoing() && millis() - t0 < ms) {
    motor(from + (long)(to - from) * (long)(millis() - t0) / (long)ms);
    holdHeading(heading);
  }
}

// 1x: jednoliko pravocrtno
void jednoliko() {
  beginRun(STEER_CENTER);
  motor(J_PWM);
  while (keepGoing() && runMm() < J_MM) holdHeading(0);
  endRun();
}

// 2x: jednoliko ubrzano pa odmah jednoliko usporeno, bez stajanja
void ubrzanoUsporeno() {
  beginRun(STEER_CENTER);
  ramp(PWM_MIN, U_PWM_MAX, U_RAMP_MS, 0);   // ubrzanje
  ramp(U_PWM_MAX, PWM_MIN, U_RAMP_MS, 0);   // usporenje
  endRun();
}

// 3x: kruzno
void kruzno() {
  beginRun(K_KUT);
  motor(K_PWM);
  while (keepGoing() && millis() - runT0 < K_MS) { }
  Serial.printf("Zakret: %.0f st. = %.2f kruga\n", yawDeg, yawDeg / 360.0);
  endRun();
}

// 4x: slozeno
void slozeno() {
  beginRun(STEER_CENTER);
  ramp(PWM_MIN, N_PWM, N_RAMP_MS, 0);                      // ubrzanje
  float s0 = runMm();
  while (keepGoing() && runMm() - s0 < N_STRAIGHT_MM) holdHeading(0);           // ravno
  steerTo(STEER_LEFT);
  while (keepGoing() && yawDeg < N_TURN_DEG - 6) { }       // zavoj
  s0 = runMm();
  while (keepGoing() && runMm() - s0 < N_STRAIGHT_MM) holdHeading(N_TURN_DEG);  // ravno
  ramp(N_PWM, PWM_MIN, N_RAMP_MS, N_TURN_DEG);             // usporenje
  endRun();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  drive.begin();                      // pinovi motora, PWM, enkoder (pull-up)
  detachInterrupt(digitalPinToInterrupt(ENC_A));
  attachInterrupt(digitalPinToInterrupt(ENC_A), encFilteredISR, RISING);
  motorOff();
  steer.begin();
  steerTo(STEER_CENTER);
  ledcAttach(TOWER_PIN, SERVO_PWM_FREQ, SERVO_PWM_BITS);
  towerWriteDeg(TOWER_FWD_DEG);       // toranj stoji
  pinMode(START_PIN, INPUT_PULLUP);
  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ);
  mpuWrite(0x6B, 0x00); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x08);
  Serial.println("\n=== kinematika === 1x jednoliko | 2x ubrzano/usporeno | 3x kruzno | 4x slozeno");
  Serial.printf("Pinovi motora: PWMA %d  AIN1 %d  AIN2 %d  STBY %d\n", PWMA, AIN1, AIN2, STBY);
}

// Potvrda odabira: prednji kotaci n puta lijevo-ravno (1x = jednoliko ... 4x = slozeno).
void showMode(int n) {
  for (int i = 0; i < n; i++) {
    steerTo(STEER_LEFT);   delay(250);
    steerTo(STEER_CENTER); delay(250);
  }
}

void loop() {
  int n = countPresses();
  Serial.printf("Odabrano gibanje %d\n", n);
  if (n >= 1 && n <= 4) showMode(n);
  switch (n) {
    case 1: jednoliko(); break;
    case 2: ubrzanoUsporeno(); break;
    case 3: kruzno(); break;
    case 4: slozeno(); break;
    default: Serial.printf("%d pritisaka - nema tog gibanja\n", n); break;
  }
}
