// ====== McQueen: kinematika – naredbe iz Serial Monitora ======
// j  [brzina %] [m]   jednoliko gibanje na zadani PUT
// k  [brzina %] [m]   kružno gibanje na zadani PUT (po kružnici)
// ub [max %]    [s]   ubrzano: kroz zadano VRIJEME od 0 do max
// us [poč. %]   [s]   usporeno: kroz zadano VRIJEME od početne do 0
// str 0 | str 1       strana kružnog gibanja
// test [%]            kratka vožnja na sirovom PWM-u (za traženje P_MIN)
// kal                 kalibracija brzine;  zatim:  v [izmjereni metri]
// s                   hitni stop
// Serial Monitor: 115200 baud, "Newline"

// ----- PINOVI (TB6612FNG) -----
const int PWM_PIN = 25;   // PWMA + PWMB
const int IN1 = 26;       // AIN1 + BIN1
const int IN2 = 27;       // AIN2 + BIN2
const int SERVO_PIN = 13;

// ----- MOTORI -----
const float BAT_V   = 11.3;            // napon baterije
const float MOTOR_V = 6.0;             // nazivni napon motora
const int   MAX_PWM = (int)(255.0 * MOTOR_V / BAT_V) > 255 ? 255 : (int)(255.0 * MOTOR_V / BAT_V);
const int   MOTOR_SMJER = -1;          // -1 = obrnuti smjer

// ----- KALIBRACIJA (izmjeri!) -----
float V_MAX = 0.80;                    // m/s pri 100 %  -> naredba kal
int   P_MIN = 35;                      // % ispod kojeg auto ne krene -> naredba test
const float RADIJUS_KRUGA = 0.26;      // m, polumjer kruga (izmjeri)

// ----- UPRAVLJANJE -----
const int SERVO_CENTER = 90;           // kotači ravno
const int KRUZNI_KUT   = 28;           // otklon za kružno gibanje (max 30!)
int kruzno_str = 0;                    // 0 / 1 – strana kružnog gibanjak 

const unsigned long START_MS = 500;    // kratko pokretanje (štiti motore)
const unsigned long STOP_MS  = 400;    // kratko zaustavljanje

// ----- PWM (radi na jezgri 2.x i 3.x) -----
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  void pwmInit(int pin, int f, int b, int ch) { ledcAttach(pin, f, b); }
  void pwmOut(int pin, int ch, uint32_t d)    { ledcWrite(pin, d); }
#else
  void pwmInit(int pin, int f, int b, int ch) { ledcSetup(ch, f, b); ledcAttachPin(pin, ch); }
  void pwmOut(int pin, int ch, uint32_t d)    { ledcWrite(ch, d); }
#endif

// ----- SERVO -----
void servoAngle(int deg) {
  deg = constrain(deg, SERVO_CENTER - 30, SERVO_CENTER + 30);
  int us = map(deg, 0, 180, 500, 2400);
  pwmOut(SERVO_PIN, 2, (uint32_t)us * 65536UL / 20000UL);
}

// ----- MOTORI: sirovi postotak (0–100 % od MAX_PWM) -----
void setPct(float pct) {
  pct = constrain(pct, -100.0f, 100.0f) * MOTOR_SMJER;
  int pwm = (int)(fabs(pct) * MAX_PWM / 100.0);
  if (pct > 0)      { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
  else if (pct < 0) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
  else              { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW); }
  pwmOut(PWM_PIN, 0, pwm);
}

// ----- BRZINA U m/s -----
float curV = 0;          // trenutna brzina (m/s, s predznakom)
float prijedeno = 0;     // procijenjeni put (m)

float pctToMs(float pct) { return constrain(pct, -100.0f, 100.0f) / 100.0f * V_MAX; }

void setV(float v) {     // m/s -> PWM, uz mrtvu zonu motora (P_MIN)
  curV = v;
  if (fabs(v) < 0.001) { setPct(0); return; }
  float omjer = fabs(v) / V_MAX;
  if (omjer > 1) omjer = 1;
  float p = P_MIN + (100 - P_MIN) * omjer;
  setPct(v > 0 ? p : -p);
}

// ----- HITNI STOP -----
bool prekid = false;
bool provjeriStop() {
  if (Serial.available()) {
    String l = Serial.readStringUntil('\n'); l.trim();
    if (l == "s" || l == "stop") prekid = true;
  }
  return prekid;
}

// linearna promjena brzine a -> b (m/s) kroz ms, uz zbrajanje puta
bool rampV(float a, float b, unsigned long ms) {
  unsigned long t0 = millis(), last = t0;
  while (true) {
    unsigned long now = millis();
    prijedeno += fabs(curV) * (now - last) / 1000.0; last = now;
    unsigned long e = now - t0;
    if (e >= ms) { setV(b); return true; }
    setV(a + (b - a) * e / (float)ms);
    if (provjeriStop()) return false;
    delay(10);
  }
}

// vozi stalnom brzinom dok procijenjeni put ne dosegne cilj
bool voziDo(float v, float cilj) {
  setV(v);
  unsigned long last = millis();
  while (prijedeno < cilj) {
    unsigned long now = millis();
    prijedeno += fabs(v) * (now - last) / 1000.0; last = now;
    if (provjeriStop()) return false;
    delay(10);
  }
  return true;
}

void zaustavi() {
  rampV(curV, 0, STOP_MS);
  setV(0);
  servoAngle(SERVO_CENTER);
  Serial.printf("  -> procijenjeni put: %.2f m%s\n", prijedeno, prekid ? "  (PREKINUTO)" : "");
  prekid = false;
}

// ----- GIBANJA -----

// vozi stalnom brzinom zadano vrijeme, uz zbrajanje puta
bool drzi(float v, unsigned long ms) {
  setV(v);
  unsigned long t0 = millis(), last = t0;
  while (millis() - t0 < ms) {
    unsigned long now = millis();
    prijedeno += fabs(v) * (now - last) / 1000.0; last = now;
    if (provjeriStop()) return false;
    delay(10);
  }
  return true;
}

// j [brzina %] [s]
void jednoliko(float pct, float t) {
  float v = pctToMs(pct);
  Serial.printf("JEDNOLIKO: %.0f %% (%.2f m/s) kroz %.1f s\n", pct, fabs(v), t);
  if (!rampV(0, v, START_MS)) { zaustavi(); return; }
  prijedeno = 0;                               // mjeri se samo jednoliki dio
  bool ok = drzi(v, (unsigned long)(t * 1000));
  if (ok) Serial.printf("  -> put: %.2f m (teorija v*t = %.2f m)\n", prijedeno, fabs(v) * t);
  zaustavi();
}

// k [brzina %] [s]
void kruzno(float pct, float t) {
  float v = pctToMs(pct);
  int kut = (kruzno_str == 0) ? SERVO_CENTER - KRUZNI_KUT : SERVO_CENTER + KRUZNI_KUT;
  float T = 2 * PI * RADIJUS_KRUGA / fabs(v);  // period jednog kruga
  Serial.printf("KRUZNO: %.0f %% (%.2f m/s) kroz %.1f s, strana %d, period T = %.2f s\n",
                pct, fabs(v), t, kruzno_str, T);
  servoAngle(kut);
  delay(400);
  if (!rampV(0, v, START_MS)) { zaustavi(); return; }
  prijedeno = 0;
  bool ok = drzi(v, (unsigned long)(t * 1000));
  if (ok) Serial.printf("  -> put: %.2f m = %.2f kruga\n", prijedeno, prijedeno / (2 * PI * RADIJUS_KRUGA));
  zaustavi();
}

// ub [max %] [s]: kroz t sekundi jednoliko od 0 do max
void ubrzano(float pct, float t) {
  float v = pctToMs(pct);
  Serial.printf("UBRZANO: 0 -> %.0f %% (%.2f m/s) kroz %.1f s, a = %.3f m/s2\n",
                pct, fabs(v), t, fabs(v) / t);
  prijedeno = 0;
  bool ok = rampV(0, v, (unsigned long)(t * 1000));
  if (ok) Serial.printf("  -> put ubrzavanja: %.2f m (teorija a*t*t/2 = %.2f m)\n", prijedeno, fabs(v) * t / 2);
  zaustavi();
}

// us [početna %] [s]: kratko krene, pa kroz t sekundi jednoliko od početne do 0
void usporeno(float pct, float t) {
  float v = pctToMs(pct);
  Serial.printf("USPORENO: %.0f %% (%.2f m/s) -> 0 kroz %.1f s, a = -%.3f m/s2\n",
                pct, fabs(v), t, fabs(v) / t);
  if (!rampV(0, v, START_MS)) { zaustavi(); return; }
  prijedeno = 0;                               // mjeri se samo dio usporavanja
  bool ok = rampV(v, 0, (unsigned long)(t * 1000));
  setV(0); servoAngle(SERVO_CENTER);
  if (ok) Serial.printf("  -> put usporavanja: %.2f m (teorija v0*t/2 = %.2f m)\n", prijedeno, fabs(v) * t / 2);
  else    Serial.println("  -> PREKINUTO");
  prekid = false;
}



// ----- KALIBRACIJA -----
void kalibracija() {
  Serial.println("KAL: oznaci pocetni polozaj. Za 3 s auto vozi ~3 s na 100 %.");
  delay(3000);
  for (int p = 0; p <= 100; p += 2) { setPct(p); delay(START_MS / 50); }
  unsigned long t0 = millis();
  while (millis() - t0 < 2500) { if (provjeriStop()) break; delay(10); }
  for (int p = 100; p >= 0; p -= 4) { setPct(p); delay(STOP_MS / 25); }
  setPct(0);
  prekid = false;
  Serial.println("Izmjeri prijedeni put i upisi:  v [metri]   (npr. v 2.15)");
}

void testPmin(float p) {
  Serial.printf("TEST: sirovi PWM %.0f %% kroz 1.5 s\n", p);
  setPct(p); delay(1500); setPct(0);
  Serial.println("Ako se auto pomaknuo, P_MIN je oko ove vrijednosti ili nize.");
}

void pomoc() {
  Serial.println("\nNaredbe (brzina 0-100 %):");
  Serial.println("  j [brzina] [m]      jednoliko, zadani put");
  Serial.println("  k [brzina] [m]      kruzno, zadani put");
  Serial.println("  ub [max] [s]        ubrzano, zadano vrijeme");
  Serial.println("  us [pocetna] [s]    usporeno, zadano vrijeme");
  Serial.println("  str 0|1   test [%]   kal   v [m]   s");
  Serial.printf("V_MAX = %.2f m/s, P_MIN = %d %%, 1 krug = %.2f m, kruzno_str = %d\n\n",
                V_MAX, P_MIN, 2 * PI * RADIJUS_KRUGA, kruzno_str);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pwmInit(PWM_PIN, 20000, 8, 0);
  pwmInit(SERVO_PIN, 50, 16, 2);
  setPct(0);
  servoAngle(SERVO_CENTER);
  delay(500);
  pomoc();
}

void loop() {
  if (!Serial.available()) return;
  String l = Serial.readStringUntil('\n'); l.trim();
  if (l.length() == 0) return;

  char cmd[8] = {0}; float a = 0, b = 0;
  int n = sscanf(l.c_str(), "%7s %f %f", cmd, &a, &b);
  String c = String(cmd);

  if      (c == "kal")              kalibracija();
  else if (c == "v" && n >= 2)      { V_MAX = a / 2.95; Serial.printf("V_MAX = %.2f m/s (upisi u kod da ostane)\n", V_MAX); }
  else if (c == "test" && n >= 2)   testPmin(a);
  else if (c == "str" && n >= 2)    { kruzno_str = (a != 0) ? 1 : 0; Serial.printf("kruzno_str = %d\n", kruzno_str); }
  else if (c == "s")                { setV(0); servoAngle(SERVO_CENTER); }
  else if (n < 3 || b <= 0 || a == 0) { Serial.println("Treba: naredba brzina broj  (npr. j 60 1.5  ili  ub 60 10)"); pomoc(); }
  else if (c == "j")  jednoliko(constrain(a, -100.0f, 100.0f), b);
  else if (c == "k")  kruzno(constrain(a, -100.0f, 100.0f), b);
  else if (c == "ub") ubrzano(constrain(a, 1.0f, 100.0f), b);
  else if (c == "us") usporeno(constrain(a, 1.0f, 100.0f), b);
  else pomoc();
}