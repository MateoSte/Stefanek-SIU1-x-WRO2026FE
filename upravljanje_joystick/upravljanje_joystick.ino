// ====== McQueen – upravljanje joystickom (White Shark CENTURION / PS4) ======
// Paket pločica: esp32_bluepad32  ->  ESP32 Wrover Module
//
// RUČNA VOŽNJA
//   R2               = naprijed (jače pritisneš = brže)
//   L2               = nazad
//   lijeva gljivica  = skretanje (lijevo/desno)
//
// AUTOMATSKA GIBANJA (za mjerenja u Trackeru)
//   strelica DESNO   = jednoliko
//   strelica GORE    = ubrzano
//   strelica DOLJE   = usporeno
//   strelica LIJEVO  = kružno (stalni kut kotača)
//   R1 / L1          = sljedeći / prethodni slučaj (1–5)
//   KRUG (O) ili R2/L2 = prekid automatskog gibanja
//
// Ako se kontroler odspoji, auto se odmah zaustavi.

#include <Bluepad32.h>

// ----- PINOVI (TB6612FNG) -----
const int PWM_PIN = 25;      // PWMA + PWMB
const int IN1 = 26;          // AIN1 + BIN1
const int IN2 = 27;          // AIN2 + BIN2
const int SERVO_PIN = 13;

// ----- MOTORI -----
const float BAT_V   = 11.3;            // napon baterije
const float MOTOR_V = 6.0;             // nazivni napon motora
const int   MAX_PWM = (int)(255.0 * MOTOR_V / BAT_V) > 255 ? 255 : (int)(255.0 * MOTOR_V / BAT_V);
const int   MOTOR_SMJER = -1;          // -1 = obrnuti smjer
const int   P_MIN = 35;                // % ispod kojeg auto ne krene (izmjereno naredbom test)
const float RUCNO_BRZINA_PO_S = 150;   // koliko se % brzine smije promijeniti u 1 s (ručna vožnja)

// ----- UPRAVLJANJE -----
const int SERVO_CENTER = 90;           // kotači ravno
const int SERVO_RANGE  = 30;           // NIKAD više od 30 (mrtva točka poluge)
const int KRUZNI_KUT   = 30;           // kut za kružno gibanje
int kruzno_str = 0;                    // 0 / 1 – strana kružnog gibanja
const int GLJIVICA_MRTVO = 40;         // mrtva zona gljivice (od 512)

// ----- SLUČAJEVI ZA MJERENJA (po 5 za svaku vrstu gibanja) -----
//                          slučaj:   1    2    3    4    5
const float J_BRZINA[5]   = {  30,  45,  60,  75,  90 };   // % ; jednoliko
const float J_VRIJEME[5]  = {   3,   3,   3,   3,   3 };   // s
const float UB_MAX[5]     = {  60,  80, 100, 100, 100 };   // % ; ubrzano od 0 do MAX
const float UB_VRIJEME[5] = {   3,   3,   3,   4,   5 };   // s
const float US_POC[5]     = {  60,  80, 100, 100, 100 };   // % ; usporeno od POC do 0
const float US_VRIJEME[5] = {   3,   3,   3,   4,   5 };   // s
const float K_BRZINA[5]   = {  30,  45,  60,  75,  90 };   // % ; kružno
const float K_VRIJEME[5]  = {   5,   5,   5,   5,   5 };   // s
int slucaj = 0;                        // 0..4 (ispisuje se kao 1..5)

const float START_S = 0.5, STOP_S = 0.4;   // kratko pokretanje i zaustavljanje

// ----- PWM (jezgra 2.x i 3.x) -----
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  void pwmInit(int pin, int f, int b, int ch) { ledcAttach(pin, f, b); }
  void pwmOut(int pin, int ch, uint32_t d)    { ledcWrite(pin, d); }
#else
  void pwmInit(int pin, int f, int b, int ch) { ledcSetup(ch, f, b); ledcAttachPin(pin, ch); }
  void pwmOut(int pin, int ch, uint32_t d)    { ledcWrite(ch, d); }
#endif

void servoAngle(int deg) {
  deg = constrain(deg, SERVO_CENTER - SERVO_RANGE, SERVO_CENTER + SERVO_RANGE);
  int us = map(deg, 0, 180, 500, 2400);
  pwmOut(SERVO_PIN, 2, (uint32_t)us * 65536UL / 20000UL);
}

// brzina u % (−100..100), linearna u stvarnoj brzini (uzima u obzir P_MIN)
float trenutno = 0;
void setBrzina(float pct) {
  pct = constrain(pct, -100.0f, 100.0f);
  trenutno = pct;
  float p = 0;
  if (fabs(pct) > 0.5) p = P_MIN + (100 - P_MIN) * fabs(pct) / 100.0;
  if (pct < 0) p = -p;
  p *= MOTOR_SMJER;
  int pwm = (int)(fabs(p) * MAX_PWM / 100.0);
  if (p > 0)      { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
  else if (p < 0) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
  else            { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW); }
  pwmOut(PWM_PIN, 0, pwm);
}

// ----- AUTOMATSKO GIBANJE: niz dijelova (od %, do %, trajanje s) -----
struct Dio { float od, doo, t; };
Dio program[3];
int brojDijelova = 0, dio = 0;
bool autoAktivno = false;
unsigned long dioStart = 0;
const char* imeGibanja = "";

void pokreni(const char* ime, int kut) {
  imeGibanja = ime;
  servoAngle(kut);
  dio = 0; dioStart = millis() + 300;      // 0.3 s da se kotači postave
  autoAktivno = true;
  Serial.printf(">> %s, slucaj %d\n", ime, slucaj + 1);
}

void jednoliko() {
  float v = J_BRZINA[slucaj], t = J_VRIJEME[slucaj];
  program[0] = {0, v, START_S}; program[1] = {v, v, t}; program[2] = {v, 0, STOP_S};
  brojDijelova = 3;
  Serial.printf("   %.0f %% kroz %.1f s (mjeri se srednji dio)\n", v, t);
  pokreni("JEDNOLIKO", SERVO_CENTER);
}
void ubrzano() {
  float v = UB_MAX[slucaj], t = UB_VRIJEME[slucaj];
  program[0] = {0, v, t}; program[1] = {v, 0, STOP_S};
  brojDijelova = 2;
  Serial.printf("   0 -> %.0f %% kroz %.1f s\n", v, t);
  pokreni("UBRZANO", SERVO_CENTER);
}
void usporeno() {
  float v = US_POC[slucaj], t = US_VRIJEME[slucaj];
  program[0] = {0, v, START_S}; program[1] = {v, 0, t};
  brojDijelova = 2;
  Serial.printf("   %.0f %% -> 0 kroz %.1f s\n", v, t);
  pokreni("USPORENO", SERVO_CENTER);
}
void kruzno() {
  float v = K_BRZINA[slucaj], t = K_VRIJEME[slucaj];
  program[0] = {0, v, START_S}; program[1] = {v, v, t}; program[2] = {v, 0, STOP_S};
  brojDijelova = 3;
  Serial.printf("   %.0f %% kroz %.1f s, strana %d\n", v, t, kruzno_str);
  int kut = (kruzno_str == 0) ? SERVO_CENTER - KRUZNI_KUT : SERVO_CENTER + KRUZNI_KUT;
  pokreni("KRUZNO", kut);
}

void zaustaviAuto(const char* razlog) {
  autoAktivno = false;
  setBrzina(0);
  servoAngle(SERVO_CENTER);
  Serial.printf("<< kraj (%s)\n", razlog);
}

// jedan korak automatskog gibanja (poziva se iz loop)
void korakAuto() {
  long e = (long)(millis() - dioStart);
  if (e < 0) return;                       // još čekamo da se kotači postave
  Dio &d = program[dio];
  float t = e / 1000.0;
  if (t >= d.t) {
    setBrzina(d.doo);
    dio++; dioStart = millis();
    if (dio >= brojDijelova) zaustaviAuto("gotovo");
    return;
  }
  setBrzina(d.od + (d.doo - d.od) * t / d.t);
}

// ----- KONTROLER -----
ControllerPtr kontroler = nullptr;

void onConnectedController(ControllerPtr ctl) {
  if (kontroler == nullptr) {
    kontroler = ctl;
    Serial.printf("Kontroler spojen: %s\n", ctl->getModelName().c_str());
    ctl->setColorLED(0, 255, 0);
  } else {
    Serial.println("Vec je spojen jedan kontroler – drugi se ignorira.");
  }
}

void onDisconnectedController(ControllerPtr ctl) {
  if (ctl == kontroler) {
    kontroler = nullptr;
    autoAktivno = false;
    setBrzina(0);
    servoAngle(SERVO_CENTER);
    Serial.println("!! Kontroler odspojen – STOP");
  }
}

uint8_t staraStrelica = 0;
uint16_t stariGumbi = 0;
unsigned long zadnjeVrijeme = 0;

void obradiKontroler() {
  ControllerPtr c = kontroler;
  if (!c || !c->isConnected() || !c->hasData()) return;

  uint8_t strelica = c->dpad();
  uint16_t gumbi = c->buttons();
  uint8_t novaStrelica = strelica & ~staraStrelica;
  uint16_t noviGumbi = gumbi & ~stariGumbi;
  staraStrelica = strelica; stariGumbi = gumbi;

  int r2 = c->throttle();                  // 0..1023
  int l2 = c->brake();                     // 0..1023

  // --- automatski način ---
  if (autoAktivno) {
    if ((noviGumbi & BUTTON_B) || r2 > 200 || l2 > 200) zaustaviAuto("prekinuto");
    return;
  }

  // --- izbor slučaja ---
  if (noviGumbi & BUTTON_SHOULDER_R) { slucaj = (slucaj + 1) % 5; Serial.printf("Slucaj %d\n", slucaj + 1); }
  if (noviGumbi & BUTTON_SHOULDER_L) { slucaj = (slucaj + 4) % 5; Serial.printf("Slucaj %d\n", slucaj + 1); }

  // --- pokretanje gibanja (samo dok auto stoji) ---
  if (fabs(trenutno) < 1) {
    if (novaStrelica & DPAD_RIGHT) { jednoliko(); return; }
    if (novaStrelica & DPAD_UP)    { ubrzano();   return; }
    if (novaStrelica & DPAD_DOWN)  { usporeno();  return; }
    if (novaStrelica & DPAD_LEFT)  { kruzno();    return; }
  }

  // --- ručna vožnja ---
  float cilj = (r2 - l2) * 100.0 / 1023.0;
  if (fabs(cilj) < 5) cilj = 0;
  unsigned long sad = millis();
  float dt = (sad - zadnjeVrijeme) / 1000.0; zadnjeVrijeme = sad;
  if (dt > 0.1) dt = 0.1;
  float maxPromjena = RUCNO_BRZINA_PO_S * dt;
  float nova = trenutno + constrain(cilj - trenutno, -maxPromjena, maxPromjena);
  setBrzina(nova);

  int x = c->axisX();                      // −511..512
  int kut = SERVO_CENTER;
  if (abs(x) > GLJIVICA_MRTVO) kut = SERVO_CENTER - map(x, -512, 512, -SERVO_RANGE, SERVO_RANGE);
  servoAngle(kut);
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pwmInit(PWM_PIN, 20000, 8, 0);
  pwmInit(SERVO_PIN, 50, 16, 2);
  setBrzina(0);
  servoAngle(SERVO_CENTER);

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);
  // BP32.forgetBluetoothKeys();   // otkomentiraj ako se kontroler ne želi ponovno spojiti
  Serial.println("Cekam kontroler: drzi SHARE + PS dok svjetlo ne pocne brzo treptati.");
  zadnjeVrijeme = millis();
}

void loop() {
  BP32.update();
  if (autoAktivno) korakAuto();
  obradiKontroler();
  delay(10);
}