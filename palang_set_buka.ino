/*
  PALANG PARKIR: SET POSISI BUKA (TANPA LIMIT SWITCH)
  Board: STM32 Black Pill, core STM32duino. Upload: ST-Link V2 (SWD).
  Serial Monitor USB-C, 115200, Newline.

  Pin mapping:
    PB6  HALL encoder motor (1 kanal)
    PB8  TRIG HC-SR04                PB9  ECHO HC-SR04
    PB12 IN1 L298N                   PB13 IN2 L298N
    PA8  ENA L298N (PWM)

  CARA PAKAI:
    1. Palang dalam posisi TUTUP saat listrik dinyalakan. Posisi itu dianggap 0 derajat.
    2. Ketik u untuk membuka palang. Motor terus naik sampai kamu hentikan.
    3. Saat palang sudah tegak (90 derajat), ketik 0 untuk berhenti.
    4. Ketik k untuk menyimpan posisi itu sebagai 90 derajat.
    5. Ketik w untuk menyimpan ke flash.
    6. Setelah itu, o dan c menggerakkan palang dengan PID.

  PERINTAH SERIAL:
    ?   bantuan
    s   status
    u   naik (buka) terus sampai ketik 0
    j   turun (tutup) terus sampai ketik 0
    0   berhenti
    k   simpan posisi sekarang sebagai 90 derajat
    z   nol-kan posisi sekarang sebagai 0 derajat
    o   buka otomatis (PID)
    c   tutup otomatis (PID)
    t 45   target manual (derajat, PID)
    p, i, d   Kp, Ki, Kd
    m 80   PWM minimum
    x 200  PWM maksimum
    w   simpan ke flash
    r   reset fault
*/

#include <EEPROM.h>

// ================== PIN ==================
const uint32_t PIN_HALL = PB6;
const uint32_t PIN_TRIG = PB8;
const uint32_t PIN_ECHO = PB9;
const uint32_t PIN_IN1  = PB12;
const uint32_t PIN_IN2  = PB13;
const uint32_t PIN_ENA  = PA8;
const uint32_t PIN_TOMBOL_TUTUP = PB14;  // switch 0, NC: ditekan = HIGH
const uint32_t PIN_TOMBOL_BUKA  = PB15;  // switch 90, NC: ditekan = HIGH
bool tombolTutupLalu = false, tombolBukaLalu = false;

const bool MOTOR_INVERT    = false;     // hasil uji: false
const uint32_t PWM_FREQ    = 20000;     // Hz
const bool TRIG_OPEN_DRAIN = false;     // true kalau ada resistor 10k dari PB8 ke 5V

// ================== PARAMETER ==================
const float SUDUT_BUKA = 90.0;

float Kp = 2.0;
float Ki = 0.0;
float Kd = 0.0;

int PWM_MIN = 70;
int PWM_MAX = 255;
const int PWM_JOG = 200;                 // kecepatan saat u / d (naik atau turun terus)

const float TOLERANSI_DEG   = 1.0;
const float I_MAX           = 100.0;
const float D_ALPHA         = 0.3;
const unsigned long PERIODE_PID_US = 10000UL;   // 100 Hz

const float JARAK_DETEKSI_CM      = 30.0;
const unsigned long TIMEOUT_SONAR_US = 6000UL;
const unsigned long PERIODE_SONAR_MS = 80;
const uint8_t DETEKSI_BERTURUT    = 3;
const unsigned long JEDA_TUTUP_MS = 3000;

const unsigned long TIMEOUT_GERAK_MS = 15000;

long pulsaBuka = 1000;                   // pulsa dari 0 ke 90 derajat, diisi lewat k
bool terkalibrasi = false;

// ================== EEPROM ==================
struct DataSimpan {
  uint16_t magic;
  long pulsaBuka;
  float kp, ki, kd;
  int pwmMin, pwmMax;
};
const uint16_t MAGIC = 0xBA55;

// ================== ENCODER ==================
volatile long posisiPulsa = 0;
volatile int8_t arahMotor = 1;

void isrEncoder() { posisiPulsa += arahMotor; }

long bacaPulsa() {
  noInterrupts();
  long p = posisiPulsa;
  interrupts();
  return p;
}

void tulisPulsa(long v) {
  noInterrupts();
  posisiPulsa = v;
  interrupts();
}

// ================== STATE ==================
float target = 0, posisi = 0, posisiLalu = 0, velF = 0, integ = 0;
int pwmOut = 0;
int8_t jog = 0;                          // +1 naik terus, -1 turun terus, 0 mati
bool settled = true, fault = false, modeAuto = false, logAktif = false;
bool adaKendaraan = false;
unsigned long tMulaiGerak = 0, tPid = 0, tSonar = 0, tLog = 0, tTerakhirLihat = 0;
float posisiAwal = 0, puncak = 0;
unsigned long tTd = 0, tR10 = 0, tR90 = 0, tPuncak = 0;
float jarakCm = -1;
uint8_t hitDeteksi = 0;

// ================== MOTOR ==================
void motorStop() {
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  analogWrite(PIN_ENA, 255);
}

// pwm positif = arah BUKA, negatif = arah TUTUP
void motorRaw(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm == 0) { motorStop(); return; }
  arahMotor = (pwm > 0) ? 1 : -1;
  int p = MOTOR_INVERT ? -pwm : pwm;
  if (p > 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
    analogWrite(PIN_ENA, p);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
    analogWrite(PIN_ENA, -p);
  }
}

float pulsaKeDerajat(long c) { return c * SUDUT_BUKA / (float)pulsaBuka; }

// ================== EEPROM ==================
void simpanEEPROM() {
  DataSimpan s = { MAGIC, pulsaBuka, Kp, Ki, Kd, PWM_MIN, PWM_MAX };
  motorStop();
  Serial.println(F("Menyimpan ke flash, tunggu sebentar..."));
  const uint8_t *b = (const uint8_t *)&s;
  eeprom_buffer_fill();
  for (uint32_t k = 0; k < sizeof(s); k++) eeprom_buffered_write_byte(k, b[k]);
  eeprom_buffer_flush();
  Serial.println(F("Tersimpan."));
}

void muatEEPROM() {
  DataSimpan s;
  EEPROM.get(0, s);
  if (s.magic == MAGIC && s.pulsaBuka > 20) {
    pulsaBuka = s.pulsaBuka;
    Kp = s.kp; Ki = s.ki; Kd = s.kd;
    PWM_MIN = s.pwmMin; PWM_MAX = s.pwmMax;
    terkalibrasi = true;
    Serial.println(F("Data posisi dan parameter PID dimuat dari EEPROM."));
  } else {
    Serial.println(F("Belum ada data posisi. Buka palang lalu ketik k."));
  }
}

// ================== PID ==================
void resetPID() {
  posisi = pulsaKeDerajat(bacaPulsa());
  posisiLalu = posisi;
  velF = 0;
  integ = 0;
  tPid = micros();
}

void setTarget(float t) {
  target = constrain(t, 0, SUDUT_BUKA);
  settled = false;
  integ = 0;
  tMulaiGerak = millis();
  posisiAwal = posisi;
  puncak = posisi;
  tTd = tR10 = tR90 = tPuncak = 0;
  Serial.print(F("Target -> "));
  Serial.print(target, 1);
  Serial.println(F(" deg"));
}

void laporSampai() {
  float step = fabs(target - posisiAwal);
  float overshoot = (target >= posisiAwal) ? (puncak - target) : (target - puncak);
  if (overshoot < 0) overshoot = 0;
  float mp = (step > 0.5) ? overshoot / step * 100.0 : 0;
  Serial.print(F("Sampai | Ts: ")); Serial.print(millis() - tMulaiGerak);
  Serial.print(F(" ms | Td: "));    Serial.print(tTd);
  Serial.print(F(" ms | Tr: "));    Serial.print(tR90 >= tR10 ? tR90 - tR10 : 0);
  Serial.print(F(" ms | Tp: "));    Serial.print(tPuncak);
  Serial.print(F(" ms | Mp: "));    Serial.print(mp, 1);
  Serial.print(F(" % | SSE: "));    Serial.print(target - posisi, 2);
  Serial.println(F(" deg"));
}

void langkahPID(float dt) {
  posisi = pulsaKeDerajat(bacaPulsa());
  float vel = (posisi - posisiLalu) / dt;
  posisiLalu = posisi;
  velF += D_ALPHA * (vel - velF);
  float err = target - posisi;

  if (fault) { motorStop(); pwmOut = 0; return; }

  if (!settled) {
    unsigned long tr = millis() - tMulaiGerak;
    bool naik = target >= posisiAwal;
    if (naik ? posisi > puncak : posisi < puncak) { puncak = posisi; tPuncak = tr; }
    float step = target - posisiAwal;
    if (fabs(step) > 0.5) {
      float f = (posisi - posisiAwal) / step;
      if (tR10 == 0 && f >= 0.1) tR10 = tr;
      if (tTd  == 0 && f >= 0.5) tTd  = tr;
      if (tR90 == 0 && f >= 0.9) tR90 = tr;
    }
  }

  if (settled) {
    if (fabs(err) > 2 * TOLERANSI_DEG) {
      settled = false;
      tMulaiGerak = millis();
    } else {
      motorStop(); pwmOut = 0; return;
    }
  } else if (fabs(err) <= TOLERANSI_DEG && fabs(velF) < 10) {
    settled = true; integ = 0;
    motorStop(); pwmOut = 0;
    laporSampai();
    return;
  }

  if (millis() - tMulaiGerak > TIMEOUT_GERAK_MS) {
    fault = true; motorStop(); pwmOut = 0;
    Serial.println(F("FAULT: target tidak tercapai dalam batas waktu. Ketik r untuk reset."));
    return;
  }

  float integLama = integ;
  integ += Ki * err * dt;
  integ = constrain(integ, -I_MAX, I_MAX);
  float u = Kp * err + integ - Kd * velF;
  if (fabs(u) > 255 && ((u > 0) == (err > 0))) integ = integLama;
  u = constrain(u, -255, 255);

  int pwm = 0;
  if (fabs(u) >= 0.5) {
    int mag = PWM_MIN + (int)(fabs(u) * (PWM_MAX - PWM_MIN) / 255.0);
    pwm = (u > 0) ? mag : -mag;
  }
  motorRaw(pwm);
  pwmOut = pwm;
}

// ================== TOMBOL SWITCH (TUTUP / BUKA) ==================
void cekTombol() {
  bool tekanT = digitalRead(PIN_TOMBOL_TUTUP) == HIGH;
  bool tekanB = digitalRead(PIN_TOMBOL_BUKA) == HIGH;
  if (tekanT && !tombolTutupLalu) {
    if (jog != 0) hentikanJog();
    modeAuto = false;
    setTarget(0);
    Serial.println(F("Tombol TUTUP ditekan"));
  }
  if (tekanB && !tombolBukaLalu) {
    if (jog != 0) hentikanJog();
    modeAuto = false;
    if (terkalibrasi) {
      setTarget(SUDUT_BUKA);
      Serial.println(F("Tombol BUKA ditekan"));
    } else {
      Serial.println(F("Tombol BUKA ditekan, tapi 90 deg belum diisi. Ketik k dulu."));
    }
  }
  tombolTutupLalu = tekanT;
  tombolBukaLalu = tekanB;
}

// ================== JOG (NAIK / TURUN TERUS) ==================
void hentikanJog() {
  jog = 0;
  motorStop();
  resetPID();
  target = posisi;
  settled = true;
  integ = 0;
}

// ================== NOL-KAN ==================
void nolKanPosisi() {
  motorStop();
  jog = 0;
  fault = false;
  tulisPulsa(0);
  resetPID();
  target = 0;
  settled = true;
  Serial.println(F("Posisi sekarang = 0 derajat (palang dianggap tertutup)."));
}

// ================== ULTRASONIK ==================
void updateSonar() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(20);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, TIMEOUT_SONAR_US);
  jarakCm = (dur == 0) ? -1 : dur * 0.0343 / 2.0;

  if (jarakCm > 0 && jarakCm < JARAK_DETEKSI_CM) {
    if (hitDeteksi < 255) hitDeteksi++;
    if (hitDeteksi >= DETEKSI_BERTURUT) {
      tTerakhirLihat = millis();
      if (!adaKendaraan) Serial.println(F("Kendaraan terdeteksi."));
      adaKendaraan = true;
    }
  } else {
    hitDeteksi = 0;
  }
  if (adaKendaraan && millis() - tTerakhirLihat > JEDA_TUTUP_MS) {
    adaKendaraan = false;
    Serial.println(F("Kendaraan sudah lewat."));
  }
}

// ================== SERIAL ==================
void bantuan() {
  Serial.println(F("--- PERINTAH ---"));
  Serial.println(F("u naik terus | j turun terus | 0 berhenti"));
  Serial.println(F("k simpan sebagai 90 deg | z nol-kan 0 deg | s status"));
  Serial.println(F("o buka PID | c tutup PID | t <deg> target | a auto on/off"));
  Serial.println(F("p <Kp> | i <Ki> | d <Kd> | m <PWM_MIN> | x <PWM_MAX>"));
  Serial.println(F("g grafik | w simpan | r reset fault | ? bantuan"));
}

void status() {
  Serial.println(F("--- STATUS ---"));
  Serial.print(F("Mode        : ")); Serial.println(jog != 0 ? F("JOG") : (modeAuto ? F("OTOMATIS") : F("MANUAL")));
  Serial.print(F("Fault       : ")); Serial.println(fault ? F("YA") : F("tidak"));
  Serial.print(F("Pulsa       : ")); Serial.print(bacaPulsa()); Serial.print(F(" dari ")); Serial.print(pulsaBuka);
  Serial.println(terkalibrasi ? F("") : F(" (BELUM DISIMPAN, ketik k saat tegak)"));
  Serial.print(F("Posisi      : ")); Serial.print(pulsaKeDerajat(bacaPulsa()), 1); Serial.println(F(" deg"));
  Serial.print(F("Kp Ki Kd    : ")); Serial.print(Kp, 3); Serial.print(' '); Serial.print(Ki, 3); Serial.print(' '); Serial.println(Kd, 3);
  Serial.print(F("PWM min/max : ")); Serial.print(PWM_MIN); Serial.print('/'); Serial.println(PWM_MAX);
  Serial.print(F("Jarak       : ")); if (jarakCm < 0) Serial.println(F("tidak ada objek")); else { Serial.print(jarakCm, 1); Serial.println(F(" cm")); }
}

void prosesPerintah(char *buf) {
  char cmd = buf[0];
  bool adaNilai = buf[1] != '\0';
  float v = atof(buf + 1);

  switch (cmd) {
    case '?': bantuan(); break;
    case 's': status(); break;
    case 'u':
      modeAuto = false; fault = false;
      jog = +1;
      Serial.println(F("Naik terus. Ketik 0 untuk berhenti."));
      break;
    case 'j':
      modeAuto = false; fault = false;
      jog = -1;
      Serial.println(F("Turun terus. Ketik 0 untuk berhenti."));
      break;
    case '0':
      if (jog != 0) { hentikanJog(); Serial.print(F("Berhenti di ")); Serial.print(posisi, 1); Serial.println(F(" deg")); }
      else { motorStop(); Serial.println(F("Berhenti.")); }
      break;
    case 'k': {
      long p = bacaPulsa();
      if (p > 20) {
        hentikanJog();
        pulsaBuka = p;
        terkalibrasi = true;
        Serial.print(F("Posisi ini disimpan sebagai 90 deg. Pulsa 0 -> 90 = "));
        Serial.println(pulsaBuka);
        Serial.println(F("Ketik w untuk menyimpan ke flash."));
      } else {
        Serial.print(F("Pulsa terlalu kecil ("));
        Serial.print(p);
        Serial.println(F("). Buka palang dulu dengan u."));
      }
      break;
    }
    case 'z': nolKanPosisi(); resetPID(); break;
    case 'o':
      if (!terkalibrasi) { Serial.println(F("Ketik k dulu setelah palang tegak.")); break; }
      if (jog != 0) hentikanJog();
      modeAuto = false; setTarget(SUDUT_BUKA);
      break;
    case 'c':
      if (jog != 0) hentikanJog();
      modeAuto = false; setTarget(0);
      break;
    case 't':
      if (adaNilai && terkalibrasi) { if (jog != 0) hentikanJog(); modeAuto = false; setTarget(v); }
      break;
    case 'a':
      if (!terkalibrasi) { Serial.println(F("Ketik k dulu.")); break; }
      if (jog != 0) { Serial.println(F("Berhenti dulu dengan 0.")); break; }
      modeAuto = !modeAuto;
      Serial.println(modeAuto ? F("Mode OTOMATIS") : F("Mode MANUAL"));
      break;
    case 'p': if (adaNilai) Kp = v; Serial.print(F("Kp = ")); Serial.println(Kp, 3); break;
    case 'd': if (adaNilai) Kd = v; Serial.print(F("Kd = ")); Serial.println(Kd, 3); break;
    case 'i': if (adaNilai) { Ki = v; integ = 0; } Serial.print(F("Ki = ")); Serial.println(Ki, 3); break;
    case 'm': if (adaNilai) PWM_MIN = constrain((int)v, 0, 250); Serial.print(F("PWM_MIN = ")); Serial.println(PWM_MIN); break;
    case 'x': if (adaNilai) PWM_MAX = constrain((int)v, PWM_MIN + 5, 255); Serial.print(F("PWM_MAX = ")); Serial.println(PWM_MAX); break;
    case 'g': logAktif = !logAktif; break;
    case 'w': simpanEEPROM(); break;
    case 'r': fault = false; resetPID(); setTarget(target); Serial.println(F("Fault direset.")); break;
    default: Serial.println(F("Perintah tidak dikenal, ketik ?")); break;
  }
}

void bacaSerial() {
  static char buf[24];
  static uint8_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (n > 0) { buf[n] = '\0'; prosesPerintah(buf); n = 0; }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = ch;
    }
  }
}

// ================== SETUP & LOOP ==================
void setup() {
  Serial.begin(115200);
  unsigned long tSer = millis();
  while (!Serial && millis() - tSer < 3000) {}
  analogWriteFrequency(PWM_FREQ);
  pinMode(PIN_HALL, INPUT_PULLUP);
  pinMode(PIN_TRIG, TRIG_OPEN_DRAIN ? OUTPUT_OPEN_DRAIN : OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT_PULLDOWN);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_TOMBOL_TUTUP, INPUT_PULLUP);
  pinMode(PIN_TOMBOL_BUKA, INPUT_PULLUP);
  motorStop();
  attachInterrupt(digitalPinToInterrupt(PIN_HALL), isrEncoder, CHANGE);

  Serial.println(F("\n=== PALANG PARKIR: SET POSISI BUKA ==="));
  muatEEPROM();
  nolKanPosisi();
  modeAuto = false;
  bantuan();
  resetPID();
}

void loop() {
  bacaSerial();


  cekTombol();

  unsigned long now = micros();
  if (now - tPid >= PERIODE_PID_US) {
    float dt = (now - tPid) * 1e-6;
    tPid = now;
    if (jog != 0) {
      motorRaw(jog * PWM_JOG);
      posisi = pulsaKeDerajat(bacaPulsa());
    } else {
      langkahPID(dt);
    }
  }

  if (logAktif && millis() - tLog >= 20) {
    tLog = millis();
    Serial.print(F("Target:")); Serial.print(target, 1);
    Serial.print(F(",Posisi:")); Serial.print(posisi, 1);
    Serial.print(F(",PWM:")); Serial.println(pwmOut);
  }
}
