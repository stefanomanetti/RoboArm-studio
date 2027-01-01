/*
  RoboArm Studio — firmware per TinkerKit Braccio (shield Braccio ufficiale)
  -------------------------------------------------------------------------
  Ideazione: Stefano Manetti
  Schede: Arduino Uno R3, Uno R4, Mega 2560 (formato Uno, su cui si monta lo shield).
  Usa solo la libreria Servo, gia' presente nell'IDE Arduino.

  SERVO SULLO SHIELD (come nella libreria Braccio di Arduino)
    canale 0 = M1 base          pin 11
    canale 1 = M2 spalla        pin 10   (la libreria lo limita a 15-165°)
    canale 2 = M3 gomito        pin  9
    canale 3 = M4 polso su/giu' pin  5
    canale 4 = M5 ruota polso   pin  6
    canale 5 = M6 pinza         pin  3   (10° aperta, 73° chiusa)
    pin 12 = accensione morbida dei servo (shield V4 e successivi)

  All'accensione i servo restano SPENTI. Al primo comando di movimento il firmware scrive la posa chiesta e
  accende i servo in modo graduale (circa 6 s), cosi' il braccio non scatta.
  Con lo shield "Arm Robot V1.6" (senza accensione morbida) metti ACCENSIONE_MORBIDA a false.

  PROTOCOLLO (115200 baud, uguale agli altri firmware di RoboArm Studio)
    V                       versione
    M 400 0:1500 1:1220 ... canali 0-5 agli impulsi indicati (µs) in 400 ms, con partenza e arrivo morbidi
    S  ferma · R  spegne i servo (braccio libero) · O pin val · I pin · ?  stato
*/
#include <Servo.h>

#define VERSIONE "MECHARM-BRACCIO 1.0"
const bool ACCENSIONE_MORBIDA = true;
const uint8_t PIN_SERVO[6] = {11, 10, 9, 5, 6, 3};
const uint8_t PIN_ACCENSIONE = 12;
// limiti in µs (Servo.write usa 544-2400 µs per 0-180°): spalla 15-165°, pinza 10-73°
const int US_MIN[6] = {544, 699, 544, 544, 544, 647};
const int US_MAX[6] = {2400, 2245, 2400, 2400, 2400, 1297};

Servo servo[6];
float usDa[6], usA[6], usOra[6];
bool noto[6];
bool acceso = false;
unsigned long tPartenza = 0, durata = 0;
bool inMovimento = false;

// impulsi brevi sul pin 12: la tensione dei servo sale piano (stesso principio della libreria Braccio)
void accendiServo() {
  for (uint8_t i = 0; i < 6; i++) {
    if (!noto[i]) { usOra[i] = usA[i] = usDa[i] = (i == 5) ? US_MIN[5] : 1472; noto[i] = true; }
    servo[i].attach(PIN_SERVO[i]);
    servo[i].writeMicroseconds((int)usOra[i]);
  }
  if (ACCENSIONE_MORBIDA) {
    unsigned long t0 = millis();
    while (millis() - t0 < 2000) { digitalWrite(PIN_ACCENSIONE, HIGH); delayMicroseconds(80); digitalWrite(PIN_ACCENSIONE, LOW); delayMicroseconds(450); }
    while (millis() - t0 < 6000) { digitalWrite(PIN_ACCENSIONE, HIGH); delayMicroseconds(75); digitalWrite(PIN_ACCENSIONE, LOW); delayMicroseconds(430); }
  }
  digitalWrite(PIN_ACCENSIONE, HIGH);
  acceso = true;
}

void spegniServo() {
  inMovimento = false;
  for (uint8_t i = 0; i < 6; i++) servo[i].detach();
  if (ACCENSIONE_MORBIDA) digitalWrite(PIN_ACCENSIONE, LOW);
  acceso = false;
}

void aggiornaMovimento() {
  if (!inMovimento) return;
  unsigned long t = millis() - tPartenza;
  float s = durata ? (float)t / durata : 1.0;
  if (s >= 1.0) { s = 1.0; inMovimento = false; }
  float k = s * s * (3.0 - 2.0 * s);
  for (uint8_t i = 0; i < 6; i++) {
    float u = usDa[i] + (usA[i] - usDa[i]) * k;
    if (fabs(u - usOra[i]) >= 0.5 || !inMovimento) { usOra[i] = u; if (acceso) servo[i].writeMicroseconds((int)u); }
  }
}

void eseguiRiga(char* riga) {
  char* cmd = strtok(riga, " \r\n");
  if (!cmd) return;
  switch (cmd[0]) {
    case 'V': Serial.println(VERSIONE); break;
    case 'F': Serial.println("OK"); break;
    case 'M': {
      char* d = strtok(NULL, " ");
      if (!d) break;
      aggiornaMovimento();
      durata = strtoul(d, NULL, 10);
      char* p;
      while ((p = strtok(NULL, " \r\n")) != NULL) {
        char* due = strchr(p, ':');
        if (!due) continue;
        *due = 0;
        int ch = atoi(p);
        if (ch < 0 || ch > 5) continue;
        float us = constrain(atof(due + 1), US_MIN[ch], US_MAX[ch]);
        if (!noto[ch]) { usOra[ch] = us; noto[ch] = true; }   // primo comando: la posa da cui accendersi
        usDa[ch] = usOra[ch];
        usA[ch] = us;
      }
      if (!acceso) {                                         // prima accensione: parte gia' dalla posa chiesta
        for (uint8_t i = 0; i < 6; i++) usDa[i] = usOra[i] = usA[i];
        accendiServo();
      }
      tPartenza = millis();
      inMovimento = true;
      break;
    }
    case 'S':
      aggiornaMovimento();
      for (uint8_t i = 0; i < 6; i++) usA[i] = usDa[i] = usOra[i];
      inMovimento = false;
      break;
    case 'R': spegniServo(); break;
    case 'O': {
      char* a = strtok(NULL, " "); char* b = strtok(NULL, " ");
      if (a && b) { int pin = atoi(a); if (pin != PIN_ACCENSIONE) { pinMode(pin, OUTPUT); digitalWrite(pin, atoi(b) ? HIGH : LOW); } }
      break;
    }
    case 'I': {
      char* a = strtok(NULL, " ");
      if (a) { int pin = atoi(a); pinMode(pin, INPUT_PULLUP); Serial.print("I "); Serial.print(pin); Serial.print(" "); Serial.println(digitalRead(pin)); }
      break;
    }
    case '?':
      Serial.print("OK "); Serial.print(inMovimento ? 1 : 0);
      for (uint8_t i = 0; i < 6; i++) { Serial.print(" "); Serial.print(noto[i] ? (int)usOra[i] : 0); }
      Serial.println();
      break;
    default: Serial.println("# comando sconosciuto");
  }
}

char buf[96];
uint8_t n = 0;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_ACCENSIONE, OUTPUT);
  digitalWrite(PIN_ACCENSIONE, ACCENSIONE_MORBIDA ? LOW : HIGH);   // servo spenti finche' non serve
  for (uint8_t i = 0; i < 6; i++) noto[i] = false;
  Serial.println("# " VERSIONE " pronto");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (n) { buf[n] = 0; eseguiRiga(buf); n = 0; } }
    else if (n < sizeof(buf) - 1) buf[n++] = c;
  }
  static unsigned long ultimo = 0;
  if (millis() - ultimo >= 10) { ultimo = millis(); aggiornaMovimento(); }
}
