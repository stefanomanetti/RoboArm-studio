/*
  RoboArm Studio — firmware per braccio con servo su PCA9685
  ----------------------------------------------------------
  Schede: ESP32 (tutti), Arduino Uno R3, Uno R4 Minima/WiFi, Mega 2560, Nano (classico, Every, 33 IoT,
  ESP32, R4), Arduino 101, Uno Q (lato STM32, vedi nota sotto).
  Usa solo la libreria Wire (gia' presente): niente da installare.

  COLLEGAMENTI
    Scheda SDA  -> PCA9685 SDA        (Uno R3/R4/Nano: A4 · Mega: 20 · ESP32: GPIO 21 · Uno Q: SDA)
    Scheda SCL  -> PCA9685 SCL        (Uno R3/R4/Nano: A5 · Mega: 21 · ESP32: GPIO 22 · Uno Q: SCL)
    Scheda 5V o 3V3 -> PCA9685 VCC    (stessa tensione logica della scheda: ESP32, 101, Uno Q = 3,3 V)
    Scheda GND  -> PCA9685 GND
    Alimentatore 5-6 V (almeno 5 A) -> morsetto V+ / GND del PCA9685. Le masse devono essere in comune.
    MAI alimentare i servo dal pin 5V della scheda.
    Servo: canali 0-4 per base, spalla, gomito, polso, rotazione pinza; canale 5 pinza (modificabili nel pannello).

  UNO Q: lo STM32 non ha una USB sua. Collega un adattatore USB-seriale a 3,3 V ai pin 0 (RX) e 1 (TX)
  e scegli la sua porta nel pannello.

  ESP32 IN WI-FI: scrivi qui sotto nome e password della tua rete. Se li lasci vuoti l'ESP32 crea la rete
  "RoboArm" (password roboarm270) e il pannello si collega a tcp://192.168.4.1:3333.
  L'indirizzo ottenuto dalla tua rete compare nel Monitor seriale all'avvio.

  PROTOCOLLO (righe di testo, 115200 baud)
    V                         -> versione
    F 50                      -> frequenza PWM dei servo (Hz)
    M 400 0:1500 1:1720 ...   -> porta i canali agli impulsi indicati (µs) in 400 ms, con partenza e arrivo morbidi
    S                         -> ferma i servo dove sono
    R                         -> spegne gli impulsi (servo liberi)
    O 7 1                     -> uscita digitale 7 = 1 (relè, pompa, valvola)
    I 8                       -> legge l'ingresso digitale 8 (con pull-up): risponde "I 8 0|1"
    ?                         -> stato: "OK <in movimento 0|1> <µs canale 0> ... <µs canale 15>"
*/
#include <Wire.h>

#define VERSIONE "MECHARM-PCA 1.0"
#define INDIRIZZO_PCA 0x40
#define CANALI 16

#if defined(ESP32)
  #include <WiFi.h>
  const char* WIFI_NOME = "";          // <- nome della tua rete (vuoto = l'ESP32 crea la rete "RoboArm")
  const char* WIFI_PASSWORD = "";
  WiFiServer server(3333);
  WiFiClient client;
  #define CON_WIFI 1
#else
  #define CON_WIFI 0
#endif

// ------------------------------------------------------------ PCA9685
uint16_t frequenza = 50;
float usDaInizio[CANALI], usArrivo[CANALI], usOra[CANALI];
bool attivo[CANALI];
unsigned long tPartenza = 0, durata = 0;
bool inMovimento = false;

void pcaScrivi(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(INDIRIZZO_PCA);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t pcaLeggi(uint8_t reg) {
  Wire.beginTransmission(INDIRIZZO_PCA);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom((uint8_t)INDIRIZZO_PCA, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0;
}

void pcaFrequenza(uint16_t hz) {
  frequenza = hz;
  // l'oscillatore interno del PCA9685 e' ~25 MHz (con molti moduli cinesi e' un po' di piu': tarare con 'zero')
  uint8_t prescale = (uint8_t)(25000000.0 / (4096.0 * hz) - 0.5);
  uint8_t vecchio = pcaLeggi(0x00);
  pcaScrivi(0x00, (vecchio & 0x7F) | 0x10);   // sleep
  pcaScrivi(0xFE, prescale);
  pcaScrivi(0x00, vecchio & ~0x10);
  delay(5);
  pcaScrivi(0x00, (vecchio & ~0x10) | 0xA0);  // restart + auto-incremento
}

void pcaCanale(uint8_t ch, uint16_t on, uint16_t off) {
  Wire.beginTransmission(INDIRIZZO_PCA);
  Wire.write(0x06 + 4 * ch);
  Wire.write(on & 0xFF);
  Wire.write(on >> 8);
  Wire.write(off & 0xFF);
  Wire.write(off >> 8);
  Wire.endTransmission();
}

void pcaImpulso(uint8_t ch, float us) {
  uint16_t passi = (uint16_t)(us * frequenza * 4096.0 / 1000000.0 + 0.5);
  if (passi > 4095) passi = 4095;
  pcaCanale(ch, 0, passi);
}

void pcaSpegni(uint8_t ch) { pcaCanale(ch, 0, 4096); }   // bit "sempre spento": servo libero

// ------------------------------------------------------------ movimento morbido
void aggiornaMovimento() {
  if (!inMovimento) return;
  unsigned long t = millis() - tPartenza;
  float s = durata ? (float)t / durata : 1.0;
  if (s >= 1.0) { s = 1.0; inMovimento = false; }
  float k = s * s * (3.0 - 2.0 * s);                     // partenza e arrivo morbidi
  for (uint8_t ch = 0; ch < CANALI; ch++) {
    if (!attivo[ch]) continue;
    float u = usDaInizio[ch] + (usArrivo[ch] - usDaInizio[ch]) * k;
    if (fabs(u - usOra[ch]) >= 0.5 || !inMovimento) { usOra[ch] = u; pcaImpulso(ch, u); }
  }
}

// ------------------------------------------------------------ comandi
void eseguiRiga(char* riga, Print& out) {
  char* cmd = strtok(riga, " \r\n");
  if (!cmd) return;
  switch (cmd[0]) {
    case 'V': out.println(VERSIONE); break;
    case 'F': {
      char* a = strtok(NULL, " ");
      if (a) pcaFrequenza(atoi(a));
      out.println("OK");
      break;
    }
    case 'M': {
      char* d = strtok(NULL, " ");
      if (!d) break;
      aggiornaMovimento();                                // parte da dove si trova adesso
      durata = strtoul(d, NULL, 10);
      char* p;
      while ((p = strtok(NULL, " \r\n")) != NULL) {
        char* due = strchr(p, ':');
        if (!due) continue;
        *due = 0;
        int ch = atoi(p);
        float us = atof(due + 1);
        if (ch < 0 || ch >= CANALI || us < 400 || us > 2700) continue;
        if (!attivo[ch]) { usOra[ch] = us; }              // primo comando: il servo non dice dov'e', va diretto
        usDaInizio[ch] = usOra[ch];
        usArrivo[ch] = us;
        attivo[ch] = true;
      }
      tPartenza = millis();
      inMovimento = true;
      break;
    }
    case 'S':
      aggiornaMovimento();
      for (uint8_t ch = 0; ch < CANALI; ch++) usArrivo[ch] = usDaInizio[ch] = usOra[ch];
      inMovimento = false;
      break;
    case 'R':
      inMovimento = false;
      for (uint8_t ch = 0; ch < CANALI; ch++) { pcaSpegni(ch); attivo[ch] = false; }
      break;
    case 'O': {
      char* a = strtok(NULL, " ");
      char* b = strtok(NULL, " ");
      if (a && b) { pinMode(atoi(a), OUTPUT); digitalWrite(atoi(a), atoi(b) ? HIGH : LOW); }
      break;
    }
    case 'I': {
      char* a = strtok(NULL, " ");
      if (a) {
        int pin = atoi(a);
        pinMode(pin, INPUT_PULLUP);
        out.print("I "); out.print(pin); out.print(" "); out.println(digitalRead(pin));
      }
      break;
    }
    case '?':
      out.print("OK "); out.print(inMovimento ? 1 : 0);
      for (uint8_t ch = 0; ch < CANALI; ch++) { out.print(" "); out.print(attivo[ch] ? (int)usOra[ch] : 0); }
      out.println();
      break;
    default:
      out.println("# comando sconosciuto");
  }
}

// lettura a righe senza String (va bene anche sull'Uno con 2 KB di RAM)
struct Lettore {
  char buf[128];
  uint8_t n = 0;
  void leggi(Stream& s, Print& out) {
    while (s.available()) {
      char c = s.read();
      if (c == '\n' || c == '\r') {
        if (n) { buf[n] = 0; eseguiRiga(buf, out); n = 0; }
      } else if (n < sizeof(buf) - 1) {
        buf[n++] = c;
      }
    }
  }
};
Lettore daSeriale;
#if CON_WIFI
Lettore daWifi;
#endif

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  pcaScrivi(0x00, 0x00);
  pcaFrequenza(frequenza);
  for (uint8_t ch = 0; ch < CANALI; ch++) { pcaSpegni(ch); attivo[ch] = false; }   // all'accensione nessun servo si muove
#if CON_WIFI
  if (strlen(WIFI_NOME) > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_NOME, WIFI_PASSWORD);
    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(250);
  }
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("RoboArm", "roboarm270");
    Serial.print("# rete RoboArm creata, indirizzo tcp://"); Serial.print(WiFi.softAPIP()); Serial.println(":3333");
  } else {
    Serial.print("# collegato, indirizzo tcp://"); Serial.print(WiFi.localIP()); Serial.println(":3333");
  }
  server.begin();
  server.setNoDelay(true);
#endif
  Serial.println("# " VERSIONE " pronto");
}

void loop() {
  daSeriale.leggi(Serial, Serial);
#if CON_WIFI
  if (!client || !client.connected()) {
    WiFiClient nuovo = server.available();
    if (nuovo) { client = nuovo; client.setNoDelay(true); }
  }
  if (client && client.connected()) daWifi.leggi(client, client);
#endif
  static unsigned long ultimo = 0;
  if (millis() - ultimo >= 10) { ultimo = millis(); aggiornaMovimento(); }   // 100 aggiornamenti al secondo
}
