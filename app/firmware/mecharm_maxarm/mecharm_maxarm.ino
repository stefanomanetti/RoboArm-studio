/*
  RoboArm Studio — firmware per Hiwonder MaxArm (ESP32)
  -----------------------------------------------------
  Sostituisce il programma originale: lo puoi rimettere quando vuoi con i file e lo strumento di Hiwonder.
  Usa solo librerie gia' presenti nel pacchetto "esp32" dell'IDE Arduino (WiFi). Scheda: "ESP32 Dev Module".

  HARDWARE DEL MAXARM (dai sorgenti Hiwonder)
    servo bus HTS-35H, ID 1 base · 2 spalla · 3 gomito: seriale half-duplex TX=12 RX=35, abilitazioni TX_EN=14 RX_EN=13
    servo PWM della ventosa (LFD-01M): GPIO 15
    pompa (porta M1): ponte H su GPIO 21/19 · valvola di sfiato (porta M2): GPIO 18/5
    pulsante K1: GPIO 25 · LED: GPIO 2 · I2C (sensori, visione): SDA 17, SCL 16

  WI-FI: scrivi qui sotto la tua rete. Se la lasci vuota il MaxArm crea la rete "RoboArm" (password roboarm270)
  e nel pannello la porta e' tcp://192.168.4.1:3333.

  PROTOCOLLO (uguale al firmware PCA9685, piu' le letture dei servo bus)
    V                 versione
    M 400 1:500 2:480 3:620 4:1500   canali 1-3 = servo bus (passi 0-1000) · canale 4 = servo ventosa (µs)
    S                 ferma        R  rilascia i servo (si muovono a mano)      L  riblocca i servo
    P                 posizioni:   "P 1:500 2:480 3:620"   (-1 = servo che non risponde)
    T                 temperature: "T 1:38 2:41 3:37"      U  tensioni in mV: "U 1:11800 ..."
    O 21 1            uscita digitale (pompa 21, valvola 18)     I 25   ingresso (K1 = 25)
*/
#include <WiFi.h>

const char* WIFI_NOME = "";
const char* WIFI_PASSWORD = "";

#define VERSIONE "MECHARM-MAXARM 1.0"
#define PIN_TX 12
#define PIN_RX 35
#define PIN_TX_EN 14
#define PIN_RX_EN 13
#define PIN_VENTOSA 15
// limiti di sicurezza dei servo bus (passi): la scheda non va mai oltre, qualunque cosa arrivi dal PC
const int PASSI_MIN[4] = {0, 100, 300, 470};
const int PASSI_MAX[4] = {0, 900, 700, 900};

HardwareSerial Bus(2);
WiFiServer server(3333);
WiFiClient client;
bool polaritaTx = HIGH;   // livello di TX_EN durante la trasmissione (rilevato all'avvio)

// ------------------------------------------------------------ servo bus (protocollo Hiwonder/LewanSoul)
void busTrasmetti() { digitalWrite(PIN_TX_EN, polaritaTx); digitalWrite(PIN_RX_EN, !polaritaTx); }
void busRicevi()    { digitalWrite(PIN_TX_EN, !polaritaTx); digitalWrite(PIN_RX_EN, polaritaTx); }

void busInvia(uint8_t id, uint8_t cmd, const uint8_t* par, uint8_t n) {
  uint8_t buf[10];
  buf[0] = buf[1] = 0x55;
  buf[2] = id; buf[3] = n + 3; buf[4] = cmd;
  uint8_t somma = id + n + 3 + cmd;
  for (uint8_t i = 0; i < n; i++) { buf[5 + i] = par[i]; somma += par[i]; }
  buf[5 + n] = ~somma;
  while (Bus.available()) Bus.read();
  busTrasmetti();
  Bus.write(buf, 6 + n);
  Bus.flush();
  busRicevi();
}

// legge la risposta: restituisce il numero di byte di parametri, -1 se nessuna risposta valida
int busRisposta(uint8_t id, uint8_t cmd, uint8_t* par, unsigned long attesa = 25) {
  unsigned long t0 = millis();
  uint8_t stato = 0, len = 0, i = 0, buf[8];
  while (millis() - t0 < attesa) {
    if (!Bus.available()) continue;
    uint8_t c = Bus.read();
    switch (stato) {
      case 0: stato = (c == 0x55) ? 1 : 0; break;
      case 1: stato = (c == 0x55) ? 2 : 0; break;
      case 2: if (c == id) stato = 3; else stato = (c == 0x55) ? 2 : 0; break;
      case 3: len = c; i = 0; stato = (len >= 3 && len <= 8) ? 4 : 0; break;
      case 4:
        buf[i++] = c;
        if (i == len - 1) {                           // cmd + parametri + checksum
          if (len == 3) { stato = 0; break; }         // e' l'eco della nostra richiesta: aspetto la risposta vera
          uint8_t somma = id + len;
          for (uint8_t k = 0; k < len - 2; k++) somma += buf[k];
          if ((uint8_t)~somma != buf[len - 2] || buf[0] != cmd) return -1;
          for (uint8_t k = 1; k < len - 2; k++) par[k - 1] = buf[k];
          return len - 3;
        }
        break;
    }
  }
  return -1;
}

void busMuovi(uint8_t id, int passi, int ms) {
  passi = constrain(passi, PASSI_MIN[id], PASSI_MAX[id]);
  uint8_t p[4] = {(uint8_t)(passi & 0xFF), (uint8_t)(passi >> 8), (uint8_t)(ms & 0xFF), (uint8_t)(ms >> 8)};
  busInvia(id, 1, p, 4);
}

int busPosizione(uint8_t id) {
  uint8_t p[4];
  busInvia(id, 28, NULL, 0);
  if (busRisposta(id, 28, p) < 2) return -1;
  return (int16_t)(p[0] | (p[1] << 8));
}

int busLeggi(uint8_t id, uint8_t cmd) {     // 26 = temperatura (1 byte), 27 = tensione mV (2 byte)
  uint8_t p[4];
  busInvia(id, cmd, NULL, 0);
  int n = busRisposta(id, cmd, p);
  if (n < 1) return -1;
  return n == 1 ? p[0] : (p[0] | (p[1] << 8));
}

void busCoppia(uint8_t id, bool attiva) { uint8_t p = attiva ? 1 : 0; busInvia(id, 31, &p, 1); }
void busFerma(uint8_t id) { busInvia(id, 12, NULL, 0); }

// ------------------------------------------------------------ servo PWM della ventosa (movimento morbido)
float usDa = 1500, usA = 1500, usOra = 1500;
unsigned long tPart = 0, durata = 0;
bool ventosaAttiva = false, inMovimento = false;

void pwmInizia() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_VENTOSA, 50, 16);
#else
  ledcSetup(0, 50, 16);
  ledcAttachPin(PIN_VENTOSA, 0);
#endif
}

void pwmScrivi(float us) {
  uint32_t duty = (uint32_t)(us * 65535.0 / 20000.0);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_VENTOSA, duty);
#else
  ledcWrite(0, duty);
#endif
}

void aggiornaVentosa() {
  if (!inMovimento) return;
  float s = durata ? (float)(millis() - tPart) / durata : 1.0;
  if (s >= 1.0) { s = 1.0; inMovimento = false; }
  usOra = usDa + (usA - usDa) * s * s * (3.0 - 2.0 * s);
  pwmScrivi(usOra);
}

// ------------------------------------------------------------ comandi
void rispostaTre(Print& out, const char* tag, uint8_t cmd) {
  out.print(tag);
  for (uint8_t id = 1; id <= 3; id++) {
    int v = (cmd == 28) ? busPosizione(id) : busLeggi(id, cmd);
    out.print(" "); out.print(id); out.print(":"); out.print(v);
  }
  out.println();
}

void eseguiRiga(char* riga, Print& out) {
  char* cmd = strtok(riga, " \r\n");
  if (!cmd) return;
  switch (cmd[0]) {
    case 'V': out.println(VERSIONE); break;
    case 'F': out.println("OK"); break;
    case 'M': {
      char* d = strtok(NULL, " ");
      if (!d) break;
      int ms = constrain(atoi(d), 20, 30000);
      char* p;
      while ((p = strtok(NULL, " \r\n")) != NULL) {
        char* due = strchr(p, ':');
        if (!due) continue;
        *due = 0;
        int ch = atoi(p), v = atoi(due + 1);
        if (ch >= 1 && ch <= 3) busMuovi(ch, v, ms);
        else if (ch == 4 && v >= 500 && v <= 2500) {
          aggiornaVentosa();
          if (!ventosaAttiva) { usOra = v; ventosaAttiva = true; }
          usDa = usOra; usA = v; tPart = millis(); durata = ms; inMovimento = true;
        }
      }
      break;
    }
    case 'S': for (uint8_t id = 1; id <= 3; id++) busFerma(id); inMovimento = false; break;
    case 'R': for (uint8_t id = 1; id <= 3; id++) busCoppia(id, false); break;
    case 'L': for (uint8_t id = 1; id <= 3; id++) busCoppia(id, true); break;
    case 'P': rispostaTre(out, "P", 28); break;
    case 'T': rispostaTre(out, "T", 26); break;
    case 'U': rispostaTre(out, "U", 27); break;
    case 'O': {
      char* a = strtok(NULL, " "); char* b = strtok(NULL, " ");
      if (a && b) { pinMode(atoi(a), OUTPUT); digitalWrite(atoi(a), atoi(b) ? HIGH : LOW); }
      break;
    }
    case 'I': {
      char* a = strtok(NULL, " ");
      if (a) { int pin = atoi(a); pinMode(pin, INPUT_PULLUP); out.print("I "); out.print(pin); out.print(" "); out.println(digitalRead(pin)); }
      break;
    }
    case '?': out.print("OK "); out.println(inMovimento ? 1 : 0); break;
    default: out.println("# comando sconosciuto");
  }
}

struct Lettore {
  char buf[128];
  uint8_t n = 0;
  void leggi(Stream& s, Print& out) {
    while (s.available()) {
      char c = s.read();
      if (c == '\n' || c == '\r') { if (n) { buf[n] = 0; eseguiRiga(buf, out); n = 0; } }
      else if (n < sizeof(buf) - 1) buf[n++] = c;
    }
  }
};
Lettore daSeriale, daWifi;

void setup() {
  Serial.begin(115200);
  // pompa e valvola spente
  const int spenti[4] = {21, 19, 18, 5};
  for (int k = 0; k < 4; k++) { pinMode(spenti[k], OUTPUT); digitalWrite(spenti[k], LOW); }
  pinMode(PIN_TX_EN, OUTPUT);
  pinMode(PIN_RX_EN, OUTPUT);
  Bus.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);
  // la scheda Hiwonder non documenta il livello delle abilitazioni: provo i due modi e tengo quello che risponde
  polaritaTx = HIGH;
  if (busPosizione(1) < 0) {
    polaritaTx = LOW;
    if (busPosizione(1) < 0) { polaritaTx = HIGH; Serial.println("# ATTENZIONE: i servo bus non rispondono (alimentatore 12 V acceso?)"); }
  }
  pwmInizia();     // il servo della ventosa resta senza impulsi finche' non arriva il primo comando
  if (strlen(WIFI_NOME) > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_NOME, WIFI_PASSWORD);
    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(250);
  }
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("RoboArm", "roboarm270");
    Serial.print("# rete RoboArm, indirizzo tcp://"); Serial.print(WiFi.softAPIP()); Serial.println(":3333");
  } else {
    Serial.print("# indirizzo tcp://"); Serial.print(WiFi.localIP()); Serial.println(":3333");
  }
  server.begin();
  server.setNoDelay(true);
  Serial.println("# " VERSIONE " pronto");
}

void loop() {
  daSeriale.leggi(Serial, Serial);
  if (!client || !client.connected()) {
    WiFiClient nuovo = server.available();
    if (nuovo) { client = nuovo; client.setNoDelay(true); }
  }
  if (client && client.connected()) daWifi.leggi(client, client);
  static unsigned long ultimo = 0;
  if (millis() - ultimo >= 10) { ultimo = millis(); aggiornaVentosa(); }
}
