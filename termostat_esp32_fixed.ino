// ============================================================================
//   TÝŽDENNÝ TERMOSTAT PRE ESP32 (OLED SSD1306, DS18B20, RELÉ, 4 TLAČIDLÁ)
// ============================================================================
//
// VERZIA v2.3: v menu sa pri denných intervaloch 1–5 nedá nastaviť čas2 skôr než čas1.
//
// Kompletne opravená a vyčistená verzia pôvodného 420-riadkového programu.
// Piny relé, SET a ENTER sú presunuté zo strapping pinov na bezpečné GPIO23/25/26.
//
// HLAVNÉ OPRAVY OPROTI PÔVODNEJ VERZII:
//   1. OPRAVA zápisu mimo hraníc poľa pri 6. intervale (každý interval má
//      vlastnú štruktúru Interval so začiatkom, koncom a teplotou – žiadne
//      cas[selectedInterval + 1] na indexe 6).
//   2. OPRAVA zobrazovania editValue v menu (upravovaná hodnota sa zobrazuje
//      LEN na práve editovanom poli, ostatné polia ukazujú reálne hodnoty;
//      správne sa zobrazuje aj hodnota 00).
//   3. OPRAVA blikania kurzora v menu cez 2-parametrové setTextColor(BLACK, WHITE)
//      namiesto nefunkčného SSD1306_INVERSE na čiernom pozadí.
//   4. OPRAVA všetkých názvov a čísel na OLED (čisté ASCII bez rozbitého UTF-8
//      "Nedeľa", žiadne zalamovanie za 128 px, úvodné nuly %02d, bezpečný
//      výpis pri chybe DS18B20, prehľadný stav relé KURENIE: ZAPNUTE/VYPNUTE).
//   5. OPRAVA NTP synchronizácie: automatický prechod SEČ/SELČ cez configTzTime()
//      a reálne čakanie na NTP odpoveď pred vypnutím Wi-Fi.
//   6. OPRAVA tlačidiel: samostatný debounce (40 ms) s detekciou zostupnej hrany
//      a plynulým auto-repeat pri držaní + / −; odstránený problematický 1 s
//      light sleep (tlačidlá reagujú okamžite, relé nikdy nevypadne).
//   7. OPRAVA merania DS18B20: neblokujúca asynchrónna konverzia bez delay(750),
//      prvé meranie hneď v setup(), kontrola chyby senzora (bezpečnostné
//      vypnutie relé pri odpojenom DS18B20).
//   8. OPRAVA EEPROM: kontrolná hlavička (magic + verzia + CRC16) a uloženie
//      predvolených hodnôt už pri prvom štarte; okamžitý prepočet targetTemp
//      a relé hneď po opustení menu tlačidlom SET.
//
// POZNÁMKA K HARDVÉRU (BEZPEČNÉ PINY – ŽIADNE STRAPPING PINY):
//   Všetky použité GPIO sú bežné piny bez funkcie pri boote ESP32
//   (dostupné na 30-pinovej doske DOIT ESP32 DevKit V1):
//     • GPIO21 (SDA), GPIO22 (SCL) – OLED SSD1306 128×64 (I²C adresa 0x3C)
//     • GPIO4  – DS18B20 (1-Wire, VYŽADUJE externý pull-up 4,7 kΩ na 3,3 V!)
//     • GPIO23 – relé modul (aktívne HIGH)   [ZMENA: predtým GPIO5 – strapping
//                pin, pri boote mohol nakrátko cuknúť relé]
//     • GPIO25 – tlačidlo SET proti GND      [ZMENA: predtým GPIO12 – strapping
//                pin MTDI, ovplyvňoval napätie flash pri štarte]
//     • GPIO13 – tlačidlo + proti GND
//     • GPIO14 – tlačidlo − proti GND
//     • GPIO26 – tlačidlo ENTER proti GND    [ZMENA: predtým GPIO15 – strapping
//                pin MTDO]
//   GPIO25 a GPIO26 majú plnohodnotný interný INPUT_PULLUP (na rozdiel od
//   GPIO34–39), takže tlačidlá nepotrebujú externé odpory.
// ============================================================================

#include <WiFi.h>
#include <time.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Fonts/FreeSansBold9pt7b.h>   // Zaoblené písmo 9 pt (súčasť Adafruit_GFX)
#include <Fonts/FreeSansBold12pt7b.h>  // Zaoblené písmo 12 pt (súčasť Adafruit_GFX)
#include <OneWire.h>
#include <DallasTemperature.h>
#include <EEPROM.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "secrets.h"   // WIFI_SSID a WIFI_PASSWORD (skopírujte secrets.example.h -> secrets.h)

// ============================================================================
// 1. KONFIGURÁCIA HARDVÉRU A KONŠTANTY
// ============================================================================

// --- OLED displej SSD1306 128×64 cez I²C ---
#define SCREEN_WIDTH    128
#define SCREEN_HEIGHT    64
#define OLED_RESET       -1
#define SCREEN_ADDRESS  0x3C

// --- Piny periférií (OPRAVA: relé, SET a ENTER presunuté na bezpečné piny) ---
#define ONE_WIRE_BUS      4   // DS18B20 (1-Wire DQ + externý 4,7 kΩ pull-up na 3,3 V)
#define RELAY_PIN        23   // Relé kúrenia (HIGH = ZAPNUTÉ, LOW = VYPNUTÉ)
#define SET_PIN          25   // Tlačidlo SET   (proti GND, INPUT_PULLUP)
#define PLUS_PIN         13   // Tlačidlo +     (proti GND, INPUT_PULLUP)
#define MINUS_PIN        14   // Tlačidlo -     (proti GND, INPUT_PULLUP)
#define ENTER_PIN        26   // Tlačidlo ENTER (proti GND, INPUT_PULLUP)

// REZIM ODCHOD (v2.2): posuvný/páčkový prepínač na GPIO27 proti GND.
//   • GPIO27 je bezpečný pin (nie strapping) s interným INPUT_PULLUP.
//   • Prepínač zopnutý na GND (LOW)  = režim ODCHOD – týždenný program sa
//     úplne ignoruje a termostat natvrdo temperuje na AWAY_TEMP (16,0 °C).
//   • Prepínač rozopnutý (HIGH)      = bežný týždenný program.
#define AWAY_PIN         27   // Prepínač ODCHOD / TEMP 16 °C (proti GND, INPUT_PULLUP)
#define AWAY_TEMP        16.0f // Temperovacia teplota počas odchodu (°C)
#define AWAY_DEBOUNCE_MS 50UL  // Odrušenie prepínača (50 ms stabilnej úrovne)

// --- Časovanie a regulácia ---
#define DEBOUNCE_MS          40UL        // Stabilizácia mechanických kontaktov (40 ms)
#define REPEAT_DELAY_MS     450UL        // Oneskorenie pred auto-repeat pri držaní + / -
#define REPEAT_RATE_MS      120UL        // Rýchlosť auto-repeat pri držaní + / -
#define TEMP_MEASURE_MS   10000UL        // Interval merania DS18B20 (10 s, neblokujúco)
#define DS18B20_CONV_MS     800UL        // Čas 12-bit konverzie DS18B20 (~750 ms + rezerva)
#define DISPLAY_REFRESH_MS  250UL        // Plynulé prekresľovanie OLED (4× za sekundu)
#define BLINK_PERIOD_MS     450UL        // Perióda blikania inverzného kurzora v menu
#define SYNC_INTERVAL_MS  86400000UL     // NTP synchronizácia raz za 24 hodín
#define WIFI_TIMEOUT_MS     15000UL      // Max. čakanie na Wi-Fi pripojenie (15 s)

#define DEFAULT_TEMP         18.0f       // Záložná cieľová teplota (°C)
#define HYSTERESIS            0.5f       // Hysteréza regulácie (±0,5 °C okolo cieľa)
#define TEMP_MIN_TENTHS     100          // Min. nastaviteľná teplota: 10,0 °C
#define TEMP_MAX_TENTHS     300          // Max. nastaviteľná teplota: 30,0 °C

// --- Wi-Fi a NTP (údaje Wi-Fi sú v secrets.h, automatické SEČ/SELČ) ---
// Pred nahraním do ESP32 skopírujte secrets.example.h na secrets.h
// a doplňte názov a heslo svojej 2,4 GHz Wi-Fi siete.
const char* NTP_SERVER    = "pool.ntp.org";

// OPRAVA: POSIX pravidlo pre Slovensko/Česko – automaticky prepína zimný čas
// (CET = UTC+1) a letný čas (CEST = UTC+2) poslednú nedeľu v marci a októbri.
const char* TZ_INFO       = "CET-1CEST,M3.5.0,M10.5.0/3";

// --- EEPROM (Flash emulácia na ESP32) ---
#define EEPROM_SIZE         512
#define CONFIG_MAGIC  0x54455232UL       // Podpis "TER2" na overenie platnosti dát
#define CONFIG_VERSION        1

// ============================================================================
// 2. DÁTOVÉ ŠTRUKTÚRY A STAVOVÝ AUTOMAT
// ============================================================================

// OPRAVA: Samostatná štruktúra intervalu s vlastným začiatkom aj koncom.
// Úplne odstraňuje chybu zápisu mimo hraníc poľa cas[selectedInterval + 1]
// pri 6. intervale a umožňuje bezproblémový prechod cez polnoc (napr. 18:10–05:50).
struct Interval {
  uint8_t startH;   // Hodina začiatku (0..23)
  uint8_t startM;   // Minúta začiatku (0..59)
  uint8_t endH;     // Hodina konca    (0..23)
  uint8_t endM;     // Minúta konca    (0..59)
  float   temp;     // Cieľová teplota (°C)
};

// Kompletný blok ukladaný do EEPROM vrátane kontrolného súčtu CRC16.
struct ConfigStorage {
  uint32_t magic;
  uint8_t  version;
  Interval days[7][6];   // [0=Pondelok .. 6=Nedela][0..5 = 6 intervalov/deň]
  uint16_t crc;
};

// Stavy používateľského rozhrania (8 stavov).
enum State {
  NORMAL,
  MENU_DAY_SELECT,
  MENU_INTERVAL,
  EDIT_START_HOUR,
  EDIT_START_MIN,
  EDIT_END_HOUR,
  EDIT_END_MIN,
  EDIT_TEMP
};

// OPRAVA: Samostatný stav pre každé tlačidlo – čistý debounce s detekciou
// zostupnej hrany (stlačenia) a voliteľným plynulým auto-repeat pre + / -.
struct Button {
  uint8_t       pin;
  bool          allowRepeat;
  bool          lastRaw;
  bool          stableState;
  unsigned long lastChangeMs;
  unsigned long pressedAtMs;
  unsigned long lastRepeatMs;
};

// ============================================================================
// 3. GLOBÁLNE OBJEKTY A PREMENNÉ
// ============================================================================

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// OPRAVA: Čisté ASCII názvy dní – klasický font Adafruit_GFX 5×7 nepodporuje
// UTF-8 diakritiku (pôvodné "Nedeľa" vykresľovalo 2 chybné znaky).
const char* const DAY_NAMES_FULL[7] = {
  "Pondelok", "Utorok", "Streda", "Stvrtok", "Piatok", "Sobota", "Nedela"
};
const char* const DAY_NAMES_SHORT[7] = {
  "PON", "UTO", "STR", "STV", "PIA", "SOB", "NED"
};

ConfigStorage config;

// Stav displeja a periférií
bool oledOk         = false;    // OPRAVA: bez OLED program nezamrzne v for(;;)
bool relayOn        = false;    // Aktuálny stav relé (true = kúrenie ZAPNUTÉ)
bool sensorValid    = false;    // true, ak DS18B20 vrátil platnú teplotu
bool timeSynced     = false;    // true po prvej úspešnej NTP synchronizácii

// REZIM ODCHOD: stav prepínača na GPIO27 (po odrušení) a pomocné premenné
bool          awayMode       = false;  // true = temperovanie na 16 °C bez programu
bool          awayRawLast    = false;  // posledná surová úroveň (true = LOW)
unsigned long awayChangeMs   = 0;      // čas poslednej zmeny surovej úrovne

// Teploty
float temperatureC  = DEFAULT_TEMP;
float targetTemp    = DEFAULT_TEMP;

// Neblokujúce časovače
unsigned long lastSyncMs       = 0;
unsigned long lastTempStartMs  = 0;
unsigned long lastDisplayMs    = 0;
unsigned long lastBlinkMs      = 0;
bool          tempConvPending  = false;   // true, kým DS18B20 počíta novú vzorku

// Stav menu
State currentState     = NORMAL;
int   selectedDay      = 0;     // 0 = Pondelok .. 6 = Nedela
int   selectedInterval = 0;     // 0..5 (zobrazuje sa ako 1/6 .. 6/6)
int   editValue        = 0;     // Aktuálne upravovaná hodnota (len pre currentState!)
bool  blinkOn          = true;

// Inštancie 4 tlačidiel (SET a ENTER bez auto-repeat, + a - s auto-repeat)
Button btnSet   = { SET_PIN,   false, true, true, 0, 0, 0 };
Button btnPlus  = { PLUS_PIN,  true,  true, true, 0, 0, 0 };
Button btnMinus = { MINUS_PIN, true,  true, true, 0, 0, 0 };
Button btnEnter = { ENTER_PIN, false, true, true, 0, 0, 0 };

// ============================================================================
// 4. POMOCNÉ FUNKCIE: CRC16, EEPROM, TLAČIDLÁ
// ============================================================================

// Jednoduchý CRC-16/CCITT kontrolný súčet na overenie integrity dát v EEPROM.
uint16_t computeConfigCrc(const ConfigStorage& cfg) {
  const uint8_t* data = reinterpret_cast<const uint8_t*>(&cfg);
  const size_t len = sizeof(ConfigStorage) - sizeof(cfg.crc);
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x8000) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

// Naplní predvolený 7-dňový harmonogram (zachované pôvodné časy aj teploty).
void loadDefaultSchedule() {
  static const Interval defaultWeekday[6] = {
    {  5, 50,  7, 43, 23.1f },   // 1. ranné vykurovanie
    {  7, 43, 15, 10, 18.2f },   // 2. denné temperovanie
    { 15, 10, 16, 10, 23.3f },   // 3. popoludňajšie vykurovanie
    { 16, 10, 17, 10, 18.4f },   // 4. podvečerné temperovanie
    { 17, 10, 18, 10, 23.5f },   // 5. večerné vykurovanie
    { 18, 10,  5, 50, 18.6f }    // 6. nočné temperovanie (cez polnoc)
  };

  static const Interval defaultWeekend[6] = {
    {  5,  0, 11,  5, 24.1f },   // 1. dopoludňajšie vykurovanie
    { 11,  5, 11, 10, 19.2f },   // 2. krátke temperovanie
    { 11, 10, 19, 15, 24.3f },   // 3. denné vykurovanie
    { 19, 15, 19, 20, 19.4f },   // 4. večerné temperovanie
    { 19, 20, 21, 25, 24.5f },   // 5. večerné vykurovanie
    { 21, 25,  5,  0, 19.6f }    // 6. nočné temperovanie (cez polnoc)
  };

  config.magic   = CONFIG_MAGIC;
  config.version = CONFIG_VERSION;
  for (int d = 0; d < 5; d++) {
    memcpy(config.days[d], defaultWeekday, sizeof(defaultWeekday));
  }
  for (int d = 5; d < 7; d++) {
    memcpy(config.days[d], defaultWeekend, sizeof(defaultWeekend));
  }
  config.crc = computeConfigCrc(config);
}

// Uloží konfiguráciu do EEPROM s novým CRC16.
void saveConfig() {
  config.magic   = CONFIG_MAGIC;
  config.version = CONFIG_VERSION;
  config.crc     = computeConfigCrc(config);
  EEPROM.put(0, config);
  EEPROM.commit();
  Serial.println(F("[EEPROM] Konfiguracia ulozena."));
}

// Načíta konfiguráciu z EEPROM; pri prvom štarte alebo poškodení uloží default.
void loadConfig() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(0, config);

  bool valid = (config.magic == CONFIG_MAGIC) &&
               (config.version == CONFIG_VERSION) &&
               (config.crc == computeConfigCrc(config));

  if (!valid) {
    Serial.println(F("[EEPROM] Prazdna alebo neplatna – nahravam default."));
    loadDefaultSchedule();
    saveConfig();   // OPRAVA: hneď uložíme do EEPROM, nezostane len v RAM
  } else {
    Serial.println(F("[EEPROM] Konfiguracia nacitana OK."));
  }
}

// OPRAVA: Čistý neblokujúci debounce s detekciou zostupnej hrany (HIGH -> LOW)
// a voliteľným auto-repeat pre tlačidlá + a -.
bool pollButton(Button& b) {
  const unsigned long now = millis();
  const bool raw = (digitalRead(b.pin) == HIGH);   // true = uvoľnené, false = stlačené

  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.lastChangeMs = now;
  }

  // Zmena sa prijme až po ustálení počas DEBOUNCE_MS
  if ((now - b.lastChangeMs) >= DEBOUNCE_MS && raw != b.stableState) {
    b.stableState = raw;
    if (!b.stableState) {
      // Zostupná hrana: tlačidlo bolo práve stlačené
      b.pressedAtMs  = now;
      b.lastRepeatMs = now;
      return true;
    }
  }

  // Voliteľný auto-repeat pri dlhšom držaní tlačidla (+ / -)
  if (b.allowRepeat && !b.stableState) {
    if ((now - b.pressedAtMs) >= REPEAT_DELAY_MS &&
        (now - b.lastRepeatMs) >= REPEAT_RATE_MS) {
      b.lastRepeatMs = now;
      return true;
    }
  }

  return false;
}

// REZIM ODCHOD: neblokujúce odrušenie prepínača na GPIO27 (50 ms).
// Vráti true práve vtedy, keď sa ustálený stav awayMode zmenil.
bool updateAwaySwitch() {
  const unsigned long now = millis();
  const bool rawActive = (digitalRead(AWAY_PIN) == LOW);   // LOW = zopnuté na GND
  if (rawActive != awayRawLast) {
    awayRawLast  = rawActive;
    awayChangeMs = now;
  }
  if (rawActive != awayMode && (now - awayChangeMs) >= AWAY_DEBOUNCE_MS) {
    awayMode = rawActive;
    Serial.println(awayMode ? F("[ODCHOD] Zapnute – temperovanie 16.0 C")
                            : F("[ODCHOD] Vypnute – tyzdenny program"));
    return true;
  }
  return false;
}

// ============================================================================
// 5. NTP SYNCHRONIZÁCIA, HARMONOGRAM A REGULÁCIA RELÉ
// ============================================================================

// OPRAVA: Pripojí sa na Wi-Fi s timeoutom, nastaví automatickú časovú zónu
// SEČ/SELČ (configTzTime), POČKÁ na reálnu odpoveď NTP a až potom vypne Wi-Fi.
void syncTimeIfNeeded(bool forceSync) {
  const unsigned long now = millis();
  const bool intervalElapsed = timeSynced && ((now - lastSyncMs) >= SYNC_INTERVAL_MS);
  const bool clockInvalid    = (time(nullptr) < static_cast<time_t>(1700000000L));  // pred rokom 2023

  if (!forceSync && !intervalElapsed && !clockInvalid) {
    return;
  }

  Serial.print(F("[NTP] Pripajam na Wi-Fi: "));
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  const unsigned long startMs = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < WIFI_TIMEOUT_MS) {
    delay(250);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    // OPRAVA: configTzTime zabezpečí automatický prechod zimný/letný čas
    configTzTime(TZ_INFO, NTP_SERVER);

    struct tm tmCheck;
    // OPRAVA: Skutočne počkáme na NTP odpoveď (max 5 s) PRED vypnutím Wi-Fi!
    if (getLocalTime(&tmCheck, 5000)) {
      timeSynced = true;
      lastSyncMs = millis();
      Serial.printf("[NTP] Cas synchronizovany: %04d-%02d-%02d %02d:%02d:%02d\n",
                    tmCheck.tm_year + 1900, tmCheck.tm_mon + 1, tmCheck.tm_mday,
                    tmCheck.tm_hour, tmCheck.tm_min, tmCheck.tm_sec);
    } else {
      Serial.println(F("[NTP] Chyba: NTP server neodpovedal do 5 s."));
    }
  } else {
    Serial.println(F("[NTP] Wi-Fi nedostupne – pokracujem s lokalnym casom."));
  }

  // Úspora energie a menej rušenia: Wi-Fi po synchronizácii vypneme
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
}

// Konvertuje tm_wday (0=Ne, 1=Po .. 6=So) na náš index dňa (0=Po .. 6=Ne).
int tmWdayToDayIndex(int tmWday) {
  return (tmWday == 0) ? 6 : (tmWday - 1);
}

// Nájde cieľovú teplotu pre daný deň (0..6) a aktuálnu minútu v dni (0..1439).
// Podporuje aj nočné intervaly prechádzajúce cez polnoc (startMin > endMin).
float getTargetTemp(int dayIndex, int minAkt) {
  if (dayIndex < 0 || dayIndex > 6) {
    return DEFAULT_TEMP;
  }
  for (int i = 0; i < 6; i++) {
    const Interval& iv = config.days[dayIndex][i];
    const int startMin = static_cast<int>(iv.startH) * 60 + static_cast<int>(iv.startM);
    const int endMin   = static_cast<int>(iv.endH)   * 60 + static_cast<int>(iv.endM);

    if (startMin < endMin) {
      // Bežný denný interval v rámci jedného dňa
      if (minAkt >= startMin && minAkt < endMin) {
        return iv.temp;
      }
    } else if (startMin > endMin) {
      // Nočný interval prechádzajúci cez polnoc (napr. 18:10 -> 05:50)
      if (minAkt >= startMin || minAkt < endMin) {
        return iv.temp;
      }
    }
  }
  // Ak používateľ vytvorí medzeru medzi intervalmi, vráti nočnú teplotu (6. int.)
  return config.days[dayIndex][5].temp;
}

// OPRAVA: Bezpečnostná regulácia relé s hysterézou ±0,5 °C.
// Pri poruche/odpojení DS18B20 relé okamžite vypne (fail-safe).
void controlRelay() {
  if (!sensorValid) {
    if (relayOn) {
      Serial.println(F("[RELE] Porucha senzora DS18B20 – bezpecnostne VYPNUTIE!"));
    }
    relayOn = false;
    digitalWrite(RELAY_PIN, LOW);
    return;
  }

  if (temperatureC <= (targetTemp - HYSTERESIS)) {
    if (!relayOn) {
      relayOn = true;
      digitalWrite(RELAY_PIN, HIGH);
      Serial.println(F("[RELE] Kurenie ZAPNUTE"));
    }
  } else if (temperatureC >= (targetTemp + HYSTERESIS)) {
    if (relayOn) {
      relayOn = false;
      digitalWrite(RELAY_PIN, LOW);
      Serial.println(F("[RELE] Kurenie VYPNUTE"));
    }
  }
}

// OPRAVA: Neblokujúce asynchrónne meranie DS18B20.
// Žiadne delay(750) – hodiny plynulo tikajú každú sekundu a tlačidlá reagujú hneď.
void updateTemperatureNonBlocking() {
  const unsigned long now = millis();

  if (!tempConvPending) {
    if ((now - lastTempStartMs) >= TEMP_MEASURE_MS) {
      sensors.requestTemperatures();   // Vďaka setWaitForConversion(false) trvá <1 ms
      tempConvPending = true;
      lastTempStartMs = now;
    }
  } else if ((now - lastTempStartMs) >= DS18B20_CONV_MS) {
    tempConvPending = false;
    const float reading = sensors.getTempCByIndex(0);

    // Overenie platnosti: -127 °C = odpojený senzor, +85 °C = power-on reset chyba
    if (reading > -55.0f && reading < 85.0f && !isnan(reading)) {
      temperatureC = reading;
      sensorValid  = true;
    } else {
      sensorValid = false;
      Serial.printf("[DS18B20] Neplatne meranie: %.2f C\n", reading);
    }
    controlRelay();
  }
}

// ============================================================================
// 6. VYKRESĽOVANIE OLED DISPLEJA (128×64, ČISTÉ ASCII, ZERO-WRAP)
// ============================================================================

// ----------------------------------------------------------------------------
// VOĽBA PÍSMA (FONTOV):
//   • Veľké údaje (čas, teploty, názov dňa, úvodný nápis) používajú hladké
//     zaoblené písma FreeSansBold z knižnice Adafruit_GFX (priečinok Fonts/,
//     nie je potrebná žiadna ďalšia knižnica):
//       - FreeSansBold12pt7b – veľký čas HH:MM, názov dňa a teplota v menu
//       - FreeSansBold9pt7b  – úvodný nápis TERMOSTAT a teploty IZBA / CIEL
//   • Malé popisy a polia menu zostávajú v klasickom ostrom fonte 5×7
//     (display.setFont(NULL)), lebo len ten kreslí aj pozadie znaku –
//     preto inverzný kurzor setTextColor(SSD1306_BLACK, SSD1306_WHITE) funguje.
//   • POZOR: pri vlastnom fonte setCursor(x, y) určuje ZÁKLADNÚ ČIARU (baseline)
//     textu, nie horný okraj! Číslice FreeSansBold9pt siahajú 12 px nad baseline,
//     FreeSansBold12pt 16–17 px nad baseline. Pri fonte 5×7 je y horný okraj.
//   • Vlastné fonty ignorujú farbu pozadia, takže zvýraznenie upravovanej
//     teploty kreslíme bielym obdĺžnikom fillRect() a čiernym textom.
// ----------------------------------------------------------------------------

// Pomocná funkcia: prepne späť na malý font 5×7 (veľkosť 1).
void useSmallFont() {
  display.setFont(NULL);
  display.setTextSize(1);
}

// Pomocná funkcia: za práve vypísané číslo dokreslí symbol ° (krúžok) a "C".
// yTop = horný okraj malého písmena C (font 5×7).
void drawDegreeC(int yTop) {
  const int16_t xEnd = display.getCursorX();
  display.drawCircle(xEnd + 2, yTop + 2, 1, SSD1306_WHITE);
  useSmallFont();
  display.setCursor(xEnd + 5, yTop);
  display.print('C');
}

// Úvodná obrazovka pri štarte (setup).
void drawSplashScreen() {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextWrap(false);
  display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);

  // Zaoblený nápis TERMOSTAT (šírka 116 px -> x = 6 je na stred, baseline y = 24)
  display.setFont(&FreeSansBold9pt7b);
  display.setCursor(6, 24);
  display.print(F("TERMOSTAT"));

  useSmallFont();
  display.setCursor(16, 36);
  display.print(F("ESP32 Tyzd. v2.3"));
  display.setCursor(16, 50);
  display.print(F("Start + NTP sync"));
  display.display();
}

// Hlavná obrazovka NORMAL: veľký zaoblený čas, teploty IZBA / CIEL a stav relé.
void drawNormalScreen(const struct tm& t, bool hasTime) {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextWrap(false);
  display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);

  // --- Horný riadok: čas HH:MM (FreeSansBold12pt, baseline y = 16) ---
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(0, 16);
  if (hasTime) {
    display.printf("%02d:%02d", t.tm_hour, t.tm_min);

    // Sekundy malým fontom vedľa veľkého času (spodok zarovnaný s baseline)
    useSmallFont();
    display.setCursor(62, 9);
    display.printf(":%02d", t.tm_sec);

    if (awayMode) {
      // REZIM ODCHOD: namiesto dňa a dátumu inverzný odznak "ODCHOD / TEMP 16",
      // zobrazený LEN keď je prepínač zapnutý (program sa neriadi časom).
      display.fillRect(82, 0, 46, 18, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
      display.setCursor(87, 1);
      display.print(F("ODCHOD"));
      display.setCursor(84, 9);
      display.print(F("TEMP 16"));
      display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
    } else {
      // Skratka dňa a dátum vpravo hore
      const int dayIdx = tmWdayToDayIndex(t.tm_wday);
      display.setCursor(110, 0);
      display.print(DAY_NAMES_SHORT[dayIdx]);
      display.setCursor(98, 9);
      display.printf("%02d.%02d", t.tm_mday, t.tm_mon + 1);
    }
  } else {
    display.print(F("--:--"));
    useSmallFont();
    display.setCursor(86, 4);
    display.print(F("NO NTP"));
  }

  display.drawFastHLine(0, 19, 128, SSD1306_WHITE);

  // --- Stredná časť: IZBA (DS18B20) vľavo, CIEL vpravo ---
  useSmallFont();
  display.setCursor(0, 22);
  display.print(F("IZBA:"));
  display.setCursor(70, 22);
  display.print(awayMode ? F("ODCHOD:") : F("CIEL:"));
  display.drawFastVLine(65, 21, 29, SSD1306_WHITE);

  // Nameraná teplota (FreeSansBold9pt, baseline y = 46)
  display.setFont(&FreeSansBold9pt7b);
  display.setCursor(0, 46);
  if (sensorValid) {
    display.printf("%.1f", temperatureC);
    drawDegreeC(34);
  } else {
    display.print(F("ERR!"));
  }

  // Cieľová teplota (FreeSansBold9pt, baseline y = 46)
  display.setFont(&FreeSansBold9pt7b);
  display.setCursor(70, 46);
  display.printf("%.1f", targetTemp);
  drawDegreeC(34);

  // --- Spodný stavový riadok: relé (inverzný pruh, keď kúri) ---
  useSmallFont();
  display.drawFastHLine(0, 51, 128, SSD1306_WHITE);
  if (!sensorValid) {
    display.setCursor(16, 55);
    display.print(F("SENZOR ERR - VYP"));
  } else if (relayOn) {
    display.fillRect(0, 53, 128, 11, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    display.setCursor(16, 55);
    display.print(F("KURENIE: ZAPNUTE"));
  } else {
    display.setCursor(16, 55);
    display.print(F("KURENIE: VYPNUTE"));
  }

  display.display();
}

// Inverzná hlavička menu (11 px) – malý font 5×7.
void drawMenuHeader(const char* title) {
  useSmallFont();
  display.fillRect(0, 0, 128, 11, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  display.setCursor(4, 2);
  display.print(title);
  display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
}

// Menu: veľké hodnoty zaobleným fontom, editovateľné časy fontom 5×7
// s inverzným kurzorom len na aktívnom poli.
void drawMenuScreen() {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextWrap(false);
  display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);

  const unsigned long now = millis();
  if ((now - lastBlinkMs) >= BLINK_PERIOD_MS) {
    blinkOn = !blinkOn;
    lastBlinkMs = now;
  }

  if (currentState == MENU_DAY_SELECT) {
    drawMenuHeader("NASTAVENIE - DEN");
    useSmallFont();
    display.setCursor(0, 16);
    display.printf("Den %d/7:", selectedDay + 1);

    // Názov dňa zaobleným FreeSansBold12pt (max. "Pondelok" = 110 px), baseline 45
    display.setFont(&FreeSansBold12pt7b);
    display.setCursor(0, 45);
    display.print(DAY_NAMES_FULL[selectedDay]);

    useSmallFont();
    display.drawFastHLine(0, 51, 128, SSD1306_WHITE);
    display.setCursor(0, 55);
    display.print(F("+/- Zmen ENT:OK SET:X"));

  } else if (currentState == MENU_INTERVAL) {
    char hdr[22];
    snprintf(hdr, sizeof(hdr), "%s - INT %d/6",
             DAY_NAMES_FULL[selectedDay], selectedInterval + 1);
    drawMenuHeader(hdr);

    const Interval& iv = config.days[selectedDay][selectedInterval];
    useSmallFont();
    display.setCursor(0, 16);
    display.printf("Cas: %02d:%02d - %02d:%02d",
                   iv.startH, iv.startM, iv.endH, iv.endM);
    display.setCursor(0, 35);
    display.print(F("Teplota:"));

    // Teplota intervalu zaobleným FreeSansBold12pt, baseline 46
    display.setFont(&FreeSansBold12pt7b);
    display.setCursor(54, 46);
    display.printf("%.1f", iv.temp);
    drawDegreeC(30);

    useSmallFont();
    display.drawFastHLine(0, 51, 128, SSD1306_WHITE);
    display.setCursor(0, 55);
    display.print(F("+/- Int ENT:Edit SET"));

  } else {
    char hdr[22];
    snprintf(hdr, sizeof(hdr), "UPRAVA: %s %d/6",
             DAY_NAMES_SHORT[selectedDay], selectedInterval + 1);
    drawMenuHeader(hdr);

    const Interval& iv = config.days[selectedDay][selectedInterval];

    // OPRAVA: editValue sa použije LEN pre práve editované pole (aj hodnota 0).
    const int dispStartH = (currentState == EDIT_START_HOUR) ? editValue : iv.startH;
    const int dispStartM = (currentState == EDIT_START_MIN)  ? editValue : iv.startM;
    const int dispEndH   = (currentState == EDIT_END_HOUR)   ? editValue : iv.endH;
    const int dispEndM   = (currentState == EDIT_END_MIN)    ? editValue : iv.endM;
    const float dispTemp = (currentState == EDIT_TEMP)
                             ? (static_cast<float>(editValue) / 10.0f)
                             : iv.temp;

    // Riadok časov fontom 5×7 – inverzia cez setTextColor(BLACK, WHITE)
    useSmallFont();
    display.setCursor(0, 16);
    display.print(F("Od: "));
    if (currentState == EDIT_START_HOUR && blinkOn) display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    display.printf("%02d", dispStartH);
    display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
    display.print(':');
    if (currentState == EDIT_START_MIN && blinkOn) display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    display.printf("%02d", dispStartM);
    display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
    display.print(F(" Do: "));
    if (currentState == EDIT_END_HOUR && blinkOn) display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    display.printf("%02d", dispEndH);
    display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
    display.print(':');
    if (currentState == EDIT_END_MIN && blinkOn) display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    display.printf("%02d", dispEndM);
    display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);

    display.setCursor(0, 35);
    display.print(F("Teplota:"));

    // Teplota zaobleným FreeSansBold12pt (baseline 46). Vlastný font nekreslí
    // pozadie, preto pri zvýraznení najprv biely obdĺžnik a potom čierny text.
    // Hodnoty 10.0–30.0 majú vždy šírku 45 px (číslice majú rovnaký posun).
    const bool hiTemp = (currentState == EDIT_TEMP && blinkOn);
    if (hiTemp) {
      display.fillRect(52, 28, 47, 21, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
    }
    display.setFont(&FreeSansBold12pt7b);
    display.setCursor(54, 46);
    display.printf("%.1f", dispTemp);
    display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
    drawDegreeC(30);

    useSmallFont();
    display.drawFastHLine(0, 51, 128, SSD1306_WHITE);
    display.setCursor(0, 55);
    display.print(F("+/- Hodn ENT:Dalsi"));
  }

  display.display();
}

// ============================================================================
// 7. SPRACOVANIE TLAČIDIEL V MENU
// ============================================================================

// v2.3 – OCHRANA ČASU KONCA (čas2 >= čas1) PRE DENNÉ INTERVALY 1–5
// Denné intervaly 1–5 (index 0..4) musia ležať v rámci jedného dňa, preto
// čas2 (endH:endM) nesmie byť skôr než čas1 (startH:startM). Preklep typu
// 15:20 -> 14:20 by inak getTargetTemp() vyhodnotil ako interval cez polnoc
// (23 hodín) a prebil by ostatné intervaly.
// 6. (nočný) interval (index 5) túto kontrolu NEMÁ: musí smieť prejsť cez
// polnoc (start > end, napr. 18:10 -> 05:50 alebo 21:25 -> 05:00).
// Poznámka: čas2 == čas1 je povolené a interval tým čisto vypnete –
// má 0 minút a getTargetTemp() ho preskočí.
static inline bool isDaytimeInterval(uint8_t idx) { return idx < 5; }

void enforceEndNotBeforeStart(Interval& iv) {
  if ((iv.endH * 60 + iv.endM) < (iv.startH * 60 + iv.startM)) {
    iv.endH = iv.startH;
    iv.endM = iv.startM;
  }
}

// Spodná hranica pre editovanú hodnotu konca (pre denné intervaly).
static int endLowerBound(const Interval& iv, bool editingHour) {
  if (editingHour) return iv.startH;
  return (iv.endH == iv.startH) ? iv.startM : 0;
}

// Vráti true, ak používateľ práve ukončil menu tlačidlom SET.
bool handleMenuButtons() {
  // SET v menu -> uloží všetky zmeny do EEPROM a vráti sa do NORMAL
  if (pollButton(btnSet)) {
    // v2.3: obranná kontrola pred uložením – neplatný denný interval sa nikdy
    // nezapíše do EEPROM (6. nočný interval smie ísť cez polnoc).
    for (uint8_t d = 0; d < 7; d++) {
      for (uint8_t i = 0; i < 5; i++) enforceEndNotBeforeStart(config.days[d][i]);
    }
    saveConfig();
    currentState = NORMAL;
    return true;
  }

  // Tlačidlo + (zvýšenie hodnoty)
  if (pollButton(btnPlus)) {
    Interval& ivp = config.days[selectedDay][selectedInterval];
    const bool guard = isDaytimeInterval(selectedInterval);
    blinkOn = true;
    lastBlinkMs = millis();
    switch (currentState) {
      case MENU_DAY_SELECT: selectedDay = (selectedDay + 1) % 7; break;
      case MENU_INTERVAL:   selectedInterval = (selectedInterval + 1) % 6; break;
      case EDIT_START_HOUR: editValue = (editValue + 1) % 24; break;
      case EDIT_START_MIN:  editValue = (editValue + 1) % 60; break;
      case EDIT_END_HOUR:
        if (guard) {   // rozsah [startH..23], cyklicky v rámci rozsahu
          const int lo = endLowerBound(ivp, true);
          editValue = (editValue >= 23 || editValue < lo) ? lo : editValue + 1;
        } else {
          editValue = (editValue + 1) % 24;
        }
        break;
      case EDIT_END_MIN:
        if (guard) {   // pri endH == startH rozsah [startM..59], inak [0..59]
          const int lo = endLowerBound(ivp, false);
          editValue = (editValue >= 59 || editValue < lo) ? lo : editValue + 1;
        } else {
          editValue = (editValue + 1) % 60;
        }
        break;
      case EDIT_TEMP:
        if (editValue < TEMP_MAX_TENTHS) editValue++;
        break;
      default: break;
    }
  }

  // Tlačidlo - (zníženie hodnoty)
  if (pollButton(btnMinus)) {
    Interval& ivm = config.days[selectedDay][selectedInterval];
    const bool guard = isDaytimeInterval(selectedInterval);
    blinkOn = true;
    lastBlinkMs = millis();
    switch (currentState) {
      case MENU_DAY_SELECT: selectedDay = (selectedDay + 6) % 7; break;
      case MENU_INTERVAL:   selectedInterval = (selectedInterval + 5) % 6; break;
      case EDIT_START_HOUR: editValue = (editValue + 23) % 24; break;
      case EDIT_START_MIN:  editValue = (editValue + 59) % 60; break;
      case EDIT_END_HOUR:
        if (guard) {   // nikdy pod startH – z dolnej hranice skočí na 23
          const int lo = endLowerBound(ivm, true);
          editValue = (editValue <= lo) ? 23 : editValue - 1;
        } else {
          editValue = (editValue + 23) % 24;
        }
        break;
      case EDIT_END_MIN:
        if (guard) {   // nikdy pod startM, ak endH == startH
          const int lo = endLowerBound(ivm, false);
          editValue = (editValue <= lo) ? 59 : editValue - 1;
        } else {
          editValue = (editValue + 59) % 60;
        }
        break;
      case EDIT_TEMP:
        if (editValue > TEMP_MIN_TENTHS) editValue--;
        break;
      default: break;
    }
  }

  // Tlačidlo ENTER (potvrdenie a posun na ďalší krok)
  if (pollButton(btnEnter)) {
    Interval& iv = config.days[selectedDay][selectedInterval];
    blinkOn = true;
    lastBlinkMs = millis();

    switch (currentState) {
      case MENU_DAY_SELECT:
        currentState = MENU_INTERVAL;
        break;
      case MENU_INTERVAL:
        currentState = EDIT_START_HOUR;
        editValue = iv.startH;
        break;
      case EDIT_START_HOUR:
        iv.startH = static_cast<uint8_t>(editValue);
        if (isDaytimeInterval(selectedInterval)) enforceEndNotBeforeStart(iv);
        currentState = EDIT_START_MIN;
        editValue = iv.startM;
        break;
      case EDIT_START_MIN:
        iv.startM = static_cast<uint8_t>(editValue);
        if (isDaytimeInterval(selectedInterval)) enforceEndNotBeforeStart(iv);  // čas2 sa dorovná
        currentState = EDIT_END_HOUR;
        editValue = iv.endH;
        break;
      case EDIT_END_HOUR:
        iv.endH = static_cast<uint8_t>(editValue);
        // Pri endH == startH a endM < startM sa minúty konca dorovnajú na startM.
        if (isDaytimeInterval(selectedInterval)) enforceEndNotBeforeStart(iv);
        currentState = EDIT_END_MIN;
        editValue = iv.endM;
        break;
      case EDIT_END_MIN:
        iv.endM = static_cast<uint8_t>(editValue);
        if (isDaytimeInterval(selectedInterval)) enforceEndNotBeforeStart(iv);
        currentState = EDIT_TEMP;
        editValue = static_cast<int>(lroundf(iv.temp * 10.0f));
        if (editValue < TEMP_MIN_TENTHS) editValue = TEMP_MIN_TENTHS;
        if (editValue > TEMP_MAX_TENTHS) editValue = TEMP_MAX_TENTHS;
        break;
      case EDIT_TEMP:
        iv.temp = static_cast<float>(editValue) / 10.0f;
        selectedInterval = (selectedInterval + 1) % 6;
        currentState = (selectedInterval == 0) ? MENU_DAY_SELECT : MENU_INTERVAL;
        break;
      default:
        break;
    }
  }

  return false;
}

// ============================================================================
// 8. SETUP() A LOOP()
// ============================================================================

void setup() {
  Serial.begin(115200);
  Serial.println(F("\n=== ESP32 Tyzdenny termostat v2.0 ==="));

  // Bezpečná inicializácia relé (VYPNUTÉ)
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);
  relayOn = false;

  // Tlačidlá proti GND s interným pull-upom
  pinMode(SET_PIN,   INPUT_PULLUP);
  pinMode(PLUS_PIN,  INPUT_PULLUP);
  pinMode(MINUS_PIN, INPUT_PULLUP);
  pinMode(ENTER_PIN, INPUT_PULLUP);

  // REZIM ODCHOD: prepínač proti GND s interným pull-upom. Počiatočný stav
  // čítame hneď pri štarte, takže pri zapnutom prepínači ide termostat
  // okamžite do temperovania na 16 °C.
  pinMode(AWAY_PIN, INPUT_PULLUP);
  awayMode     = (digitalRead(AWAY_PIN) == LOW);
  awayRawLast  = awayMode;
  awayChangeMs = millis();
  if (awayMode) {
    targetTemp = AWAY_TEMP;
  }

  // Načítanie (alebo prvé uloženie) týždenného harmonogramu z EEPROM
  loadConfig();

  // OPRAVA: Neblokujúca inicializácia OLED (ak displej chýba, termostat aj tak reguluje)
  Wire.begin();
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS);
  if (oledOk) {
    display.ssd1306_command(SSD1306_DISPLAYON);
    drawSplashScreen();
  } else {
    Serial.println(F("[OLED] Displej nenajdeny na 0x3C – pokracujem bez OLED."));
  }

  // OPRAVA: Inicializácia DS18B20 v neblokujúcom režime + prvé okamžité meranie
  sensors.begin();
  sensors.setWaitForConversion(false);
  sensors.requestTemperatures();
  tempConvPending = true;
  lastTempStartMs = millis();

  // Prvá NTP synchronizácia (s timeoutom, neblokuje navždy)
  syncTimeIfNeeded(true);
}

void loop() {
  // 1. Pravidelná NTP synchronizácia raz za 24 hodín (len v stave NORMAL)
  if (currentState == NORMAL) {
    syncTimeIfNeeded(false);
  }

  // 2. Neblokujúce meranie DS18B20 a riadenie relé (funguje aj počas menu)
  updateTemperatureNonBlocking();

  // 3. Získanie aktuálneho času s krátkym timeoutom 20 ms (neblokuje 5 s!)
  struct tm timeinfo;
  const bool hasTime = getLocalTime(&timeinfo, 20);

  // 4. Výpočet cieľovej teploty z harmonogramu
  static int lastCalcMin = -1;
  bool forceRecalc = false;

  // REZIM ODCHOD: pri zmene prepínača okamžite prepočítame cieľ, relé aj displej
  if (updateAwaySwitch()) {
    forceRecalc = true;
    lastCalcMin = -1;
  }

  if (currentState == NORMAL) {
    // Vstup do menu tlačidlom SET
    if (pollButton(btnSet)) {
      currentState = MENU_DAY_SELECT;
      blinkOn = true;
      lastBlinkMs = millis();
      drawMenuScreen();
      return;
    }
    // Vyčítame prípadné hrany ostatných tlačidiel, aby sa nepreniesli do menu
    pollButton(btnPlus);
    pollButton(btnMinus);
    pollButton(btnEnter);
  } else {
    // V režime menu spracujeme tlačidlá a okamžite prekreslíme obrazovku
    if (handleMenuButtons()) {
      forceRecalc = true;   // OPRAVA: hneď po uložení prepočítame targetTemp a relé
    }
  }

  if (awayMode) {
    // REZIM ODCHOD: týždenný program sa úplne ignoruje, cieľ je natvrdo 16 °C.
    // controlRelay() zachováva hysterézu ±0,5 °C aj bezpečnostné vypnutie
    // pri poruche DS18B20.
    if (forceRecalc || targetTemp != AWAY_TEMP) {
      targetTemp = AWAY_TEMP;
      controlRelay();
    }
  } else if (hasTime) {
    const int dayIdx = tmWdayToDayIndex(timeinfo.tm_wday);
    const int minAkt = timeinfo.tm_hour * 60 + timeinfo.tm_min;
    if (forceRecalc || minAkt != lastCalcMin) {
      targetTemp  = getTargetTemp(dayIdx, minAkt);
      lastCalcMin = minAkt;
      controlRelay();
    }
  }

  // 5. Plynulé prekreslenie OLED bez blokovania tlačidiel (každých 250 ms)
  const unsigned long now = millis();
  if ((now - lastDisplayMs) >= DISPLAY_REFRESH_MS || forceRecalc) {
    lastDisplayMs = now;
    if (currentState == NORMAL) {
      drawNormalScreen(timeinfo, hasTime);
    } else {
      drawMenuScreen();
    }
  }

  // Krátka pauza 10 ms pre úsporu CPU (namiesto 1 s light sleep, ktorý blokoval
  // reakciu na tlačidlá a mohol zhodiť výstup relé).
  delay(10);
}
