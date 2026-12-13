/*
 * ReefLight — pont Wi-Fi ⇄ Bluetooth pour rampe alpheus (contrôleur ETHER, module RN41).
 *
 * Le pont se connecte à la rampe en Bluetooth classique (SPP) et ouvre un port TCP sur
 * le Wi-Fi de la maison. Les trames Modbus RTU passent telles quelles dans les deux sens :
 * toute l'intelligence reste dans l'app (Android, iOS…).
 *
 * Installation sans Arduino : branche l'ESP32 en USB et ouvre la page d'installation du pont
 * (Chrome ou Edge, sur ordinateur) ; elle envoie le programme en un clic.
 *
 * Première mise en route (rien à modifier dans ce fichier) :
 *   1. Le pont crée un réseau Wi-Fi « ReefLight-Pont-XXXX ». Connecte ton téléphone dessus :
 *      la page de configuration s'ouvre toute seule sur Android (iPhone, iPad : http://192.168.4.1).
 *   2. Choisis ton Wi-Fi, tape son mot de passe, choisis ta rampe (bouton « Chercher »).
 *   3. Le pont redémarre, rejoint ton Wi-Fi et se connecte à la rampe.
 * Pour reconfigurer : appui long (5 s) sur le bouton BOOT, ou lien « Configuration » de la page d'état.
 * Remise à zéro (Wi-Fi, rampe et mot de passe de mise à jour effacés, programme conservé) :
 * lien « Réinitialiser » de la page d'état, ou POST /api/reset.
 * L'app ReefLight sait aussi configurer le pont (« Ajouter un pont ») grâce aux adresses /api/… :
 * réponses en texte simple, une ligne par élément, champs séparés par des tabulations.
 *
 * Carte : ESP32 « classique » (ESP32-WROOM-32, ESP32-PICO-D4…). PAS d'ESP32-S2/S3/C3/C6.
 * Arduino IDE : carte « ESP32 Dev Module », paquet esp32 d'Espressif 3.x,
 * Outils → Partition Scheme → « Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS) »
 * (deux emplacements de programme, pour la mise à jour par Wi-Fi ; le Wi-Fi et la rampe
 * enregistrés sont conservés en venant de « Huge APP »).
 *
 * Mise à jour par Wi-Fi (OTA) : le pont apparaît comme port réseau « reeflight » dans
 * l'Arduino IDE. Le mot de passe est propre à chaque pont : tiré au hasard au premier démarrage,
 * affiché sur la page d'état (le programme est public, un mot de passe commun ne protégerait rien).
 * Pendant l'envoi, la rampe est libérée (aucune trame ne lui est envoyée) ; le pont redémarre
 * ensuite avec le nouveau programme.
 *
 * Fiabilité : chien de garde (programme bloqué plus de 30 s → redémarrage), redémarrage
 * si le Wi-Fi reste perdu 10 min, et raison du dernier démarrage sur la page d'état.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "BluetoothSerial.h"
#include <esp_mac.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <ArduinoOTA.h>
// Mise à jour ArduinoOTA (port 3232, mot de passe du pont) : pour les essais de développement
// seulement. Désactivée dans les versions publiées : sinon, avec le mot de passe affiché sur la
// page d'état, n'importe qui sur le réseau contournerait la signature des mises à jour.
#define DEV_ARDUINO_OTA 0
#include <Update.h>
#include "public_key.h"  // clé publique de signature des mises à jour (build_opt.h : -DUPDATE_SIGN)

#if !defined(CONFIG_BT_SPP_ENABLED)
#error "Cette carte n'a pas de Bluetooth classique : il faut un ESP32 classique (WROOM-32), pas un S2/S3/C3/C6."
#endif

// ======================= Réglages fixes =======================
const char *DEFAULT_RAMP_PIN = "91230";  // code de jumelage alpheus (manuel ETHER)
const char *HOSTNAME = "reeflight";      // → reeflight.local
const uint16_t BRIDGE_PORT = 5020;       // port TCP utilisé par l'app
const int LED_PIN = 2;                   // LED bleue de la plupart des cartes ESP32 (-1 : aucune)
const bool LED_ACTIVE_HIGH = true;
const int BUTTON_PIN = 0;                // BOOT : court = libérer/reprendre la rampe, long (5 s) = configuration
const unsigned long SETUP_IDLE_MS = 600000;   // réseau de configuration sans personne depuis 10 min (Wi-Fi OK) : fermé
const unsigned long WIFI_GIVE_UP_MS = 30000;  // sans Wi-Fi au bout de 30 s : réseau de configuration
const unsigned long WIFI_RESTART_MS = 120000; // Wi-Fi perdu depuis 2 min (personne sur le réseau du pont) : redémarrage
const uint32_t WATCHDOG_MS = 15000;      // programme bloqué plus de 15 s : redémarrage (connexion BT : ~10 s au plus)
const uint32_t LOW_HEAP_BYTES = 8000;    // mémoire libre sous ce seuil…
const unsigned long LOW_HEAP_MS = 20000; // …pendant 20 s : redémarrage (le Wi-Fi ne marche plus sans mémoire)
const char *FIRMWARE_VERSION = "11";      // affichée sur la page d'état : vérifie qu'une mise à jour est passée
const int API_VERSION = 4;               // version des adresses /api/… lues par l'app (4 : /api/update)
// ===============================================================

BluetoothSerial SerialBT;
WiFiServer bridgeServer(BRIDGE_PORT);
WiFiClient appClient;
WebServer web(80);
DNSServer dns;
Preferences prefs;

// Configuration enregistrée (mémoire non volatile de l'ESP32)
String wifiSsid, wifiPass, rampAddress, rampPin;
String otaPassword;              // mot de passe de mise à jour par Wi-Fi, propre à ce pont

bool setupMode = false;          // mode configuration (réseau « ReefLight-Pont-XXXX »)
bool setupApOpen = false;        // réseau du pont ouvert (après la recherche des Wi-Fi)
unsigned long setupStartedAt = 0, setupIdleSince = 0;
String setupApName;              // « ReefLight-Pont-XXXX » (XXXX : fin de l'adresse MAC)
bool rampConnected = false;
bool btScanning = false;
unsigned long nextRampAttempt = 0;
unsigned long releasedUntil = 0;
unsigned long restartAt = 0;
uint32_t bytesToRamp = 0, bytesFromRamp = 0, rampConnections = 0;
String lastEvent = "Démarrage";
String pendingMessage;
String wifiList;                 // dernière recherche des réseaux Wi-Fi (voir handleApiWifi)
String bootReason;               // pourquoi le pont a (re)démarré, affiché sur la page d'état
String restartWhy;               // raison du redémarrage programmé par restartAt
uint32_t wifiLosses = 0;
bool otaRunning = false;

uint8_t buf[512];

// Appareil Bluetooth trouvé par une recherche (déclaré ici pour les prototypes générés par Arduino).
struct FoundDevice {
  String name, address;
  bool likely;  // rampe alpheus probable
};

// Derniers événements et mémoire libre, gardés en RAM « RTC » : ils survivent à un redémarrage
// (plantage, chien de garde, ESP.restart) mais pas à une coupure de courant.
RTC_NOINIT_ATTR char rtcTrail[512];
RTC_NOINIT_ATTR uint32_t rtcMagic;
const uint32_t RTC_MAGIC = 0x52454546;  // « REEF » : contenu valide
String previousTrail;                    // événements d'avant le dernier redémarrage

void rememberEvent(const String &msg) {
  if (rtcMagic != RTC_MAGIC) {
    rtcTrail[0] = 0;
    rtcMagic = RTC_MAGIC;
  }
  String line = uptimeShort() + " " + msg + " (" + String(ESP.getFreeHeap() / 1024) + " Ko)\n";
  String all = String(rtcTrail) + line;
  if (all.length() >= sizeof(rtcTrail)) all = all.substring(all.length() - sizeof(rtcTrail) + 1);
  strncpy(rtcTrail, all.c_str(), sizeof(rtcTrail) - 1);
  rtcTrail[sizeof(rtcTrail) - 1] = 0;
}

/** Les [count] derniers événements depuis le démarrage (portée, échecs de connexion…). */
String recentEvents(int count) {
  String all = rtcMagic == RTC_MAGIC ? String(rtcTrail) : String("");
  all.trim();
  int start = all.length();
  for (int n = 0; n < count; n++) {
    int nl = start > 0 ? all.lastIndexOf('\n', start - 1) : -1;
    if (nl < 0) { start = 0; break; }
    start = nl;
  }
  String out = all.substring(start);
  out.trim();
  return out.length() ? out : String("(rien)");
}

// ---------- Utilitaires ----------
String uptimeShort() {
  unsigned long s = millis() / 1000;
  char out[16];
  snprintf(out, sizeof(out), "%lu:%02lu", s / 60, s % 60);
  return out;
}

void logEvent(const String &msg) {
  lastEvent = msg;
  Serial.println("[pont] " + msg);
  rememberEvent(msg);
}

bool isReleased() { return releasedUntil != 0 && (long)(millis() - releasedUntil) < 0; }

String htmlEscape(const String &s) {
  String out;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '<') out += "&lt;";
    else if (c == '>') out += "&gt;";
    else if (c == '&') out += "&amp;";
    else if (c == '"') out += "&quot;";
    else if (c == '\'') out += "&#39;";
    else out += c;
  }
  return out;
}

uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

void setLed(bool on) {
  if (LED_PIN < 0) return;
  digitalWrite(LED_PIN, (on == LED_ACTIVE_HIGH) ? HIGH : LOW);
}

// LED : fixe = rampe connectée · lent = Wi-Fi OK sans rampe · rapide = pas de Wi-Fi ·
// double éclat = configuration en attente · éclats brefs = rampe libérée pour ETHER.
void updateLed() {
  unsigned long t = millis();
  bool on;
  if (setupMode) { unsigned long p = t % 1500; on = p < 100 || (p > 250 && p < 350); }
  else if (isReleased()) on = (t % 2000) < 100;
  else if (WiFi.status() != WL_CONNECTED) on = (t % 300) < 150;
  else if (!rampConnected) on = (t % 1500) < 750;
  else on = true;
  setLed(on);
}

// ---------- Redémarrages ----------
// Redémarrage voulu par le programme : la raison est notée pour la page d'état du démarrage suivant.
void restartWith(const String &why) {
  logEvent("Redémarrage : " + why);
  prefs.begin("reeflight", false);
  prefs.putString("why", why);
  prefs.end();
  delay(100);
  ESP.restart();
}

// Raison du démarrage : celle notée par restartWith, sinon celle de la puce.
String readBootReason() {
  prefs.begin("reeflight", false);
  String why = prefs.getString("why", "");
  if (why.length()) prefs.remove("why");
  prefs.end();
  esp_reset_reason_t r = esp_reset_reason();
  if (why.length() && r == ESP_RST_SW) return why;
  switch (r) {
    case ESP_RST_POWERON: return "mise sous tension";
    case ESP_RST_EXT: return "bouton EN (reset)";
    case ESP_RST_SW: return "redémarrage demandé";
    case ESP_RST_PANIC: return "plantage du programme";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "programme bloqué (chien de garde)";
    case ESP_RST_BROWNOUT: return "alimentation trop faible (câble ou chargeur ?)";
    case ESP_RST_DEEPSLEEP: return "réveil";
    default: return "inconnue (" + String((int)r) + ")";
  }
}

// ---------- Configuration enregistrée ----------
void loadConfig() {
  prefs.begin("reeflight", true);
  wifiSsid = prefs.getString("ssid", "");
  wifiPass = prefs.getString("pass", "");
  rampAddress = prefs.getString("ramp", "");
  rampPin = prefs.getString("pin", DEFAULT_RAMP_PIN);
  otaPassword = prefs.getString("ota", "");
  prefs.end();
}

// Mot de passe de mise à jour par Wi-Fi : tiré au hasard une fois pour toutes (après le
// démarrage de la radio, pour que esp_random() soit vraiment aléatoire), puis enregistré.
void ensureOtaPassword() {
  if (otaPassword.length()) return;
  const char *chars = "abcdefghjkmnpqrstuvwxyz23456789";  // sans i, l, o, 0, 1 : faciles à recopier
  const size_t n = strlen(chars);
  for (int i = 0; i < 10; i++) otaPassword += chars[esp_random() % n];
  prefs.begin("reeflight", false);
  prefs.putString("ota", otaPassword);
  prefs.end();
  logEvent("Mot de passe de mise à jour créé");
}

// Remise à zéro : Wi-Fi, rampe et mot de passe de mise à jour effacés ; le programme reste.
// Au redémarrage, le pont rouvre son réseau de configuration comme au premier jour.
void factoryReset(const String &from) {
  dropRamp();
  prefs.begin("reeflight", false);
  prefs.clear();
  prefs.end();
  restartWhy = "remise à zéro (" + from + ")";
  restartAt = millis() + 2000;
}

void saveConfig() {
  prefs.begin("reeflight", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  prefs.putString("ramp", rampAddress);
  prefs.putString("pin", rampPin);
  prefs.end();
}

// ---------- Réseau de configuration (point d'accès + portail captif) ----------
String scanWifi() { return scanResults(WiFi.scanNetworks()); }

// Réseaux trouvés par la dernière recherche (n résultats) : « puissance ⇥ nom », sans doublon.
String scanResults(int n) {
  String out;
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;
    bool dup = false;
    for (int j = 0; j < i && !dup; j++) dup = WiFi.SSID(j) == s;
    if (!dup) out += String(WiFi.RSSI(i)) + "\t" + oneLine(s) + "\n";
  }
  WiFi.scanDelete();
  return out;
}

// Mode configuration en deux temps : la LED passe tout de suite au double éclat et les réseaux
// Wi-Fi sont cherchés en arrière-plan (quelques secondes) ; le réseau du pont s'ouvre ensuite
// (openSetupAp, depuis loop). Avant, la recherche bloquait le pont LED figée, et on croyait
// devoir rappuyer sur BOOT (ce qui libérait la rampe).
void startSetupMode() {
  if (setupMode) return;
  setupMode = true;
  setupApOpen = false;
  setupStartedAt = millis();
  setupIdleSince = millis();
  dropRamp();
  WiFi.mode(WIFI_AP_STA);  // garde la tentative de connexion à la box en parallèle
  WiFi.scanNetworks(true); // avant l'ouverture du réseau du pont (voir handleApiWifi)
  logEvent("Configuration : recherche des réseaux Wi-Fi…");
}

void openSetupAp(int found) {
  wifiList = found > 0 ? scanResults(found) : "";
  if (found <= 0) WiFi.scanDelete();
  setupApOpen = true;
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(setupApName.c_str());
  // Pas de Bluetooth pendant la configuration (dropRamp plus haut, connectRamp en pause) : il
  // partage l'antenne avec le Wi-Fi, et ses tentatives de connexion (jusqu'à 10 s) empêchaient
  // le téléphone de rejoindre le réseau du pont.
  dns.start(53, "*", WiFi.softAPIP());  // toutes les adresses → la page de configuration
  logEvent("Configuration : connecte-toi au Wi-Fi « " + setupApName + " »");
}

void stopSetupMode() {
  if (!setupMode) return;
  nextRampAttempt = 0;
  if (setupApOpen) {
    dns.stop();
    WiFi.softAPdisconnect(true);
  } else {
    WiFi.scanDelete();
  }
  setupApOpen = false;
  WiFi.mode(WIFI_STA);
  setupMode = false;
  logEvent("Réseau de configuration fermé");
}

// ---------- Bluetooth ----------
// Méthodes de connexion essayées à tour de rôle (comme l'app Android) : certains
// modules RN41 ne répondent pas à la recherche de service (SDP) ou refusent la sécurité.
struct ConnectMethod {
  const char *label;
  int channel;            // 0 = recherche du service SPP (SDP), sinon canal RFCOMM direct
  esp_spp_sec_t security;
};
const ConnectMethod METHODS[] = {
  {"canal 1 direct, sécurisé", 1, ESP_SPP_SEC_AUTHENTICATE | ESP_SPP_SEC_ENCRYPT},
  {"recherche du service, sécurisé", 0, ESP_SPP_SEC_AUTHENTICATE | ESP_SPP_SEC_ENCRYPT},
  {"canal 1 direct, sans sécurité", 1, ESP_SPP_SEC_NONE},
  {"recherche du service, sans sécurité", 0, ESP_SPP_SEC_NONE},
};
const int METHOD_COUNT = sizeof(METHODS) / sizeof(METHODS[0]);
int methodIndex = 0;       // méthode à essayer ; on garde celle qui a marché
int goodMethod = -1;       // dernière méthode qui a marché (-1 : aucune encore)
int failedInCycle = 0;     // échecs d'affilée depuis le dernier succès ou la dernière pause
uint8_t rampMac[6];

bool parseMac(const String &text, uint8_t out[6]) {
  unsigned int v[6];
  if (sscanf(text.c_str(), "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
  for (int i = 0; i < 6; i++) out[i] = (uint8_t)v[i];
  return true;
}

void connectRamp() {
  if (rampConnected || btScanning || setupMode || isReleased() || rampAddress.length() == 0) return;
  if ((long)(millis() - nextRampAttempt) < 0) return;
  if (!parseMac(rampAddress, rampMac)) {
    logEvent("Adresse de rampe invalide : " + rampAddress);
    nextRampAttempt = millis() + 60000;
    return;
  }
  const ConnectMethod &m = METHODS[methodIndex];
  logEvent("Connexion à la rampe " + rampAddress + " (" + m.label + ")…");
  unsigned long t0 = millis();
  // Bloquant jusqu'à ~10 s.
  bool ok = SerialBT.connect(rampMac, m.channel, m.security);
  if (ok) {
    rampConnected = true;
    rampConnections++;
    goodMethod = methodIndex;
    failedInCycle = 0;
    logEvent("Rampe connectée (" + String(m.label) + ", " + String(millis() - t0) + " ms)");
  } else {
    logEvent("Échec (" + String(m.label) + ", " + String(millis() - t0) + " ms)");
    methodIndex = (methodIndex + 1) % METHOD_COUNT;
    // Méthode suivante tout de suite ; pause de 15 s après un tour complet (4 échecs d'affilée).
    failedInCycle++;
    bool fullCycle = failedInCycle >= METHOD_COUNT;
    if (fullCycle) failedInCycle = 0;
    nextRampAttempt = millis() + (fullCycle ? 15000 : 1000);
  }
}

void checkRamp() {
  if (rampConnected && !SerialBT.connected()) {
    rampConnected = false;
    nextRampAttempt = millis() + 3000;
    failedInCycle = 0;
    logEvent("Liaison Bluetooth perdue");
  }
}

void dropRamp() {
  if (appClient && appClient.connected()) appClient.stop();
  if (rampConnected) {
    SerialBT.disconnect();
    rampConnected = false;
  }
}

void releaseRamp(unsigned long minutes) {
  releasedUntil = millis() + minutes * 60000UL;
  if (releasedUntil == 0) releasedUntil = 1;
  dropRamp();
  logEvent("Rampe libérée pour " + String(minutes) + " min (ETHER peut s'y connecter)");
}

void resumeRamp() {
  bool wasReleased = releasedUntil != 0;
  releasedUntil = 0;
  // Reprise demandée (app ou bouton) : tout de suite, sans la pause de 15 s.
  nextRampAttempt = 0;
  // On ne recommence par la méthode qui a marché que si la rampe était libérée : répétée pendant
  // les essais (ancienne app, toutes les 8 s), la remise à zéro empêchait d'essayer les autres.
  if (!wasReleased && failedInCycle > 0) return;
  failedInCycle = 0;
  if (goodMethod >= 0) methodIndex = goodMethod;
  logEvent("Reprise de la liaison avec la rampe");
}

// ---------- Relais TCP ⇄ Bluetooth ----------
void pumpBridge() {
  if (bridgeServer.hasClient()) {
    WiFiClient incoming = bridgeServer.accept();
    if (appClient && appClient.connected()) {
      appClient.stop();
      logEvent("Nouvelle app connectée (la précédente est déconnectée)");
    } else {
      logEvent("App connectée depuis " + incoming.remoteIP().toString());
    }
    appClient = incoming;
    appClient.setNoDelay(true);
    while (SerialBT.available()) SerialBT.read();
  }

  bool clientUp = appClient && appClient.connected();

  if (clientUp) {
    int n = appClient.available();
    if (n > 0) {
      n = appClient.read(buf, min(n, (int)sizeof(buf)));
      if (n > 0 && rampConnected) {
        SerialBT.write(buf, n);
        bytesToRamp += n;
      }
    }
  }

  if (SerialBT.available() > 0) {
    int k = 0;
    while (k < (int)sizeof(buf) && SerialBT.available()) buf[k++] = SerialBT.read();
    bytesFromRamp += k;
    if (clientUp) appClient.write(buf, k);
  }
}

// ---------- Test depuis la page web ----------
String testRamp() {
  if (!rampConnected) return "❌ La rampe n'est pas connectée.";
  if (appClient && appClient.connected()) return "⏸ Une app est connectée : test inutile (et il la perturberait).";
  const uint8_t req[] = {0x01, 0x03, 0x07, 0xD0, 0x00, 0x1D, 0x85, 0x4E};
  while (SerialBT.available()) SerialBT.read();
  SerialBT.write(req, sizeof(req));
  const int expected = 5 + 29 * 2;
  int n = 0;
  unsigned long deadline = millis() + 1500;
  while (n < expected && (long)(millis() - deadline) < 0) {
    while (SerialBT.available() && n < (int)sizeof(buf)) buf[n++] = SerialBT.read();
    delay(2);
  }
  if (n < expected) return "❌ Réponse incomplète (" + String(n) + " octets sur " + String(expected) + ").";
  uint16_t crc = crc16(buf, expected - 2);
  bool ok = buf[expected - 2] == (crc & 0xFF) && buf[expected - 1] == (crc >> 8);
  return ok ? "✅ La rampe répond : " + String(n) + " octets, CRC correct." : "⚠️ Réponse reçue mais CRC incorrect.";
}

// ---------- Pages web ----------
const char *PAGE_HEAD =
  "<!doctype html><html lang=fr><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
  "<title>Pont ReefLight</title><style>"
  "body{font-family:system-ui,sans-serif;background:#041821;color:#E3F6F4;margin:0;padding:20px;max-width:560px}"
  "h1{color:#3BE0C9;font-size:1.6em}h2{font-size:1.15em;margin-top:1.6em}td{padding:6px 12px 6px 0}td:first-child{color:#8FB5BE}"
  "a.b,button{display:inline-block;margin:6px 8px 6px 0;padding:11px 18px;border-radius:999px;border:0;background:#0E4F4A;color:#B8F5EA;text-decoration:none;font-size:1em}"
  "button.p{background:#3BE0C9;color:#00332D;font-weight:600}"
  "input,select{width:100%;box-sizing:border-box;padding:11px;border-radius:12px;border:1px solid #1B4A5A;background:#0B2D3C;color:#E3F6F4;font-size:1em;margin:4px 0 12px}"
  "label{color:#8FB5BE}.msg{background:#0B2D3C;border-radius:16px;padding:12px 16px;margin:12px 0}.r{margin:8px 0}"
  "</style></head><body>";

String uptime() {
  unsigned long s = millis() / 1000;
  char out[32];
  snprintf(out, sizeof(out), "%lu j %02lu:%02lu:%02lu", s / 86400, (s / 3600) % 24, (s / 60) % 60, s % 60);
  return out;
}

void handleRoot() {
  // Téléphone connecté au réseau de configuration : directement le formulaire.
  if (setupMode && web.client().localIP() == WiFi.softAPIP()) {
    web.sendHeader("Location", "http://192.168.4.1/setup");
    web.send(302);
    return;
  }
  String rampState = rampAddress.length() == 0 ? "aucune rampe choisie (voir Configuration)"
                   : isReleased() ? "libérée pour ETHER (encore " + String((releasedUntil - millis()) / 60000 + 1) + " min)"
                   : rampConnected ? "connectée ✅" : "non connectée ❌";
  String appState = (appClient && appClient.connected()) ? "connectée (" + appClient.remoteIP().toString() + ")" : "aucune";
  String html = PAGE_HEAD;
  html += "<h1>Pont ReefLight</h1>";
  if (pendingMessage.length()) {
    html += "<div class=msg>" + pendingMessage + "</div>";
    pendingMessage = "";
  }
  html += "<table>"
          "<tr><td>Rampe</td><td>" + rampState + "</td></tr>"
          "<tr><td>App</td><td>" + appState + "</td></tr>"
          "<tr><td>Wi-Fi</td><td>" + htmlEscape(wifiSsid) + " (" + String(WiFi.RSSI()) + " dBm)</td></tr>"
          "<tr><td>Adresse</td><td>" + WiFi.localIP().toString() + ", port " + String(BRIDGE_PORT) + "</td></tr>"
          "<tr><td>Échanges</td><td>" + String(bytesToRamp) + " octets envoyés, " + String(bytesFromRamp) + " reçus</td></tr>"
          "<tr><td>Connexions rampe</td><td>" + String(rampConnections) + "</td></tr>"
          "<tr><td>Allumé depuis</td><td>" + uptime() + "</td></tr>"
          "<tr><td>Dernier démarrage</td><td>" + htmlEscape(bootReason) + "</td></tr>"
          "<tr><td>Wi-Fi perdu</td><td>" + String(wifiLosses) + " fois depuis le démarrage</td></tr>"
          "<tr><td>Mémoire libre</td><td>" + String(ESP.getFreeHeap() / 1024) + " Ko (au plus bas : " +
          String(ESP.getMinFreeHeap() / 1024) + " Ko)</td></tr>"
          "<tr><td>Programme</td><td>version " + String(FIRMWARE_VERSION) + "</td></tr>" +
          (DEV_ARDUINO_OTA ? "<tr><td>Mot de passe de mise à jour</td><td><code>" + otaPassword + "</code></td></tr>" : String("")) +
          "<tr><td>Avant le redémarrage</td><td><pre style='white-space:pre-wrap;margin:0'>" +
          (previousTrail.length() ? htmlEscape(previousTrail) : String("(rien : mise sous tension)")) + "</pre></td></tr>"
          "<tr><td>Dernier événement</td><td>" + htmlEscape(lastEvent) + "</td></tr>"
          "<tr><td>Derniers événements</td><td><pre style='white-space:pre-wrap;margin:0'>" +
          htmlEscape(recentEvents(10)) + "</pre></td></tr></table>"
          "<p><a class=b href='/test'>Tester la rampe</a>";
  html += isReleased() ? "<a class=b href='/resume'>Reprendre la rampe</a>"
                       : "<a class=b href='/release'>Libérer 10 min pour ETHER</a>";
  html += "<a class=b href='/setup'>Configuration</a><a class=b href='/'>Actualiser</a>"
          "<a class=b href='/reset'>Réinitialiser</a></p></body></html>";
  web.send(200, "text/html; charset=utf-8", html);
}

// Remise à zéro depuis la page web : confirmation d'abord (GET), puis effacement (POST).
void handleResetPage() {
  String html = PAGE_HEAD;
  html += "<h1>Réinitialiser le pont ?</h1><div class=msg>Le Wi-Fi, la rampe choisie et le mot de passe "
          "de mise à jour seront effacés. Le programme reste installé. Le pont redémarre et rouvre son "
          "réseau « " + setupApName + " » pour une nouvelle configuration.</div>"
          "<form method=post action='/reset'><button class=p type=submit>Oui, tout effacer</button>"
          "<a class=b href='/'>Annuler</a></form></body></html>";
  web.send(200, "text/html; charset=utf-8", html);
}

void handleResetDo() {
  String html = PAGE_HEAD;
  html += "<h1>C'est effacé</h1><div class=msg>Le pont redémarre. Dans une minute, connecte-toi au Wi-Fi « " +
          setupApName + " » pour le configurer à nouveau.</div></body></html>";
  web.send(200, "text/html; charset=utf-8", html);
  factoryReset("page web");
}

// Formulaire : Wi-Fi de la maison et rampe. Les rampes trouvées par /scanramps sont proposées.
void sendSetupPage(const String &rampChoices) {
  String html = PAGE_HEAD;
  html += "<h1>Configurer le pont</h1>";
  if (pendingMessage.length()) {
    html += "<div class=msg>" + pendingMessage + "</div>";
    pendingMessage = "";
  }
  html += "<form method=post action='/save'><h2>1. Ton Wi-Fi</h2>";
  int n = WiFi.scanNetworks();
  html += "<label>Réseau</label><select name=ssid>";
  bool currentListed = false;
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;
    bool sel = s == wifiSsid;
    currentListed |= sel;
    html += "<option value=\"" + htmlEscape(s) + "\"" + (sel ? " selected" : "") + ">" + htmlEscape(s) +
            " (" + String(WiFi.RSSI(i)) + " dBm)</option>";
  }
  if (wifiSsid.length() && !currentListed) html += "<option selected>" + htmlEscape(wifiSsid) + "</option>";
  html += "</select>";
  WiFi.scanDelete();
  html += "<label>…ou nom saisi (réseau masqué)</label><input name=ssid2 autocomplete=off>"
          "<label>Mot de passe" + String(wifiPass.length() ? " (laisser vide pour garder l'actuel)" : "") +
          "</label><input name=pass type=password autocomplete=off>";
  html += "<h2>2. Ta rampe</h2>";
  if (rampChoices.length()) html += rampChoices;
  html += "<label>Adresse Bluetooth de la rampe</label><input name=ramp value=\"" + htmlEscape(rampAddress) +
          "\" placeholder='00:0B:CE:xx:xx:xx'>"
          "<label>Code de jumelage</label><input name=pin value=\"" + htmlEscape(rampPin) + "\">"
          "<p><button class=p type=submit>Enregistrer et redémarrer</button></p></form>"
          "<p><a class=b href='/scanramps'>Chercher les rampes autour (10 s)</a></p></body></html>";
  web.send(200, "text/html; charset=utf-8", html);
}

// Appareils Bluetooth trouvés autour du pont (la liaison avec la rampe est coupée pendant 10 s).
int scanRamps(FoundDevice *out, int max) {
  dropRamp();
  btScanning = true;
  logEvent("Recherche des rampes Bluetooth…");
  BTScanResults *results = SerialBT.discover(10000);
  int n = 0;
  if (results) {
    for (int i = 0; i < results->getCount() && n < max; i++) {
      BTAdvertisedDevice *d = results->getDevice(i);
      out[n].name = d->haveName() ? String(d->getName().c_str()) : String("(sans nom)");
      out[n].address = d->getAddress().toString(true);
      // La recherche rapide ne donne souvent pas le nom : on reconnaît aussi le début de
      // l'adresse du module Bluetooth des rampes alpheus (préfixe 00:0B:CE de leur module RN41).
      String addr = out[n].address;
      addr.toUpperCase();
      out[n].likely = out[n].name.indexOf("lpheus") >= 0 || out[n].name.indexOf("LPHEUS") >= 0 ||
                      addr.startsWith("00:0B:CE");
      if (!d->haveName() && out[n].likely) out[n].name = "Rampe alpheus (nom non transmis)";
      n++;
    }
  }
  btScanning = false;
  nextRampAttempt = millis() + 5000;
  logEvent("Recherche terminée (" + String(n) + " appareil(s))");
  return n;
}

void handleScanRamps() {
  FoundDevice found[20];
  int n = scanRamps(found, 20);
  String choices;
  bool checked = false;
  for (int i = 0; i < n; i++) {
    choices += "<div class=r><label><input type=radio name=rampPick value='" + found[i].address + "'" +
               (found[i].likely && !checked ? " checked" : "") + " style='width:auto'> " + htmlEscape(found[i].name) +
               " (" + found[i].address + ")" + (found[i].likely ? " ⭐" : "") + "</label></div>";
    checked |= found[i].likely;
  }
  pendingMessage = n ? "Choisis ta rampe (⭐ = rampe alpheus probable), puis Enregistrer."
                     : "Aucun appareil trouvé. Vérifie que la rampe est allumée et que ni ETHER ni le téléphone n'y sont connectés.";
  sendSetupPage(choices);
}

void handleSave() {
  String ssid = web.arg("ssid2");
  ssid.trim();
  if (ssid.length() == 0) ssid = web.arg("ssid");
  String pass = web.arg("pass");
  String ramp = web.hasArg("rampPick") ? web.arg("rampPick") : web.arg("ramp");
  ramp.trim();
  ramp.toUpperCase();
  String pin = web.arg("pin");
  pin.trim();
  if (ssid.length() == 0) {
    pendingMessage = "Choisis un réseau Wi-Fi.";
    sendSetupPage("");
    return;
  }
  if (ssid != wifiSsid || pass.length()) wifiPass = pass;
  wifiSsid = ssid;
  rampAddress = ramp;
  if (pin.length()) rampPin = pin;
  saveConfig();
  String html = PAGE_HEAD;
  html += "<h1>C'est enregistré 👍</h1><div class=msg>Le pont redémarre et rejoint « " + htmlEscape(wifiSsid) +
          " ». Reconnecte ton téléphone à ton Wi-Fi habituel, puis ouvre l'app ReefLight "
          "(ou http://reeflight.local).</div><p>Si la LED clignote en double éclat dans une minute, "
          "le mot de passe Wi-Fi était faux : reconnecte-toi au réseau du pont pour corriger.</p></body></html>";
  web.send(200, "text/html; charset=utf-8", html);
  restartWhy = "nouvelle configuration (page web)";
  restartAt = millis() + 2000;
}

void redirectWith(const String &msg) {
  pendingMessage = msg;
  web.sendHeader("Location", "/");
  web.send(303);
}

// Pages que les téléphones testent pour détecter un portail captif → formulaire.
void captiveRedirect() {
  if (setupMode) {
    web.sendHeader("Location", "http://192.168.4.1/setup");
    web.send(302);
  } else {
    web.send(404, "text/plain", "Introuvable");
  }
}

// ---------- Adresses pour l'app ReefLight (« Ajouter un pont ») ----------
void sendText(int code, const String &text) { web.send(code, "text/plain; charset=utf-8", text); }

String oneLine(String s) {  // une valeur ne doit pas casser le format ligne / tabulation
  s.replace("\t", " ");
  s.replace("\n", " ");
  s.replace("\r", " ");
  return s;
}

// État du pont : une ligne « clé=valeur » par information.
// POST /api/update?size=…&md5=… (formulaire multipart, champ « firmware ») : nouveau programme
// envoyé par l'app, qui l'a téléchargé depuis la page officielle. Il doit être SIGNÉ avec la clé
// privée du projet (ECDSA P-256, signature de 512 octets à la fin, tools/sign-release.sh) : le pont
// le refuse sinon, quel que soit l'expéditeur. Écrit dans l'autre emplacement, vérifié avant d'être
// activé, puis redémarrage ; réglages gardés.
UpdaterECDSAVerifier updateVerifier(PUBLIC_KEY, PUBLIC_KEY_LEN, HASH_SHA256);
bool updateOk = false;
String updateError;

void handleUpdateUpload() {
  HTTPUpload &up = web.upload();
  esp_task_wdt_reset();
  if (up.status == UPLOAD_FILE_START) {
    updateOk = false;
    updateError = "";
    logEvent("Mise à jour reçue de l'app…");
    dropRamp();
    // Le Bluetooth classique occupe l'essentiel de la mémoire : avec ~15 Ko libres, le Wi-Fi
    // manquait de tampons et l'envoi de 1,7 Mo se coupait en route (v8). On l'arrête pendant la
    // mise à jour ; le pont redémarre de toute façon à la fin (réussite ou échec).
    SerialBT.end();
    delay(500);  // le Bluetooth rend sa mémoire en tâche de fond
    logEvent("Bluetooth arrêté pour la mise à jour");
    String md5 = web.arg("md5");
    size_t size = (size_t)web.arg("size").toInt();
    if (size == 0) {
      updateError = "taille manquante";
      return;
    }
    if (!Update.installSignature(&updateVerifier)) {
      updateError = "vérification de signature indisponible";
      return;
    }
    if (!Update.begin(size, U_FLASH)) {
      // Sans code d'erreur (« No Error ») : la mémoire tampon n'a pas pu être obtenue.
      updateError = Update.getError() ? String(Update.errorString())
                                      : "mémoire insuffisante (" + String(ESP.getFreeHeap()) + " octets libres)";
      return;
    }
    if (md5.length() == 32) Update.setMD5(md5.c_str());
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (updateError.length() == 0 && Update.write(up.buf, up.currentSize) != up.currentSize)
      updateError = Update.errorString();
  } else if (up.status == UPLOAD_FILE_END) {
    if (updateError.length() == 0) {
      if (Update.end()) updateOk = true;
      else updateError = Update.getError() == UPDATE_ERROR_SIGN ? String("signature invalide") : String(Update.errorString());
    } else {
      Update.abort();
    }
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    restartWith("Mise à jour interrompue (envoi coupé)");  // rallume le Bluetooth
  }
}

void handleUpdateDone() {
  if (updateOk) {
    sendText(200, "ok\n");
    delay(300);
    restartWith("Mise à jour installée depuis l'app");
  } else {
    sendText(400, "Mise à jour refusée : " + updateError + "\n");
    delay(300);
    restartWith("Mise à jour refusée : " + updateError);  // rallume le Bluetooth
  }
}

void handleApiInfo() {
  String out;
  out += "api=" + String(API_VERSION) + "\n";
  out += "name=" + setupApName + "\n";
  out += "setup=" + String(setupMode ? 1 : 0) + "\n";
  out += "ssid=" + oneLine(wifiSsid) + "\n";
  out += "wifi=" + String(WiFi.status() == WL_CONNECTED ? 1 : 0) + "\n";
  out += "ip=" + WiFi.localIP().toString() + "\n";
  out += "host=" + String(HOSTNAME) + ".local\n";
  out += "port=" + String(BRIDGE_PORT) + "\n";
  out += "ramp=" + rampAddress + "\n";
  out += "pin=" + oneLine(rampPin) + "\n";
  out += "rampConnected=" + String(rampConnected ? 1 : 0) + "\n";
  out += "released=" + String(isReleased() ? 1 : 0) + "\n";
  out += "event=" + oneLine(lastEvent) + "\n";
  out += "version=" + String(FIRMWARE_VERSION) + "\n";
  out += "boot=" + oneLine(bootReason) + "\n";
  out += "uptime=" + String(millis() / 1000) + "\n";
  out += "heap=" + String(ESP.getFreeHeap()) + "\n";
  out += "minHeap=" + String(ESP.getMinFreeHeap()) + "\n";
  sendText(200, out);
}

// Réseaux Wi-Fi visibles : « puissance (dBm) ⇥ nom », sans doublon. Liste faite à l'ouverture
// du réseau de configuration : une recherche pendant qu'un téléphone y est connecté fait changer
// la radio de canal, et la réponse se perd (« pas de réponse du pont »). ?refresh=1 : nouvelle recherche.
void handleApiWifi() {
  if (web.hasArg("refresh") || wifiList.length() == 0) wifiList = scanWifi();
  sendText(200, wifiList);
}

// Appareils Bluetooth autour (10 s) : « adresse ⇥ 1 si rampe alpheus probable ⇥ nom ».
void handleApiRamps() {
  FoundDevice found[20];
  int n = scanRamps(found, 20);
  String out;
  for (int i = 0; i < n; i++)
    out += found[i].address + "\t" + String(found[i].likely ? 1 : 0) + "\t" + oneLine(found[i].name) + "\n";
  sendText(200, out);
}

// Enregistre le Wi-Fi envoyé par l'app (ssid, pass ; ramp et pin facultatifs), puis redémarre.
// pass absent : on garde le mot de passe actuel (même réseau) ; ramp absent : on garde la rampe.
void handleApiConfig() {
  String ssid = web.arg("ssid");
  ssid.trim();
  String ramp = web.arg("ramp");
  ramp.trim();
  ramp.toUpperCase();
  String pin = web.arg("pin");
  pin.trim();
  uint8_t mac[6];
  if (ssid.length() == 0) return sendText(400, "Nom du réseau Wi-Fi manquant");
  if (ramp.length() && !parseMac(ramp, mac)) return sendText(400, "Adresse de rampe invalide : " + ramp);
  if (web.hasArg("pass")) wifiPass = web.arg("pass");
  else if (ssid != wifiSsid) return sendText(400, "Mot de passe Wi-Fi manquant");
  wifiSsid = ssid;
  if (web.hasArg("ramp")) rampAddress = ramp;
  if (pin.length()) rampPin = pin;
  saveConfig();
  sendText(200, "ok\n");
  restartWhy = "nouvelle configuration (app)";
  restartAt = millis() + 2000;
}

// Change seulement la rampe (ramp, pin facultatif), sans redémarrer : le pont s'y connecte aussitôt.
void handleApiRamp() {
  String ramp = web.arg("ramp");
  ramp.trim();
  ramp.toUpperCase();
  String pin = web.arg("pin");
  pin.trim();
  uint8_t mac[6];
  if (ramp.length() && !parseMac(ramp, mac)) return sendText(400, "Adresse de rampe invalide : " + ramp);
  bool pinChanged = pin.length() && pin != rampPin;
  dropRamp();
  rampAddress = ramp;
  if (pin.length()) rampPin = pin;
  saveConfig();
  if (pinChanged) SerialBT.setPin(rampPin.c_str(), rampPin.length());
  methodIndex = 0;
  goodMethod = -1;
  failedInCycle = 0;
  nextRampAttempt = 0;
  releasedUntil = 0;
  sendText(200, "ok\n");
  logEvent("Rampe choisie depuis l'app : " + (ramp.length() ? ramp : String("aucune")));
}

// Remise à zéro demandée par l'app (Wi-Fi, rampe, mot de passe de mise à jour), puis redémarrage.
void handleApiReset() {
  sendText(200, "ok\n");
  factoryReset("app");
}

// ---------- Programme ----------
unsigned long wifiStartedAt = 0;
bool mdnsStarted = false;
bool wifiWasUp = false;
bool otaStarted = false;
unsigned long buttonDownAt = 0;
bool buttonLongDone = false;

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Pont ReefLight ===");
  if (LED_PIN >= 0) pinMode(LED_PIN, OUTPUT);
  if (BUTTON_PIN >= 0) pinMode(BUTTON_PIN, INPUT_PULLUP);

  loadConfig();
  bootReason = readBootReason();
  if (esp_reset_reason() != ESP_RST_POWERON && rtcMagic == RTC_MAGIC) previousTrail = rtcTrail;
  rtcMagic = 0;  // nouveau journal pour ce démarrage
  logEvent("Démarrage : " + bootReason);

  // Chien de garde : si loop() ne repasse pas pendant 30 s, la puce redémarre.
  esp_task_wdt_config_t wdt = {.timeout_ms = WATCHDOG_MS, .idle_core_mask = 0, .trigger_panic = true};
  esp_task_wdt_reconfigure(&wdt);
  esp_task_wdt_add(NULL);

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  ensureOtaPassword();
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);  // WiFi.macAddress() rend des zéros à ce stade
  char name[32];
  snprintf(name, sizeof(name), "ReefLight-Pont-%02X%02X", mac[4], mac[5]);
  setupApName = name;
  WiFi.setAutoReconnect(true);
  if (wifiSsid.length()) {
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    wifiStartedAt = millis();
    logEvent("Connexion au Wi-Fi « " + wifiSsid + " »…");
  } else {
    startSetupMode();
  }

  // Bluetooth classique en mode maître, appairage « legacy » avec le code de la rampe.
  SerialBT.onAuthComplete([](boolean success) {
    logEvent(success ? "Appairage Bluetooth réussi" : "Appairage Bluetooth refusé (code de jumelage ?)");
  });
  SerialBT.begin("ReefLight-Pont", true);
  SerialBT.setPin(rampPin.c_str(), rampPin.length());
  logEvent("Bluetooth prêt, code de jumelage " + rampPin);

  bridgeServer.begin();
  bridgeServer.setNoDelay(true);

  web.on("/", handleRoot);
  web.on("/setup", []() { sendSetupPage(""); });
  web.on("/scanramps", handleScanRamps);
  web.on("/save", HTTP_POST, handleSave);
  web.on("/test", []() { redirectWith(testRamp()); });
  web.on("/release", []() { releaseRamp(10); redirectWith("Rampe libérée pour 10 min."); });
  web.on("/resume", []() { resumeRamp(); redirectWith("Reconnexion à la rampe en cours."); });
  web.on("/api/info", handleApiInfo);
  web.on("/api/wifi", handleApiWifi);
  web.on("/api/ramps", handleApiRamps);
  web.on("/api/config", HTTP_POST, handleApiConfig);
  web.on("/api/ramp", HTTP_POST, handleApiRamp);
  web.on("/api/reset", HTTP_POST, handleApiReset);
  web.on("/api/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  web.on("/reset", HTTP_GET, handleResetPage);
  web.on("/reset", HTTP_POST, handleResetDo);
  web.on("/generate_204", captiveRedirect);        // Android
  // iPhone, iPad, Mac : « Internet OK », pour qu'iOS n'ouvre pas sa fenêtre « Wi-Fi captif » par-dessus
  // l'app (elle se fermait en erreur et faisait quitter le réseau du pont). Sans l'app : http://192.168.4.1.
  web.on("/hotspot-detect.html", []() {
    web.send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
  });
  web.on("/connecttest.txt", captiveRedirect);     // Windows
  web.onNotFound(captiveRedirect);
  web.begin();

  // Mise à jour par Wi-Fi : la rampe est libérée pendant l'envoi.
  ArduinoOTA.setHostname(HOSTNAME);
  ArduinoOTA.setPassword(otaPassword.c_str());
  ArduinoOTA.setMdnsEnabled(false);
  ArduinoOTA.setTimeout(5000);       // 1 s par défaut : l'envoi coupait (81 %) au moindre ralentissement du Wi-Fi  // annoncé avec les autres services (voir loop)
  ArduinoOTA.onStart([]() {
    otaRunning = true;
    dropRamp();
    logEvent("Mise à jour par Wi-Fi en cours…");
  });
  ArduinoOTA.onProgress([](unsigned int, unsigned int) {
    esp_task_wdt_reset();  // l'envoi bloque loop() plus de 30 s
    setLed((millis() % 200) < 100);
  });
  ArduinoOTA.onEnd([]() {
    prefs.begin("reeflight", false);
    prefs.putString("why", "mise à jour par Wi-Fi");
    prefs.end();
  });
  ArduinoOTA.onError([](ota_error_t e) {
    otaRunning = false;
    nextRampAttempt = 0;
    logEvent("Mise à jour par Wi-Fi échouée (erreur " + String((int)e) + ")");
  });
}

unsigned long lowHeapSince = 0;

void loop() {
  esp_task_wdt_reset();
  // Mémoire épuisée : le Wi-Fi n'a plus de tampons et le pont devient muet sans se figer (le
  // 13/12/2026 après une mise à jour coupée). On repart de zéro plutôt que d'attendre.
  if (ESP.getFreeHeap() < LOW_HEAP_BYTES) {
    if (lowHeapSince == 0) lowHeapSince = millis();
    else if (millis() - lowHeapSince > LOW_HEAP_MS) restartWith("Mémoire épuisée (" + String(ESP.getFreeHeap()) + " octets)");
  } else {
    lowHeapSince = 0;
  }
  bool wifiUp = WiFi.status() == WL_CONNECTED;
  if (wifiUp && !wifiWasUp) {
    logEvent("Wi-Fi connecté : http://" + WiFi.localIP().toString() + " (http://" + String(HOSTNAME) + ".local)");
    if (!mdnsStarted && MDNS.begin(HOSTNAME)) {
      MDNS.addService("http", "tcp", 80);
      MDNS.addService("reeflight", "tcp", BRIDGE_PORT);
      if (DEV_ARDUINO_OTA) MDNS.enableArduino(3232, true);  // port réseau « reeflight » dans l'Arduino IDE
      mdnsStarted = true;
    }
    if (DEV_ARDUINO_OTA && !otaStarted) {
      ArduinoOTA.begin();
      otaStarted = true;
    }
    // Wi-Fi retrouvé : le réseau de configuration n'est plus utile (sauf si on y est connecté).
    if (setupMode && WiFi.softAPgetStationNum() == 0) stopSetupMode();
  } else if (!wifiUp && wifiWasUp) {
    wifiLosses++;
    logEvent("Wi-Fi perdu, reconnexion…");
    wifiStartedAt = millis();
  }
  wifiWasUp = wifiUp;

  // Wi-Fi toujours absent au bout de 2 min, personne sur le réseau du pont : on repart de zéro
  // (le 24/10/2026, le pont avait disparu du réseau et seul un redémarrage l'avait remis en ligne).
  if (!wifiUp && wifiSsid.length() && wifiStartedAt != 0 && millis() - wifiStartedAt > WIFI_RESTART_MS &&
      WiFi.softAPgetStationNum() == 0)
    restartWith("Wi-Fi perdu depuis 2 min");

  // Pas de Wi-Fi au bout de 30 s : on ouvre le réseau de configuration.
  if (!wifiUp && !setupMode && wifiStartedAt != 0 && millis() - wifiStartedAt > WIFI_GIVE_UP_MS) startSetupMode();

  // Bouton BOOT : court = libérer/reprendre la rampe ; long (5 s) = réseau de configuration,
  // ouvert dès les 5 s atteintes (la LED passe au double éclat : on peut relâcher).
  if (BUTTON_PIN >= 0) {
    bool pressed = digitalRead(BUTTON_PIN) == LOW;
    if (pressed && buttonDownAt == 0) buttonDownAt = millis();
    if (pressed && !buttonLongDone && buttonDownAt != 0 && millis() - buttonDownAt > 5000) {
      buttonLongDone = true;
      logEvent("Bouton BOOT maintenu 5 s : ouverture du réseau de configuration");
      startSetupMode();
    }
    if (!pressed && buttonDownAt != 0) {
      unsigned long held = millis() - buttonDownAt;
      if (!buttonLongDone && held > 50) isReleased() ? resumeRamp() : releaseRamp(10);
      buttonDownAt = 0;
      buttonLongDone = false;
    }
  }
  if (releasedUntil != 0 && !isReleased()) resumeRamp();

  if (otaStarted) ArduinoOTA.handle();
  checkRamp();
  connectRamp();
  pumpBridge();
  web.handleClient();
  if (setupMode && !setupApOpen) {
    int n = WiFi.scanComplete();
    // Recherche finie, ratée, ou trop longue : on ouvre le réseau du pont quand même.
    if (n >= 0 || n == WIFI_SCAN_FAILED || millis() - setupStartedAt > 15000) openSetupAp(n);
  }
  if (setupApOpen) dns.processNextRequest();
  // Réseau du pont ouvert alors que le Wi-Fi marche, et personne dessus depuis 10 min : on le ferme
  // et on reprend la rampe (sinon il restait ouvert sans fin, rampe lâchée).
  if (setupApOpen && WiFi.softAPgetStationNum() > 0) setupIdleSince = millis();
  if (setupApOpen && wifiUp && millis() - setupIdleSince > SETUP_IDLE_MS) stopSetupMode();
  updateLed();
  if (restartAt != 0 && (long)(millis() - restartAt) >= 0) restartWith(restartWhy);
  esp_task_wdt_reset();
  delay(1);
}
