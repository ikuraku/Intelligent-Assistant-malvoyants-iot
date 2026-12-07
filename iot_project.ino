// ============================================================================
// OBSTACLES (VL53L0X) + MOTEUR VIBRANT + BOUTON + CAMERA OV7670 + BLYNK
// + APPEL DIRECT A L'API FastAPI (POST /detect)
// UN SEUL BUS I2C : SDA = GPIO21, SCL = GPIO22 (camera 0x21, ToF 0x29)
//
// Par defaut le bus I2C appartient au ToF (mesure de distance).
// Bouton : la mesure s'arrete, la derniere distance est gardee, le bus est
//          cede a la camera, une image est capturee, puis le bus est rendu
//          au ToF. L'image (BMP) est ensuite ENVOYEE PAR L'ESP32 a l'API du PC :
//
//   ESP32 --POST /detect?arduino=true (multipart, champ "file")--> FastAPI
//   ESP32 <-- JSON { objects, summary, thumbnail, blynk, ... } -----
//
//   -> summary + miniature affiches sur la page de l'Arduino
//   -> champ "blynk" ("HH:MM:SS texte|miniature") envoye tel quel sur V4
//      (le PC le renvoie vide si le quota Blynk de 5 s n'est pas ecoule)
//
// Wi-Fi local    : "ESP32-TEST" / "12345678" -> page camera http://192.168.4.1
// Wi-Fi Internet : WIFI_SSID / WIFI_PASS (2,4 GHz) : MEME reseau que le PC
//                  qui execute FastAPI (uvicorn --host 0.0.0.0 --port 8000)
//
// Blynk (bibliotheque officielle, connexion permanente, envoi quand une valeur change) :
//   V0 distance (mm)      V1 obstacle (0/1)     V2 vibration (0/1)
//   V3 niveau (0/1/2)     V4 objets detectes par le PC (String "texte|miniature")
//   V5 message SOS (String)   V6 SOS en cours (0/1)   evenement Blynk : sos_alert
// Bouton SOS : GPIO5 -> GND, maintenir 2 s pour envoyer l'alerte.
// Bibliotheques : "Adafruit VL53L0X", "Blynk" (Volodymyr Shymanskyy)
//                 et "ArduinoJson" (Benoit Blanchon, version 7).
// ============================================================================

// ============================ A REMPLIR ============================
#define BLYNK_TEMPLATE_ID   "TMPL2pqTriZQu"
#define BLYNK_TEMPLATE_NAME "AssistantMalvoyants"
#define BLYNK_AUTH_TOKEN    "urZAeNrCKbn5xGTNnm3H34QmIMcouKOn"   // regenere le token dans Blynk
#define BLYNK_MAX_SENDBYTES 1100                  // necessaire pour envoyer la miniature
#define BLYNK_PRINT Serial                        // messages de connexion Blynk dans le moniteur serie
const char *WIFI_SSID = "Galaxy S20 FE 5G";            // nom du Wi-Fi (2,4 GHz uniquement)
const char *WIFI_PASS = "bnim3408";

// API FastAPI (module IA) sur le PC
const char    *API_HOST       = "192.168.4.2";   // adresse IPv4 du PC (ipconfig)
const uint16_t API_PORT       = 8000;
const char    *API_PATH       = "/detect?arduino=true";
const uint32_t API_TIMEOUT_MS = 30000;            // attente max de la reponse du modele
// ===================================================================

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <BlynkSimpleEsp32.h>
#include <Adafruit_VL53L0X.h>
#include <ArduinoJson.h>
#include "esp_wifi.h"                 // reglage du delai d'inactivite du point d'acces
#include "driver/ledc.h"
#include "soc/gpio_reg.h"

struct RegVal { uint8_t reg, val; };

// ---------------- Broches ----------------
const int SDA_PIN = 21;     // bus I2C partage : camera (0x21) et ToF (0x29)
const int SCL_PIN = 22;
// Camera OV7670
const int XCLK  = 32;
const int PCLK  = 25;
const int VSYNC = 34;
const int HREF  = 35;
const int DP[8] = {27, 17, 16, 15, 14, 13, 26, 4};   // D0..D7
const uint8_t CAM_ADDR = 0x21;
// Module moteur vibrant (3 broches) et bouton
const int MOTOR_PIN = 18;
const bool MOTOR_ACTIVE_HIGH = true;   // mettre false si le module vibre quand il ne devrait pas
const int BTN_PIN = 19;                // bouton entre GPIO19 et GND
// Bouton SOS (sans GPS)
const int SOS_PIN    = 5;                // bouton SOS entre GPIO5 et GND (appui long)
const uint32_t SOS_HOLD_MS   = 2000;     // maintenir le bouton SOS 2 s pour eviter un appui accidentel
const uint32_t SOS_RESET_MS  = 30000;    // V6 repasse a 0 apres 30 s
const uint32_t SOS_RETRY_MS  = 3000;     // nouvel essai d'envoi toutes les 3 s si Blynk est hors ligne

// ---------------- Reglages Blynk ----------------
const int      BLYNK_DELTA_MM     = 100;       // envoie si la distance change de 100 mm
const uint32_t BLYNK_HEARTBEAT_MS = 60000;     // envoi de securite toutes les 60 s

// ---------------- Reglages Wi-Fi du point d'acces ESP32-TEST ----------------
const uint16_t AP_INACTIVE_S = 5000;           // un appareil n'est deconnecte qu'apres 5000 s sans trafic

// ---------------- Reglages de detection (a ajuster selon le montage) ----------------
const int   SENSOR_H_MM    = 1100;   // hauteur du capteur au-dessus du sol (mm)
const float TILT_DEG       = 50.0f;  // inclinaison du capteur vers le bas, par rapport a l'horizontale
const int   HIGH_LEVEL_MM  = 500;    // point touche au-dessus de cette hauteur : niveau HAUT, sinon BAS
const int   ALERT_MM       = 1000;   // distance mesuree en dessous de laquelle un obstacle est signale
const int   VERY_NEAR_MM   = 300;    // distance mesuree en dessous de laquelle la vibration est continue

// ---------------- Image ----------------
const int W = 160, H = 120;          // image finale (RGB565)
const int CROP_L = 4, CROP_R = 4;    // pixels invalides a ignorer sur les bords (ligne verte / bande noire)
const uint32_t BMP_SIZE = 54 + (uint32_t)W * H * 3;   // taille du fichier BMP 24 bits envoye
static uint8_t frameBuf[W * H * 2];
String lastErr = "";
uint32_t captureCount = 0;

// Resultat du modele (recupere aupres de l'API FastAPI)
String dernierObjet = "";             // texte complet (summary)
String dernierImg = "";               // miniature WebP en base64
uint32_t objetCount = 0;              // change a chaque nouveau resultat

// Echange entre la tache d'analyse (coeur 0) et loop() (coeur 1)
volatile bool analyseEnCours = false;
volatile bool resultatPret = false;
String resTexte = "", resImg = "", resBlynk = "", apiErr = "";
bool resOk = false;

bool mesureBloquee = false;           // true apres une capture : distance figee
bool forcerEnvoi = false;             // envoyer la valeur figee exacte a Blynk

// Instantane enregistre au moment de l'appui sur le bouton (valeurs liees a la photo)
int snapDist = -1, snapLevel = 0, snapVib = 0;

// SOS
bool     sosHeld = false, sosSent = false, sosPending = false, sosActive = false;
uint32_t sosStart = 0, sosLastTry = 0, sosResetAt = 0;

Adafruit_VL53L0X lox;
bool okTof = false;
int dist = -1;                       // distance mesuree (mm), -1 = rien
int level = 0;                       // 0 = aucun, 1 = HAUT, 2 = BAS

// ---------------- Propriete du bus I2C ----------------
enum BusOwner { BUS_TOF, BUS_CAM };
BusOwner busOwner = BUS_TOF;

void busToCam() {                    // le bus est cede a la camera
  busOwner = BUS_CAM;
}
void busToTof() {                    // le bus est rendu au ToF (reinitialisation propre)
  Wire.end();
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(100);
  busOwner = BUS_TOF;
}

WebServer server(80);

const bool CORRIGER_COULEURS = true;      // balance des blancs logicielle sur l'image
const uint32_t PAUSE_CAPTURE_MS = 500;    // distance figee apres une capture
uint32_t figeJusqua = 0;
bool distanceFigee = false;
bool barres = false;                      // mire de test de la camera

void lancerAnalyse();                     // definie plus bas
void enregistrerInstantane();             // definie plus bas

void motor(bool on) {
  digitalWrite(MOTOR_PIN, (on == MOTOR_ACTIVE_HIGH) ? HIGH : LOW);
}

// ---------------- Geometrie du faisceau ----------------
int floorMm() {                                  // distance a laquelle le faisceau touche le sol
  return (int)(SENSOR_H_MM / sinf(TILT_DEG * PI / 180.0f));
}
int alertLimit() {                               // seuil d'alerte, sans jamais prendre le sol pour un obstacle
  int lim = (int)(0.85f * floorMm());
  return (ALERT_MM < lim) ? ALERT_MM : lim;
}
int hitHeight(int d) {                           // hauteur (mm) du point touche
  return SENSOR_H_MM - (int)(d * sinf(TILT_DEG * PI / 180.0f));
}
int levelOf(int d) {
  if (d < 0 || d > alertLimit()) return 0;
  return (hitHeight(d) >= HIGH_LEVEL_MM) ? 1 : 2;
}
const char *levelText(int lv) {
  if (lv == 1) return "HAUT (tête/buste)";
  if (lv == 2) return "BAS (pieds)";
  return "aucun";
}
const char *levelName() { return levelText(level); }

// ---------------- Moteur vibrant ----------------
void updateMotor() {
  int lim = alertLimit();
  if (level == 0) { motor(false); return; }
  if (dist < VERY_NEAR_MM) { motor(true); return; }      // tres proche : continu
  // vibre 200 ms, puis pause ; plus l'obstacle est proche, plus la pause est courte
  uint32_t pauseMs = map(constrain(dist, VERY_NEAR_MM, lim), VERY_NEAR_MM, lim, 150, 900);
  motor(millis() % (200 + pauseMs) < 200);
}

// Confirmation apres un appui sur le bouton : 1 impulsion = OK, 3 impulsions = echec
void confirmBuzz(bool ok) {
  if (ok) {
    motor(true); delay(200); motor(false);
  } else {
    for (int i = 0; i < 3; i++) { motor(true); delay(80); motor(false); delay(80); }
  }
}

// ---------------- Lecture rapide des broches ----------------
static inline uint32_t gin()  { return REG_READ(GPIO_IN_REG); }
static inline uint32_t gin1() { return REG_READ(GPIO_IN1_REG); }

static inline uint8_t busFrom(uint32_t g) {
  return  ((g >> 27) & 1)        | (((g >> 17) & 1) << 1) |
         (((g >> 16) & 1) << 2)  | (((g >> 15) & 1) << 3) |
         (((g >> 14) & 1) << 4)  | (((g >> 13) & 1) << 5) |
         (((g >> 26) & 1) << 6)  | (((g >>  4) & 1) << 7);
}

// ---------------- XCLK ----------------
void startXCLK(int pin, uint32_t freq) {
  ledc_timer_config_t t = {};
  t.speed_mode = LEDC_HIGH_SPEED_MODE;
  t.duty_resolution = LEDC_TIMER_1_BIT;
  t.timer_num = LEDC_TIMER_0;
  t.freq_hz = freq;
  t.clk_cfg = LEDC_AUTO_CLK;
  ledc_timer_config(&t);
  ledc_channel_config_t c = {};
  c.gpio_num = pin;
  c.speed_mode = LEDC_HIGH_SPEED_MODE;
  c.channel = LEDC_CHANNEL_0;
  c.timer_sel = LEDC_TIMER_0;
  c.duty = 1;
  c.hpoint = 0;
  ledc_channel_config(&c);
}

// ---------------- SCCB (camera) ----------------
bool writeReg(uint8_t r, uint8_t v) {
  Wire.beginTransmission(CAM_ADDR);
  Wire.write(r);
  Wire.write(v);
  return Wire.endTransmission(true) == 0;
}
bool readReg(uint8_t r, uint8_t &v) {
  Wire.beginTransmission(CAM_ADDR);
  Wire.write(r);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((int)CAM_ADDR, 1) != 1) return false;
  v = Wire.read();
  return true;
}

// Reglages RGB565 (la camera reste en QVGA 320x240)
const RegVal regsColor[] = {
  {0x3A, 0x04}, {0x40, 0xD0}, {0x8C, 0x00}, {0x04, 0x00}, {0x14, 0x38},
  {0x4F, 0xB3}, {0x50, 0xB3}, {0x51, 0x00}, {0x52, 0x3D}, {0x53, 0xA7},
  {0x54, 0xE4}, {0x58, 0x9E}, {0x3D, 0xC0},
};

// Reglages pour une image plus nette et moins brulee
const RegVal regsFix[] = {
  {0x3F, 0x0C},                               // renforcement des contours
  {0x14, 0x08},                               // gain max plus bas = moins de bruit
  {0x24, 0x60}, {0x25, 0x50}, {0x26, 0xA3},   // cible d'exposition plus basse (moins de blanc brule)
  {0x55, 0x90},                               // luminosite legerement reduite
};

// Reglages gamma, exposition et balance des blancs (valeurs du pilote Linux ov7670)
const RegVal regsTune[] = {
  // Gamma
  {0x7a,0x20},{0x7b,0x10},{0x7c,0x1e},{0x7d,0x35},{0x7e,0x5a},{0x7f,0x69},
  {0x80,0x76},{0x81,0x80},{0x82,0x88},{0x83,0x8f},{0x84,0x96},{0x85,0xa3},
  {0x86,0xaf},{0x87,0xc4},{0x88,0xd7},{0x89,0xe8},
  // Gain et exposition
  {0x13,0xe0},{0x00,0x00},{0x10,0x00},{0x0d,0x40},{0x14,0x18},{0xa5,0x05},
  {0xab,0x07},{0x24,0x75},{0x25,0x63},{0x26,0xd4},{0x9f,0x78},{0xa0,0x68},
  {0xa1,0x03},{0xa6,0xd8},{0xa7,0xd8},{0xa8,0xf0},{0xa9,0x90},{0xaa,0x94},
  {0x13,0xe5},
  // Registres reserves
  {0x0e,0x61},{0x0f,0x4b},{0x16,0x02},{0x1e,0x07},{0x21,0x02},{0x22,0x91},
  {0x29,0x07},{0x33,0x0b},{0x35,0x0b},{0x37,0x1d},{0x38,0x71},{0x39,0x2a},
  {0x3c,0x78},{0x4d,0x40},{0x4e,0x20},{0x69,0x00},{0x74,0x10},{0x8d,0x4f},
  {0x8e,0x00},{0x8f,0x00},{0x90,0x00},{0x91,0x00},{0x96,0x00},{0x9a,0x00},
  {0xb0,0x84},{0xb1,0x0c},{0xb2,0x0e},{0xb3,0x82},{0xb8,0x0a},
  // Balance des blancs
  {0x43,0x0a},{0x44,0xf0},{0x45,0x34},{0x46,0x58},{0x47,0x28},{0x48,0x3a},
  {0x59,0x88},{0x5a,0x88},{0x5b,0x44},{0x5c,0x67},{0x5d,0x49},{0x5e,0x0e},
  {0x6c,0x0a},{0x6d,0x55},{0x6e,0x11},{0x6f,0x9f},{0x6a,0x40},{0x01,0x40},
  {0x02,0x60},{0x13,0xe7},
  // Nettete et divers
  {0x41,0x08},{0x3f,0x00},{0x75,0x05},{0x76,0xe1},{0x4c,0x00},{0x77,0x01},
  {0x4b,0x09},{0xc9,0x60},{0x41,0x38},{0x56,0x40},{0x34,0x11},{0x3b,0x12},
  {0xa4,0x88},{0x97,0x30},{0x98,0x20},{0x99,0x30},{0x9a,0x84},{0x9b,0x29},
  {0x9c,0x03},{0x9d,0x4c},{0x9e,0x3f},{0x78,0x04},
};

bool initCamera() {
  uint8_t pid = 0, ver = 0;
  if (!(readReg(0x0A, pid) && readReg(0x0B, ver)) || pid != 0x76 || ver != 0x73) return false;
  writeReg(0x12, 0x80);   // reset
  delay(100);
  writeReg(0x12, 0x14);   // QVGA + RGB
  writeReg(0x11, 0x05);   // CLKRC : PCLK lent pour la lecture par scrutation
  for (size_t i = 0; i < sizeof(regsTune) / sizeof(regsTune[0]); i++) {
    writeReg(regsTune[i].reg, regsTune[i].val);
    delay(1);
  }
  for (size_t i = 0; i < sizeof(regsColor) / sizeof(regsColor[0]); i++) {
    writeReg(regsColor[i].reg, regsColor[i].val);
  }
  for (size_t i = 0; i < sizeof(regsFix) / sizeof(regsFix[0]); i++) {
    writeReg(regsFix[i].reg, regsFix[i].val);
  }
  delay(2000);
  return true;
}

// ---------------- Capture ----------------
// La camera sort 320x240. On garde 1 pixel sur 2 et 1 ligne sur 2 -> 160x120.
#define WAIT_LIMIT 3000000UL
const int SRC_H = 240;

bool captureFrame() {
  const uint32_t PM = 1UL << PCLK;
  const uint32_t HM = 1UL << (HREF - 32);
  const uint32_t VM = 1UL << (VSYNC - 32);
  uint32_t n;

  n = 0; while (!(gin1() & VM)) if (++n > WAIT_LIMIT * 20) { lastErr = "VSYNC ne monte jamais"; return false; }
  n = 0; while (  gin1() & VM ) if (++n > WAIT_LIMIT * 20) { lastErr = "VSYNC reste a 1"; return false; }

  memset(frameBuf, 0, sizeof(frameBuf));
  uint8_t *p = frameBuf;
  for (int y = 0; y < SRC_H; y++) {
    bool keep = (y & 1) == 0;
    int code = 0, xd = 0;

    noInterrupts();
    n = 0;
    while (!(gin1() & HM)) { if (++n > WAIT_LIMIT) { code = 1; break; } }
    if (!code && keep) {
      for (int x = 0; x < 640; x++) {
        xd = x;
        n = 0; while (!(gin() & PM)) { if (++n > WAIT_LIMIT) { code = 2; break; } }
        if (code) break;
        uint8_t v = busFrom(gin());
        if ((x & 3) < 2) *p++ = v;
        n = 0; while (gin() & PM) { if (++n > WAIT_LIMIT) { code = 3; break; } }
        if (code) break;
      }
    }
    if (!code) {
      n = 0; while (gin1() & HM) { if (++n > WAIT_LIMIT) { code = 4; break; } }
    }
    interrupts();

    if (code == 1 && y > 200) break;   // fin d'image un peu avant 240 lignes : acceptable
    if (code) {
      lastErr = "ligne " + String(y) + ", octet " + String(xd) + ", code " + String(code);
      return false;
    }
  }
  return true;
}

bool doCapture() {
  if (analyseEnCours) {         // l'image en memoire est en cours d'envoi au modele
    lastErr = "analyse en cours";
    return false;
  }
  enregistrerInstantane();      // 1) enregistre distance, niveau, vibration (dashboard Blynk)
  motor(false);                 // 2) moteur coupe pendant la capture
  busToCam();                   // ToF arrete : dist/level gardent la derniere valeur
  uint8_t pid = 0;
  bool ok = readReg(0x0A, pid) && pid == 0x76;
  if (!ok) lastErr = "camera absente sur le bus I2C";
  else ok = captureFrame();
  if (ok) { captureCount++; lastErr = ""; mesureBloquee = true; }
  busToTof();                   // bus rendu au ToF
  figeJusqua = millis() + PAUSE_CAPTURE_MS;
  if (ok) lancerAnalyse();      // envoi de l'image a l'API FastAPI (tache de fond)
  return ok;
}

// ---------------- Page web ----------------
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Détection + caméra</title>
<style>
body{font-family:sans-serif;text-align:center;background:#111;color:#eee}
img{width:90%;max-width:640px;image-rendering:pixelated;border:2px solid #444;margin-top:10px}
img#oi{width:50%;max-width:320px;image-rendering:auto;border:2px solid #8f8;display:none}
button{font-size:18px;padding:10px 18px;margin:6px}
.t{font-size:13px;color:#999;margin:10px 0 0}
</style></head><body>
<h2>Détection + caméra</h2>
<p>Distance : <b id="d">--</b> &nbsp;|&nbsp; Niveau : <b id="n">--</b></p>
<p style="font-size:20px;color:#8f8;margin-bottom:0">Objet détecté : <b id="o">--</b></p>
<img id="oi" alt="Image analysée par le modèle">
<p class="t" id="ot"></p>
<button onclick="cap()">Capturer</button><button onclick="fetch('/reprendre')">Reprendre la mesure</button><button onclick="fetch('/barres')">Mire on/off</button><br>
<img id="im" alt="(aucune image)"><p id="e" style="color:#f88"></p>
<script>
var last="0", lastObj="0";
function poll(){
  fetch('/status').then(function(r){return r.text();}).then(function(t){
    var a=t.split(';');
    document.getElementById('d').textContent = (parseInt(a[0])>0) ? a[0]+' mm' : '--';
    document.getElementById('n').textContent = a[1];
    document.getElementById('e').textContent = a[3]||'';
    document.getElementById('o').textContent = a[4]||'--';
    if(a[2]!==last){ last=a[2]; if(parseInt(a[2])>0) document.getElementById('im').src='/image.bmp?c='+a[2]; }
    if(a[5]!==lastObj){
      lastObj=a[5];
      if(parseInt(a[5])>0) fetch('/objet').then(function(r){return r.text();}).then(function(s){
        var i=s.indexOf('|'), im=document.getElementById('oi');
        var txt=(i>=0)?s.substring(0,i):s, b64=(i>=0)?s.substring(i+1):'';
        document.getElementById('o').textContent = txt||'--';
        document.getElementById('ot').textContent = b64 ? 'Image analysée par le modèle' : '';
        if(b64){ im.src='data:image/webp;base64,'+b64; im.style.display='inline'; }
        else { im.style.display='none'; }
      });
    }
  }).catch(function(){});
}
function cap(){
  document.getElementById('e').textContent='Capture...';
  fetch('/capture').then(function(r){return r.text();}).then(function(t){
    document.getElementById('e').textContent = (t==='OK') ? '' : 'Erreur : '+t;
    poll();
  });
}
setInterval(poll,600); poll();
</script></body></html>
)rawliteral";

void put32(uint8_t *p, uint32_t v) {
  p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

void handleRoot() { server.send_P(200, "text/html", PAGE); }

// dist;niveau;nb captures;erreur;texte du modele;compteur resultats modele
void handleStatus() {
  server.send(200, "text/plain",
              String(dist) + ";" + String(levelName()) + (distanceFigee ? " (distance figée)" : "") + ";" +
              String(captureCount) + ";" + lastErr + ";" +
              (analyseEnCours ? String("Analyse en cours...") : dernierObjet) + ";" +
              String(objetCount));
}

void handleCapture() {
  if (doCapture()) server.send(200, "text/plain", "OK");
  else server.send(200, "text/plain", lastErr);
}

void handleBarres() {
  barres = !barres;
  busToCam();
  writeReg(0x42, barres ? 0x08 : 0x00);
  busToTof();
  server.send(200, "text/plain", barres ? "mire ON" : "mire OFF");
}

void handleReprendre() {
  mesureBloquee = false;
  server.send(200, "text/plain", "OK");
}

// Dernier resultat du modele : "texte|miniature"
void handleObjet() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", dernierObjet + "|" + dernierImg);
}

// Gains "monde gris" (256 = 1.0), calcules sans les pixels trop sombres ou satures
void calculGains(uint32_t &gr, uint32_t &gg, uint32_t &gb) {
  gr = gg = gb = 256;
  if (!CORRIGER_COULEURS || barres) return;
  uint32_t sr = 0, sg = 0, sb = 0, n = 0;
  for (int i = 0; i < W * H; i++) {
    uint16_t px = ((uint16_t)frameBuf[2 * i] << 8) | frameBuf[2 * i + 1];
    int r = ((px >> 11) & 0x1F) << 3, g = ((px >> 5) & 0x3F) << 2, b = (px & 0x1F) << 3;
    int lum = (r + 2 * g + b) / 4;
    if (lum < 30 || lum > 215) continue;
    sr += r; sg += g; sb += b; n++;
  }
  if (n < 500 || !sr || !sg || !sb) return;
  uint32_t moy = (sr + sg + sb) / 3;
  gr = constrain((uint32_t)((uint64_t)moy * 256 / sr), 160u, 420u);
  gg = constrain((uint32_t)((uint64_t)moy * 256 / sg), 160u, 420u);
  gb = constrain((uint32_t)((uint64_t)moy * 256 / sb), 160u, 420u);
}

// Ecrit le BMP 24 bits complet (en-tete + pixels) dans un client reseau.
// Utilise pour la page web (/image.bmp) ET pour l'envoi a l'API FastAPI.
void writeBmp(WiFiClient &c) {
  const uint32_t imgSize = (uint32_t)W * H * 3;
  uint8_t h[54] = {0};
  h[0] = 'B'; h[1] = 'M';
  put32(h + 2, BMP_SIZE);
  put32(h + 10, 54);
  put32(h + 14, 40);
  put32(h + 18, W);
  put32(h + 22, H);
  h[26] = 1;
  h[28] = 24;
  put32(h + 34, imgSize);
  put32(h + 38, 2835);
  put32(h + 42, 2835);
  c.write(h, 54);

  uint32_t gr, gg, gb;
  calculGains(gr, gg, gb);
  uint8_t row[W * 3];
  for (int y = H - 1; y >= 0; y--) {
    for (int x = 0; x < W; x++) {
      int sx = CROP_L + x * (W - CROP_L - CROP_R) / W;   // etire la zone utile sur toute la largeur
      int i = (y * W + sx) * 2;
      uint16_t px = ((uint16_t)frameBuf[i] << 8) | frameBuf[i + 1];
      uint8_t r5 = (px >> 11) & 0x1F, g6 = (px >> 5) & 0x3F, b5 = px & 0x1F;
      row[x * 3]     = min((uint32_t)255, ((uint32_t)((b5 << 3) | (b5 >> 2)) * gb) >> 8);
      row[x * 3 + 1] = min((uint32_t)255, ((uint32_t)((g6 << 2) | (g6 >> 4)) * gg) >> 8);
      row[x * 3 + 2] = min((uint32_t)255, ((uint32_t)((r5 << 3) | (r5 >> 2)) * gr) >> 8);
    }
    c.write(row, W * 3);
  }
}

void handleImage() {
  if (captureCount == 0) { server.send(404, "text/plain", "aucune image"); return; }
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(BMP_SIZE);
  server.send(200, "image/bmp", "");
  WiFiClient c = server.client();
  writeBmp(c);
}

// ---------------- Appel de l'API FastAPI : POST /detect ----------------
// Envoie le BMP en multipart (champ "file") et lit la reponse JSON :
//   summary   : texte complet (objets, position, distance, trottoir)
//   thumbnail : miniature WebP base64 pour la page de l'Arduino
//   blynk     : "HH:MM:SS texte|miniature" pret pour V4 (vide si quota non ecoule)
bool appelerApi(String &texte, String &thumb, String &blynk) {
  WiFiClient cli;
  if (!cli.connect(API_HOST, API_PORT, 3000)) { apiErr = "PC injoignable"; return false; }

  const String B = "----esp32blindassist";
  String head = "--" + B + "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"capture.bmp\"\r\n"
                "Content-Type: image/bmp\r\n\r\n";
  String tail = "\r\n--" + B + "--\r\n";
  uint32_t len = head.length() + BMP_SIZE + tail.length();

  cli.print(String("POST ") + API_PATH + " HTTP/1.1\r\nHost: " + API_HOST + ":" + String(API_PORT) +
            "\r\nContent-Type: multipart/form-data; boundary=" + B +
            "\r\nContent-Length: " + String(len) + "\r\nConnection: close\r\n\r\n");
  cli.print(head);
  writeBmp(cli);
  cli.print(tail);

  // Attente de la reponse (le modele peut mettre quelques secondes)
  uint32_t t0 = millis();
  while (!cli.available() && cli.connected() && millis() - t0 < API_TIMEOUT_MS) delay(10);
  if (!cli.available()) { apiErr = "pas de reponse du modele"; cli.stop(); return false; }

  String status = cli.readStringUntil('\n');
  if (status.indexOf(" 200") < 0) { apiErr = "API : " + status; cli.stop(); return false; }
  while (true) {                                    // sauter les en-tetes HTTP
    String l = cli.readStringUntil('\n');
    if (l == "\r" || l.length() == 0) break;
  }

  String body;
  body.reserve(4096);
  t0 = millis();
  while ((cli.connected() || cli.available()) && millis() - t0 < 5000 && body.length() < 16384) {
    while (cli.available()) body += (char)cli.read();
    delay(5);
  }
  cli.stop();

  JsonDocument filter;                              // on ne garde que les champs utiles
  filter["summary"] = true;
  filter["thumbnail"] = true;
  filter["blynk"] = true;
  JsonDocument doc;
  if (deserializeJson(doc, body, DeserializationOption::Filter(filter))) {
    apiErr = "reponse JSON invalide";
    return false;
  }
  texte = doc["summary"] | "";
  thumb = doc["thumbnail"] | "";
  blynk = doc["blynk"] | "";
  if (texte.length() == 0) texte = "Rien detecte";
  return true;
}

// Tache FreeRTOS (coeur 0) : loop(), le ToF, le moteur et la page web ne sont pas bloques
void tacheAnalyse(void *) {
  String txt, th, bl;
  bool ok = appelerApi(txt, th, bl);
  if (!ok) { txt = "Erreur modele : " + apiErr; th = ""; bl = ""; }
  resTexte = txt; resImg = th; resBlynk = bl; resOk = ok;
  resultatPret = true;
  analyseEnCours = false;
  vTaskDelete(NULL);
}

void lancerAnalyse() {
  if (analyseEnCours) return;
  if (WiFi.status() != WL_CONNECTED) { lastErr = "Wi-Fi Internet non connecte"; return; }
  analyseEnCours = true;
  xTaskCreatePinnedToCore(tacheAnalyse, "analyse", 12288, NULL, 1, NULL, 0);
}

// Appelee depuis loop() (Blynk n'est pas thread-safe)
void publierResultat() {
  String t = resTexte;
  t.replace(";", ",");          // ';' sert de separateur dans /status
  t.replace("|", "/");          // '|' separe texte et image
  t.replace("\n", " ");
  t.replace("\r", " ");

  String img = resOk ? resImg : "";
  if (img.length() > 1100) img = "";
  for (size_t i = 0; i < img.length(); i++) {       // base64 uniquement
    char ch = img[i];
    if (!isalnum((unsigned char)ch) && ch != '+' && ch != '/' && ch != '=') { img = ""; break; }
  }

  // Infos enregistrees au moment de l'appui, liees a cette photo
  String info = String("distance ") + (snapDist > 0 ? String(snapDist) + " mm" : String("hors portee")) +
                ", niveau " + levelText(snapLevel) + ", vibration " + (snapVib ? "oui" : "non");

  dernierObjet = t + " [" + info + "]";
  dernierImg = img;
  objetCount++;
  Serial.println("Detection : " + t + (img.length() ? " (+ image)" : ""));
  Serial.println("Infos de la photo : " + info);

  // Valeur V4 deja formatee par le PC ("HH:MM:SS texte|miniature", < 1024 octets)
  if (resBlynk.length() > 0 && Blynk.connected()) {
    Blynk.virtualWrite(V4, resBlynk);
    Serial.println("Blynk V4 : resultat envoye");
  }
}

// ---------------- Envoi vers Blynk (connexion permanente) ----------------
// Le plan gratuit limite le nombre de messages : on envoie seulement si une valeur change.
void sendBlynk() {
  static int lastD = -9999, lastLv = -1;
  static uint32_t lastSend = 0;
  uint32_t now = millis();

  if (analyseEnCours) return;      // pendant l'analyse, le dashboard garde l'instantane de la photo

  int d  = dist;
  int lv = level;
  bool change    = (lv != lastLv) || (abs(d - lastD) >= BLYNK_DELTA_MM);
  bool heartbeat = (lastSend == 0) || (now - lastSend >= BLYNK_HEARTBEAT_MS);
  if (!change && !heartbeat && !forcerEnvoi) return;
  forcerEnvoi = false;

  int obstacle  = (lv != 0) ? 1 : 0;
  int vibration = (lv != 0) ? 1 : 0;              // le moteur vibre des qu'il y a un obstacle
  int dSend     = (d > 0 && d < 8000) ? d : 0;    // hors portee ou valeur aberrante -> 0

  Blynk.virtualWrite(V0, dSend);
  Blynk.virtualWrite(V1, obstacle);
  Blynk.virtualWrite(V2, vibration);
  Blynk.virtualWrite(V3, lv);

  Serial.println("Blynk : valeurs envoyees");
  lastD = d; lastLv = lv; lastSend = now;
}

// Appui sur le bouton : on garde la derniere distance / niveau / vibration
// et on les envoie tout de suite au dashboard, AVANT de capturer l'image.
void enregistrerInstantane() {
  snapDist  = dist;
  snapLevel = level;
  snapVib   = (level != 0) ? 1 : 0;
  Serial.printf("Instantane : distance %d mm | niveau %s | vibration %s\n",
                snapDist, levelText(snapLevel), snapVib ? "oui" : "non");

  if (WiFi.status() == WL_CONNECTED && Blynk.connected()) {
    int dSend = (snapDist > 0 && snapDist < 8000) ? snapDist : 0;
    Blynk.virtualWrite(V0, dSend);
    Blynk.virtualWrite(V1, snapVib);
    Blynk.virtualWrite(V2, snapVib);
    Blynk.virtualWrite(V3, snapLevel);
    Serial.println("Blynk : instantane envoye (distance, obstacle, vibration, niveau)");
  } else {
    Serial.println("Blynk : non connecte, instantane non envoye");
  }
}

// ---------------- SOS ----------------
// Envoie le SOS a Blynk : V5 = message, V6 = 1, notification "sos_alert"
bool tenterEnvoiSOS() {
  if (WiFi.status() != WL_CONNECTED || !Blynk.connected()) return false;

  String msg = "SOS ! J'ai besoin d'aide.";
  Blynk.virtualWrite(V5, msg);
  Blynk.virtualWrite(V6, 1);
  Blynk.logEvent("sos_alert", msg);
  Serial.println("SOS envoye : " + msg);
  return true;
}

void gestionSOS(uint32_t now) {
  bool pressed = (digitalRead(SOS_PIN) == LOW);

  if (pressed) {
    if (!sosHeld) { sosHeld = true; sosStart = now; }
    else if (!sosSent && now - sosStart >= SOS_HOLD_MS) {
      sosSent = true;
      sosPending = true;               // envoi (avec nouveaux essais si hors ligne)
      sosLastTry = 0;
      Serial.println("SOS : bouton maintenu, envoi en cours...");
      for (int i = 0; i < 5; i++) { motor(true); delay(100); motor(false); delay(100); }  // confirmation : 5 impulsions
    }
  } else {
    sosHeld = false;
    sosSent = false;
  }

  if (sosPending && (sosLastTry == 0 || now - sosLastTry >= SOS_RETRY_MS)) {
    sosLastTry = now;
    if (tenterEnvoiSOS()) {
      sosPending = false;
      sosActive = true;
      sosResetAt = now + SOS_RESET_MS;
    } else {
      Serial.println("SOS : Blynk hors ligne, nouvel essai dans 3 s");
    }
  }

  if (sosActive && (int32_t)(now - sosResetAt) >= 0 && Blynk.connected()) {
    Blynk.virtualWrite(V6, 0);         // l'indicateur SOS du dashboard revient a 0
    sosActive = false;
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== DETECTION 1 CAPTEUR + CAMERA + BLYNK + API ===");

  // Wi-Fi + serveur
  WiFi.mode(WIFI_AP_STA);                 // point d'acces ET connexion a Internet
  WiFi.softAP("ESP32-TEST", "12345678");  // page camera : http://192.168.4.1
  WiFi.setSleep(false);                              // pas d'economie d'energie Wi-Fi
  esp_wifi_set_inactive_time(WIFI_IF_AP, AP_INACTIVE_S);  // delai d'inactivite du point d'acces
  Serial.println("[0] Wi-Fi ESP32-TEST / 12345678  ->  http://192.168.4.1");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  server.on("/", handleRoot);
  server.on("/status", handleStatus);
  server.on("/capture", handleCapture);
  server.on("/image.bmp", handleImage);
  server.on("/barres", handleBarres);
  server.on("/objet", handleObjet);
  server.on("/reprendre", handleReprendre);
  server.begin();
  Serial.printf("[0] Connexion a \"%s\" en cours (en arriere-plan)...\n", WIFI_SSID);
  Serial.printf("[0] API du modele : http://%s:%u%s\n", API_HOST, API_PORT, API_PATH);

  pinMode(MOTOR_PIN, OUTPUT);
  motor(false);
  pinMode(BTN_PIN, INPUT_PULLUP);
  pinMode(SOS_PIN, INPUT_PULLUP);

  // Broches camera
  pinMode(PCLK, INPUT);
  pinMode(VSYNC, INPUT);
  pinMode(HREF, INPUT);
  for (int i = 0; i < 8; i++) pinMode(DP[i], INPUT);

  // Bus I2C
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(100);

  // Scan du bus pour diagnostiquer
  Serial.print("Scan I2C :");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf(" 0x%02X", a);
  }
  Serial.println();

  // 1) Moteur : petite vibration de test
  Serial.println("[1] Moteur : vibration de 300 ms");
  motor(true);
  delay(300);
  motor(false);

  // 2) ToF d'abord (le bus lui appartient par defaut)
  okTof = lox.begin(0x29, false, &Wire);
  Wire.setClock(100000);
  Serial.println(okTof ? "[2] ToF VL53L0X : OK" : "[2] ToF VL53L0X : NON DETECTE (SDA=21, SCL=22, VCC, GND)");
  Serial.printf("    Alerte si distance < %d mm\n", alertLimit());

  // 3) Horloge puis camera
  startXCLK(XCLK, 10000000);
  delay(100);
  bool camOK = initCamera();
  Serial.println(camOK ? "[3] Camera OV7670 : OK" : "[3] Camera OV7670 : NON DETECTEE");

  busToTof();                   // le bus revient au ToF

  // Blynk : la connexion est geree dans loop() (ne bloque pas le demarrage)
  Blynk.config(BLYNK_AUTH_TOKEN);

  Serial.println("Appuie sur le bouton (GPIO19) pour capturer une image.");
}

void loop() {
  static uint32_t lastTof = 0, lastPrint = 0, lastBtn = 0, lastRetry = 0, lastBlynkTry = 0;
  static bool btnWas = false;
  static bool wifiAnnonce = false;
  uint32_t now = millis();

  server.handleClient();
  gestionSOS(now);            // bouton SOS (appui long)

  // Resultat du modele recu par la tache d'analyse
  if (resultatPret) {
    resultatPret = false;
    publierResultat();
  }

  if (!wifiAnnonce && WiFi.status() == WL_CONNECTED) {
    wifiAnnonce = true;
    Serial.print("Wi-Fi Internet connecte, IP : ");
    Serial.println(WiFi.localIP());
  }

  // Distance : pas de lecture tant que le bouton est appuye ou juste apres une capture
  distanceFigee = mesureBloquee || (digitalRead(BTN_PIN) == LOW) || ((int32_t)(figeJusqua - now) > 0);

  // Nouvelle tentative d'init du ToF toutes les 2 s s'il est absent
  if (!okTof && !distanceFigee && busOwner == BUS_TOF && now - lastRetry > 2000) {
    lastRetry = now;
    okTof = lox.begin(0x29, false, &Wire);
    Wire.setClock(100000);
  }
  if (okTof && !distanceFigee && busOwner == BUS_TOF && now - lastTof >= 80) {
    lastTof = now;
    VL53L0X_RangingMeasurementData_t m;
    lox.rangingTest(&m, false);
    dist = (m.RangeStatus != 4) ? m.RangeMilliMeter : -1;
    level = levelOf(dist);
  }
  updateMotor();              // vibre selon la distance (la derniere si figee)

  // Blynk : connexion permanente (reconnexion automatique) + envoi des valeurs
  if (WiFi.status() == WL_CONNECTED) {
    if (Blynk.connected()) {
      Blynk.run();
      sendBlynk();
    } else if (now - lastBlynkTry > 5000) {
      lastBlynkTry = now;
      Serial.println("Blynk : connexion en cours...");
      Blynk.connect(2000);
    }
  }

  // Bouton : capture d'une image
  bool pressed = (digitalRead(BTN_PIN) == LOW);
  if (pressed && !btnWas && now - lastBtn > 300) {
    lastBtn = now;
    if (mesureBloquee) {                    // 2e appui : on reprend la mesure
      mesureBloquee = false;
      Serial.println("Bouton : mesure reprise");
    } else {                                // 1er appui : capture, distance figee, envoi au modele
      Serial.println("Bouton : capture en cours...");
      bool ok = doCapture();
      if (ok) Serial.printf("Image capturee (n=%lu). Envoi au modele...\n", (unsigned long)captureCount);
      else Serial.println("Erreur capture : " + lastErr);
      confirmBuzz(ok);
    }
  }
  btnWas = pressed;

  // Affichage
  if (now - lastPrint >= 500) {
    lastPrint = now;
    if (dist > 0) Serial.printf("Distance : %d mm | hauteur estimee : %d mm | niveau : %s\n",
                                dist, hitHeight(dist), levelName());
    else Serial.println("Distance : hors portee");
  }
}