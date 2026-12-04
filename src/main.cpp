// Flipper0 - partie Apprenti A (CC1101 433 MHz sur M5Stack Tab5)
//   A03 : verification du raccordement + pilote CC1101 (RadioLib 8.0.0) adapte a la Tab5
//   A04 : scan RSSI 433,05-434,79 MHz avec 3 profils de reglage, mesures repetees
//   A05 : capture RAW (impulsions OOK) et paquets FSK, horodates, sortie CSV
//
// Commandes dans le moniteur serie (115200 bauds) :
//   t = test raccordement    s = scan RSSI    r = capture RAW
//   p = capture paquets      x = stop         h = aide

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include "esp_timer.h"
#include "ihm.h"
#include "radio_interface.h"
#include <cmath>

constexpr bool SIMULATE_RADIO = true;

static RawRxState rawRxState = RawRxState::IDLE;
static uint32_t rawDemoStartMs = 0;

static FskRxState fskRxState = FskRxState::IDLE;
static uint32_t fskDemoStartMs = 0;

bool radioIsSimulated() {
    return SIMULATE_RADIO;
}

// ===================== Broches Tab5 =====================
#define PIN_SCK    5    // M5-Bus broche 11 <- SCK du CC1101
#define PIN_MISO   19   // M5-Bus broche 9  <- MISO (GDO1) du CC1101
#define PIN_MOSI   18   // M5-Bus broche 7  <- MOSI du CC1101
#define PIN_CSN    2    // M5-Bus broche 21 <- CSN du CC1101
#define PIN_GDO0   3    // M5-Bus broche 19 <- GDO0 du CC1101
// GDO2 du CC1101 : non utilise (laisser en l'air)
// VCC du CC1101 : 3,3 V UNIQUEMENT (M5-Bus broche 12) - GND : M5-Bus broche 1

// ===================== Reglages radio =====================
#define FREQ_CENTRE_HZ   433920000UL
#define DEBIT_BPS        4800
#define DEVIATION_HZ     5000
#define BANDE_RX_HZ      203000      // RAW : large pour la derive des telecommandes
#define PUISSANCE_DBM    10

// ===================== Reglages scan (A04) =====================
#define SCAN_DEBUT_HZ    433050000UL
#define SCAN_FIN_HZ      434790000UL
#define SCAN_PAS_HZ      25000UL
#define SCAN_ECHANTILLONS 8          // lectures RSSI par frequence
#define SCAN_PASSES      5           // balayages repetes par profil
const uint32_t PROFILS_BW[] = { 58000, 135000, 325000 };
const uint8_t NB_PROFILS = 3;

// ===================== Reglages capture RAW (A05) =====================
#define SEUIL_RSSI_DBM   -80.0       // au-dessus : un signal est present
#define FIN_TRAME_MS     10          // signal absent depuis 10 ms : fin de trame
#define MAX_FRONTS       2048
#define MIN_FRONTS       16          // en dessous : bruit, trame ignoree

// Pilote CC1101 de RadioLib, adapte : on rend accessible l'ecriture/lecture de registre
// (fonctions "protected" dans RadioLib) pour le test de raccordement A03
class CC1101Flipper : public CC1101
{
public:
  CC1101Flipper(Module* m) : CC1101(m) {}
  using CC1101::SPIsetRegValue;
};

CC1101Flipper radio(new Module(PIN_CSN, PIN_GDO0, RADIOLIB_NC, RADIOLIB_NC, SPI));

enum Mode { ATTENTE, RAW, PAQUETS };
Mode mode = ATTENTE;

// ----- RAW : rempli par l'interruption sur GDO0 -----
volatile int32_t  fronts[MAX_FRONTS];     // duree signee en us : + = niveau haut, - = niveau bas
volatile uint16_t nbFronts = 0;
volatile uint32_t nbDebordements = 0;
volatile uint32_t dernierFrontUs = 0;
volatile bool     enregistrement = false;
int64_t debutTrameUs = 0;
float   rssiMaxTrame = -130.0;
uint32_t dernierSignalMs = 0;
uint32_t numeroTrame = 0;

// ----- PAQUETS : drapeau leve par l'interruption -----
volatile bool paquetRecu = false;

// ----- Interruptions actives (pour ne detacher que ce qui est attache) -----
bool interruptionGDO0 = false;
bool interruptionPaquet = false;

// ============================================================
//                      Outils
// ============================================================
int64_t tempsUs() { return esp_timer_get_time(); }

void afficherCode(const char* etape, int code)
{
  Serial.printf("# %-22s : %s (code %d)\n", etape, code == RADIOLIB_ERR_NONE ? "OK" : "ERREUR", code);
}

int configurerBase(uint32_t bandeRxHz)
{
  ConfigFSK_t cfg;
  cfg.frequency = FREQ_CENTRE_HZ;
  cfg.bitRate = DEBIT_BPS;
  cfg.frequencyDeviation = DEVIATION_HZ;
  cfg.receiverBandwidth = bandeRxHz;
  cfg.power = PUISSANCE_DBM;
  int code = radio.begin(cfg);
  if (code != RADIOLIB_ERR_NONE) return code;
  return radio.setPromiscuousMode(false);
}

void attacherGDO0(void (*fonction)(void))
{
  attachInterrupt(digitalPinToInterrupt(PIN_GDO0), fonction, CHANGE);
  interruptionGDO0 = true;
}

void detacherGDO0()
{
  if (interruptionGDO0) detachInterrupt(digitalPinToInterrupt(PIN_GDO0));
  interruptionGDO0 = false;
}

void arreter()
{
  detacherGDO0();
  if (interruptionPaquet) radio.clearGdo0Action();
  interruptionPaquet = false;
  enregistrement = false;
  radio.standby();
  mode = ATTENTE;
}

void aide()
{
  Serial.println();
  Serial.println("# ===== Flipper0 - CC1101 433 MHz =====");
  Serial.println("# t : test du raccordement (A03)");
  Serial.println("# s : scan RSSI 433 MHz, 3 profils x 5 passes (A04)");
  Serial.println("# r : capture RAW horodatee (A05)");
  Serial.println("# p : capture paquets FSK horodatee (A05)");
  Serial.println("# x : stop");
  Serial.println("# h : cette aide");
}

// ============================================================
//            A03 - Verification du raccordement
// ============================================================
volatile uint32_t compteurFrontsTest = 0;
void IRAM_ATTR compterFront() { compteurFrontsTest = compteurFrontsTest + 1; }

// Diagnostic sans RadioLib : on parle directement a la puce pour savoir quel fil pose probleme
void diagnosticBrut()
{
  Serial.println("# --- Diagnostic brut ---");

  // a) CHIP_RDYn : quand CSN passe a 0, le CC1101 met MISO a 0 des qu'il est pret
  SPI.end();
  pinMode(PIN_CSN, OUTPUT);
  pinMode(PIN_MISO, INPUT_PULLUP);
  digitalWrite(PIN_CSN, HIGH);
  delay(1);
  int misoRepos = digitalRead(PIN_MISO);
  digitalWrite(PIN_CSN, LOW);
  delay(1);
  int misoSelection = digitalRead(PIN_MISO);
  digitalWrite(PIN_CSN, HIGH);
  Serial.printf("# a) MISO avec CSN=1 : %d   MISO avec CSN=0 : %d\n", misoRepos, misoSelection);
  if (misoSelection == 0)
    Serial.println("#    -> la puce repond sur MISO : alimentation, CSN et MISO OK");
  else
    Serial.println("#    -> MISO reste a 1 : puce non alimentee (VCC/GND), fil CSN ou fil MISO");

  // b) Lecture brute des registres PARTNUM (0xF0) et VERSION (0xF1)
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CSN);
  pinMode(PIN_CSN, OUTPUT);
  SPISettings reglages(1000000, MSBFIRST, SPI_MODE0);
  uint8_t valeurs[2];
  for (int i = 0; i < 2; i++)
  {
    SPI.beginTransaction(reglages);
    digitalWrite(PIN_CSN, LOW);
    delayMicroseconds(50);
    SPI.transfer(0xF0 + i);
    valeurs[i] = SPI.transfer(0x00);
    digitalWrite(PIN_CSN, HIGH);
    SPI.endTransaction();
  }
  Serial.printf("# b) PARTNUM lu : 0x%02X (attendu 0x00)   VERSION lu : 0x%02X (attendu 0x14)\n", valeurs[0], valeurs[1]);
  if (valeurs[1] == 0xFF)
    Serial.println("#    -> 0xFF : MISO toujours a 1 -> fil MISO, CSN, ou puce non alimentee");
  else if (valeurs[1] == 0x00)
    Serial.println("#    -> 0x00 : MISO toujours a 0 -> fil SCK ou MOSI (la puce ne recoit pas l'adresse)");
  else if (valeurs[1] == 0x14 || valeurs[1] == 0x04 || valeurs[1] == 0x17 || valeurs[1] == 0x03)
    Serial.println("#    -> puce reconnue en brut : le probleme vient de la config RadioLib, envoie-moi ce log");
  else
    Serial.println("#    -> valeur bizarre : faux contact ou fils trop longs, verifier le cablage");
}

void testRaccordement()
{
  arreter();
  Serial.println("\n# ===== A03 : test du raccordement =====");
  Serial.printf("# Broches : SCK=G%d MISO=G%d MOSI=G%d CSN=G%d GDO0=G%d\n", PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CSN, PIN_GDO0);
  bool toutOk = true;

  // 1) SPI : le pilote lit le registre VERSION et configure la puce
  int code = configurerBase(BANDE_RX_HZ);
  afficherCode("1. begin (SPI + config)", code);
  if (code == RADIOLIB_ERR_CHIP_NOT_FOUND)
  {
    Serial.println("#    -> puce introuvable, diagnostic :");
    diagnosticBrut();
    return;
  }
  if (code != RADIOLIB_ERR_NONE) return;

  // 2) Version de la puce
  int version = radio.getChipVersion();
  Serial.printf("# 2. registre VERSION    : 0x%02X ", version);
  if (version == RADIOLIB_CC1101_VERSION_CURRENT) Serial.println("(CC1101 officiel)");
  else if (version == RADIOLIB_CC1101_VERSION_LEGACY) Serial.println("(CC1101 ancienne revision)");
  else Serial.println("(clone compatible)");

  // 3) Ecriture + relecture : SPIsetRegValue relit le registre et compare
  int c1 = radio.SPIsetRegValue(RADIOLIB_CC1101_REG_SYNC1, 0x55);
  int c2 = radio.SPIsetRegValue(RADIOLIB_CC1101_REG_SYNC1, 0xAA);
  afficherCode("3. ecriture/relecture", (c1 != RADIOLIB_ERR_NONE) ? c1 : c2);
  if (c1 != RADIOLIB_ERR_NONE || c2 != RADIOLIB_ERR_NONE)
  {
    Serial.println("#    -> lecture OK mais ecriture KO : verifier MOSI");
    toutOk = false;
  }
  configurerBase(BANDE_RX_HZ);   // remet le mot de synchro d'origine

  // 4) Fil GDO0 : en mode RAW OOK, GDO0 recopie le bruit -> il doit bouger
  radio.setOOK(true);
  radio.receiveDirect();
  compteurFrontsTest = 0;
  attacherGDO0(compterFront);
  delay(500);
  detacherGDO0();
  Serial.printf("# 4. fronts sur GDO0     : %lu en 500 ms ", (unsigned long)compteurFrontsTest);
  if (compteurFrontsTest > 0) Serial.println("-> fil GDO0 OK");
  else { Serial.println("-> aucun : verifier le fil GDO0"); toutOk = false; }

  // 5) RSSI : une valeur entre -120 et -40 dBm sans emetteur proche = chaine RX vivante
  float rssi = radio.getRSSI();
  Serial.printf("# 5. RSSI a vide         : %.0f dBm %s\n", rssi,
                (rssi > -125 && rssi < -40) ? "-> chaine de reception OK" : "-> valeur anormale");

  radio.standby();
  Serial.println(toutOk ? "# RESULTAT A03 : raccordement OK" : "# RESULTAT A03 : probleme, voir ci-dessus");
}

// ============================================================
//            A04 - Scan RSSI et comparaison des reglages
// ============================================================
float mesurerRSSI(uint32_t freqHz, float* rssiMax)
{
  radio.setFrequency(freqHz);
  radio.receiveDirect();          // relance la reception (calibration auto du synthetiseur)
  delay(2);                       // temps de calibration + stabilisation de l'AGC
  float somme = 0;
  *rssiMax = -130;
  for (int i = 0; i < SCAN_ECHANTILLONS; i++)
  {
    float r = radio.getRSSI();
    somme += r;
    if (r > *rssiMax) *rssiMax = r;
    delayMicroseconds(250);
  }
  return somme / SCAN_ECHANTILLONS;
}

bool radioScanStart(uint8_t profile) {
    if (profile >= NB_PROFILS ||
        radioRawIsRunning() ||
        radioFskIsRunning()) {
        return false;
    }

    if (SIMULATE_RADIO) return true;

    arreter();

    int code = configurerBase(PROFILS_BW[profile]);

    if (code == RADIOLIB_ERR_NONE) {
        code = radio.setOOK(true);
    }

    if (code != RADIOLIB_ERR_NONE) {
        arreter();
        return false;
    }

    return true;
}

float radioScanMeasure(uint32_t frequencyHz, float* rssiMax) {
if (SIMULATE_RADIO) {

        delay(4);

        float distance =
            (static_cast<float>(frequencyHz) - 433920000.0f)
            / 100000.0f;

        float rssi =
            -110.0f + 60.0f * expf(-0.5f * distance * distance);

        *rssiMax = rssi + 3.0f;

        return rssi;
    }

    return mesurerRSSI(frequencyHz, rssiMax);
}

void radioScanStop() {
    if (SIMULATE_RADIO) return;

    arreter();
}

void scanRSSI()
{
  arreter();
  Serial.println("\n# ===== A04 : scan RSSI 433,05 - 434,79 MHz =====");
  Serial.println("SCAN;profil;bande_rx_hz;passe;freq_hz;rssi_moy_dbm;rssi_max_dbm");

  for (uint8_t p = 0; p < NB_PROFILS; p++)
  {
    int code = configurerBase(PROFILS_BW[p]);
    if (code != RADIOLIB_ERR_NONE) { afficherCode("configuration profil", code); return; }
    radio.setOOK(true);

    float plancherTotal = 0, picMax = -130;
    uint32_t freqPic = 0, nbMesures = 0;
    int64_t t0 = tempsUs();

    for (uint8_t passe = 1; passe <= SCAN_PASSES; passe++)
    {
      for (uint32_t f = SCAN_DEBUT_HZ; f <= SCAN_FIN_HZ; f += SCAN_PAS_HZ)
      {
        float rMax;
        float rMoy = mesurerRSSI(f, &rMax);
        Serial.printf("SCAN;P%u;%lu;%u;%lu;%.1f;%.1f\n", p + 1, (unsigned long)PROFILS_BW[p], passe,
                      (unsigned long)f, rMoy, rMax);
        plancherTotal += rMoy;
        nbMesures++;
        if (rMax > picMax) { picMax = rMax; freqPic = f; }
        if (Serial.available() && Serial.peek() == 'x') { arreter(); return; }
      }
    }

    float dureeBalayage = (tempsUs() - t0) / 1000.0 / SCAN_PASSES;
    Serial.printf("# Profil P%u (bande RX %lu Hz) : niveau moyen %.1f dBm, pic %.1f dBm a %lu Hz, %.0f ms par balayage\n",
                  p + 1, (unsigned long)PROFILS_BW[p], plancherTotal / nbMesures, picMax,
                  (unsigned long)freqPic, dureeBalayage);
  }
  radio.standby();
  Serial.println("# Scan termine");
}

// ============================================================
//            A05 - Capture RAW horodatee
// ============================================================
void IRAM_ATTR surFrontGDO0()
{
  uint32_t maintenant = micros();
  if (!enregistrement) { dernierFrontUs = maintenant; return; }

  int32_t duree = (int32_t)(maintenant - dernierFrontUs);
  dernierFrontUs = maintenant;
  if (digitalRead(PIN_GDO0) == HIGH) duree = -duree;   // on vient de passer a 1 : l'impulsion finie etait basse

  if (nbFronts < MAX_FRONTS)
  {
    fronts[nbFronts] = duree;
    nbFronts = nbFronts + 1;
  }
  else nbDebordements = nbDebordements + 1;
}

void demarrerRAW()
{
  arreter();
  int code = configurerBase(BANDE_RX_HZ);
  if (code == RADIOLIB_ERR_NONE) code = radio.setOOK(true);
  if (code == RADIOLIB_ERR_NONE) code = radio.receiveDirect();
  afficherCode("demarrage RAW", code);
  if (code != RADIOLIB_ERR_NONE) return;

  nbFronts = 0;
  nbDebordements = 0;
  enregistrement = false;
  attacherGDO0(surFrontGDO0);
  mode = RAW;
  Serial.println("RAW;num;t_us;rssi_max_dbm;nb_fronts;debordements;durees_us(+haut/-bas)");
}

static void publierCaptureRAW(
    const int32_t* data,
    uint16_t n,
    uint32_t perdus,
    float rssiMax,
    int64_t timestamp
) {

    if (n < MIN_FRONTS) return;

    numeroTrame++;

    // Capture demandee depuis l'IHM
    if (rawRxState == RawRxState::WAITING) {

        // Arret apres reception d'une capture
        if (!SIMULATE_RADIO) {
            arreter();
        }

        bool success = setRawCapture(
            data,
            n,
            rssiMax,
            perdus,
            numeroTrame,
            timestamp
        );

        rawRxState = success ?
            RawRxState::COMPLETE :
            RawRxState::ERROR;
    }

    // Conservation des sorties serie originales
    Serial.printf(
        "RAW;%lu;%lld;%.0f;%u;%lu;",
        (unsigned long)numeroTrame,
        (long long)timestamp,
        rssiMax,
        (unsigned)n,
        (unsigned long)perdus
    );

    for (uint16_t i = 0; i < n; i++) {
        Serial.printf("%ld ", (long)data[i]);
    }

    Serial.println();
}

void envoyerTrameRAW()
{
    static int32_t copie[MAX_FRONTS];

    noInterrupts();

    uint16_t n = nbFronts;
    uint32_t perdus = nbDebordements;

    for (uint16_t i = 0; i < n; i++) {
        copie[i] = fronts[i];
    }

    nbFronts = 0;
    nbDebordements = 0;

    interrupts();

    publierCaptureRAW(
        copie,
        n,
        perdus,
        rssiMaxTrame,
        debutTrameUs
    );
}

void gererRAW()
{
  static uint32_t derniereLecture = 0;
  if (millis() - derniereLecture < 1) return;
  derniereLecture = millis();

  float rssi = radio.getRSSI();

  if (rssi >= SEUIL_RSSI_DBM)
  {
    if (!enregistrement)
    {
      noInterrupts();
      nbFronts = 0;
      nbDebordements = 0;
      dernierFrontUs = micros();
      enregistrement = true;
      interrupts();
      debutTrameUs = tempsUs();
      rssiMaxTrame = rssi;
    }
    if (rssi > rssiMaxTrame) rssiMaxTrame = rssi;
    dernierSignalMs = millis();
  }
  else if (enregistrement && millis() - dernierSignalMs > FIN_TRAME_MS)
  {
    enregistrement = false;
    envoyerTrameRAW();
  }
}

bool radioRawStart() {

    if (radioRawIsRunning() ||
        radioFskIsRunning() ||
        isScannerRunning()) {

        return false;
    }

    if (SIMULATE_RADIO) {

        rawDemoStartMs = millis();

    } else {

        demarrerRAW();

        if (mode != RAW) {
            arreter();
            rawRxState = RawRxState::ERROR;
            return false;
        }
    }

    rawRxState = RawRxState::WAITING;

    return true;
}

void radioRawStop() {

    if (rawRxState == RawRxState::WAITING &&
        !SIMULATE_RADIO) {

        arreter();
    }

    rawRxState = RawRxState::IDLE;
}

bool radioRawIsRunning() {
    return rawRxState == RawRxState::WAITING;
}

// Génération d'une trame RAW simulée

static void generateDemoRawCapture() {

    constexpr int32_t T = 350;
    constexpr uint32_t frame = 0xA5B32C;
    constexpr int REPETITIONS = 3;
    constexpr int NB_BITS = 24;

    int32_t demo[1 + REPETITIONS * (2 + 2 * NB_BITS)];
    uint16_t index = 0;

    demo[index++] = -180;

    for (int r = 0; r < REPETITIONS; r++) {

        demo[index++] = T;
        demo[index++] = -31 * T;

        for (int bit = NB_BITS - 1; bit >= 0; bit--) {

            bool value = (frame >> bit) & 1;

            demo[index++] = value ? 3 * T : T;
            demo[index++] = value ? -T : -3 * T;
        }
    }

    index--;

    publierCaptureRAW(
        demo,
        index,
        0,
        -54.0f,
        tempsUs()
    );
}

RawRxState radioRawPoll() {

    if (SIMULATE_RADIO &&
        rawRxState == RawRxState::WAITING) {

        if (millis() - rawDemoStartMs >= 700) {
            generateDemoRawCapture();
        }
    }

    return rawRxState;
}

// ============================================================
//            A05 - Capture paquets FSK horodatee
// ============================================================
void IRAM_ATTR surPaquet() { paquetRecu = true; }

void demarrerPaquets()
{
  arreter();
  int code = configurerBase(135000);
  if (code == RADIOLIB_ERR_NONE) code = radio.packetMode();
  if (code == RADIOLIB_ERR_NONE)
  {
    radio.setGdo0Action(surPaquet, RISING);
    interruptionPaquet = true;
    paquetRecu = false;
    code = radio.startReceive();
  }
  afficherCode("demarrage paquets", code);
  if (code != RADIOLIB_ERR_NONE) return;
  mode = PAQUETS;
  Serial.println("PKT;num;t_us;rssi_dbm;lqi;longueur;crc_ok;donnees_hex");
}

static void publierPaquetFSK(
    const uint8_t* data,
    size_t longueur,
    size_t longueurOriginale,
    float rssi,
    uint8_t lqi,
    bool crcOK,
    int64_t timestamp
) {

    numeroTrame++;

    // Reception demandee par l'IHM
    if (fskRxState == FskRxState::WAITING) {

        if (!SIMULATE_RADIO) {
            arreter();
        }

        bool success = setFskCapture(
            data,
            longueur,
            longueurOriginale,
            rssi,
            lqi,
            crcOK,
            numeroTrame,
            timestamp
        );

        fskRxState = success ?
            FskRxState::COMPLETE :
            FskRxState::ERROR;
    }

    // Conservation du format CSV original
    Serial.printf(
        "PKT;%lu;%lld;%.1f;%u;%u;%d;",
        (unsigned long)numeroTrame,
        (long long)timestamp,
        rssi,
        (unsigned)lqi,
        (unsigned)longueur,
        crcOK ? 1 : 0
    );

    for (size_t i = 0; i < longueur; i++) {
        Serial.printf("%02X", (unsigned)data[i]);
    }

    Serial.println();
}

void gererPaquets()
{
  if (!paquetRecu) return;

  paquetRecu = false;

  int64_t t = tempsUs();

    // La FIFO doit contenir le paquet complet : longueur + donnees + statuts.
    uint8_t donnees[64] = {};

    size_t longueurOriginale = radio.getPacketLength();
    if (longueurOriginale > RADIOLIB_CC1101_FIFO_SIZE - 3) {
        afficherCode("longueur paquet", RADIOLIB_ERR_PACKET_TOO_LONG);
        radio.finishReceive();
        if (fskRxState == FskRxState::WAITING) {
            arreter();
            fskRxState = FskRxState::ERROR;
        } else if (mode == PAQUETS) {
            int restartCode = radio.startReceive();
            if (restartCode != RADIOLIB_ERR_NONE) {
                afficherCode("relance paquets", restartCode);
                arreter();
            }
        }
        return;
    }

    size_t longueur = longueurOriginale;
    int code = radio.readData(donnees, longueurOriginale);

    if (code == RADIOLIB_ERR_NONE ||
        code == RADIOLIB_ERR_CRC_MISMATCH) {

        float rssi = radio.getRSSI();
        uint8_t lqi = radio.getLQI();

        publierPaquetFSK(
            donnees,
            longueur,
            longueurOriginale,
            rssi,
            lqi,
            code == RADIOLIB_ERR_NONE,
            t
        );

    } else {

        afficherCode("lecture paquet", code);

        if (fskRxState == FskRxState::WAITING) {

            arreter();
            fskRxState = FskRxState::ERROR;
        }
    }

    // Relance uniquement en reception continue
    if (mode == PAQUETS) {

        int restartCode = radio.startReceive();

        if (restartCode != RADIOLIB_ERR_NONE) {
            afficherCode("relance paquets", restartCode);
            arreter();
        }
    }
}

bool radioFskStart() {

    if (radioFskIsRunning() ||
        radioRawIsRunning() ||
        isScannerRunning()) {

        return false;
    }

    if (SIMULATE_RADIO) {

        fskDemoStartMs = millis();

    } else {

        demarrerPaquets();

        if (mode != PAQUETS) {

            arreter();
            fskRxState = FskRxState::ERROR;

            return false;
        }
    }

    fskRxState = FskRxState::WAITING;

    return true;
}

void radioFskStop() {

    if (fskRxState == FskRxState::WAITING &&
        !SIMULATE_RADIO) {

        arreter();
    }

    fskRxState = FskRxState::IDLE;
}

bool radioFskIsRunning() {

    return fskRxState == FskRxState::WAITING;
}

static void generateDemoFskPacket() {

    const uint8_t demo[] = {
        0xA5, 0x32, 0xFF, 0x01,
        0x04, 0xB2, 0x8C, 0x00,
        0x10, 0x22, 0x33, 0x44,
        0x55, 0x66, 0x77, 0x88,
        0x99, 0xAA, 0xBB, 0xCC
    };

    publierPaquetFSK(
        demo,
        sizeof(demo),
        sizeof(demo),
        -62.5f,
        35,
        true,
        tempsUs()
    );
}

FskRxState radioFskPoll() {

    if (SIMULATE_RADIO &&
        fskRxState == FskRxState::WAITING) {

        if (millis() - fskDemoStartMs >= 700) {

            generateDemoFskPacket();
        }
    }

    return fskRxState;
}

// ============================================================
//                      setup / loop
// ============================================================
void setup()
{
  Serial.begin(115200);
  delay(2000);
  initIHM();
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CSN);
  pinMode(PIN_GDO0, INPUT);
  aide();
}

void loop()
{
    // ============ Commandes serie ============

    if (Serial.available()) {

        char c = Serial.read();

        if (c == '\n' || c == '\r') {
            // Ignorer
        }

        else if (c == 'h') {
            aide();
        }

        // Scanner IHM actif
        else if (isScannerRunning()) {

            if (c == 'x') {
                stopScanner();
            } else {
                Serial.println(
                    "Radio busy: scanner"
                );
            }
        }

        // Acquisition RAW IHM active
        else if (radioRawIsRunning()) {

            if (c == 'x') {
                radioRawStop();
            } else {
                Serial.println(
                    "Radio busy: RAW capture"
                );
            }
        }

        // Acquisition FSK IHM active
        else if (radioFskIsRunning()) {

            if (c == 'x') {
                radioFskStop();
            } else {
                Serial.println(
                    "Radio busy: FSK capture"
                );
            }
        }

        // Pas d'acces au CC1101 en simulation
        else if (SIMULATE_RADIO) {

            Serial.println(
                "Radio commands disabled in simulation"
            );
        }

        // Commandes originales 
        else {

            if (c == 't') testRaccordement();
            else if (c == 's') scanRSSI();
            else if (c == 'r') demarrerRAW();
            else if (c == 'p') demarrerPaquets();
            else if (c == 'x') arreter();
        }
    }

    // ============ Acquisition radio ============

    if (!SIMULATE_RADIO) {

        if (mode == RAW) {
            gererRAW();
        }
        else if (mode == PAQUETS) {
            gererPaquets();
        }
    }

    // ============ Interface graphique ============

    updateIHM();
}