// =====================================================================
//  Flipper0 - Partie A (CC1101 433 MHz sur M5Stack Tab5)
//    A03 : test du raccordement            -> commande t
//    A04 : scan RSSI, 3 reglages compares  -> commande s
//    A04 : recherche de frequence en direct -> commande f
//    A05 : capture RAW horodatee           -> commande r
//    A05 : capture paquets FSK horodatee   -> commande p
//    B03 : tests du decodeur sans radio    -> commande d
//  Pendant une capture ou un scan : x = stop
// =====================================================================

#include <Arduino.h>
#include <M5Unified.h>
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

// =====================================================================
//                              Outils
// =====================================================================
int64_t tempsUs() { return esp_timer_get_time(); }

void afficher(const char* etape, int code)
{
  Serial.printf("# %-24s : %s (code %d)\n", etape, code == RADIOLIB_ERR_NONE ? "OK" : "ERREUR", code);
}

// x tape dans le moniteur = arreter la mesure en cours
bool stopDemande()
{
  return Serial.available() && Serial.read() == 'x';
}

// Demarre le CC1101 avec nos reglages
int demarrerRadio(uint32_t bandeRxHz)
{
  ConfigFSK_t cfg;
  cfg.frequency = frequenceCible;
  cfg.bitRate = DEBIT_BPS;
  cfg.frequencyDeviation = DEVIATION_HZ;
  cfg.receiverBandwidth = bandeRxHz;
  cfg.power = PUISSANCE_DBM;
  int code = radio.begin(cfg);
  if (code != RADIOLIB_ERR_NONE) return code;
  return radio.setPromiscuousMode(false);
}

// Passe en reception OOK brute : GDO0 recopie le signal demodule
// L'AGC est regle pour l'OOK (valeurs du preset AM650 du Flipper Zero)
int passerEnOOK()
{
  int code = radio.setOOK(true);
  if (code == RADIOLIB_ERR_NONE) code = radio.SPIsetRegValue(RADIOLIB_CC1101_REG_AGCCTRL2, 0x07);
  if (code == RADIOLIB_ERR_NONE) code = radio.SPIsetRegValue(RADIOLIB_CC1101_REG_AGCCTRL1, 0x00);
  if (code == RADIOLIB_ERR_NONE) code = radio.SPIsetRegValue(RADIOLIB_CC1101_REG_AGCCTRL0, 0x91);
  if (code == RADIOLIB_ERR_NONE) code = radio.SPIsetRegValue(RADIOLIB_CC1101_REG_FREND1, 0xB6);
  if (code == RADIOLIB_ERR_NONE) code = radio.receiveDirectAsync();
  return code;
}

// Moyenne de plusieurs lectures RSSI
float moyenneRSSI(int lectures, int pauseUs)
{
  float somme = 0;
  for (int i = 0; i < lectures; i++)
  {
    somme += radio.getRSSI();
    delayMicroseconds(pauseUs);
  }
  return somme / lectures;
}

// =====================================================================
//                    A03 - Test du raccordement
// =====================================================================
volatile uint32_t nbFrontsTest = 0;
void IRAM_ATTR compterFront() { nbFrontsTest = nbFrontsTest + 1; }

void testRaccordement()
{
  Serial.println("\n# ===== A03 : test du raccordement =====");

  // 1) Le pilote lit le registre VERSION et configure la puce
  int code = demarrerRadio(BANDE_RAW_HZ);
  afficher("1. puce detectee", code);
  if (code != RADIOLIB_ERR_NONE)
  {
    Serial.println("#    -> verifier VCC 3,3 V, GND, SCK, MISO, MOSI, CSN");
    return;
  }
  Serial.printf("# 2. registre VERSION      : 0x%02X (0x14 = CC1101 officiel)\n", radio.getChipVersion());

  // 3) Ecriture puis relecture d'un registre : teste le fil MOSI
  int c1 = radio.SPIsetRegValue(RADIOLIB_CC1101_REG_SYNC1, 0x55);
  int c2 = radio.SPIsetRegValue(RADIOLIB_CC1101_REG_SYNC1, 0xAA);
  afficher("3. ecriture/relecture", (c1 != RADIOLIB_ERR_NONE) ? c1 : c2);

  // 4) En OOK brut, GDO0 bouge avec le bruit : teste le fil GDO0
  demarrerRadio(BANDE_RAW_HZ);
  passerEnOOK();
  nbFrontsTest = 0;
  attachInterrupt(digitalPinToInterrupt(PIN_GDO0), compterFront, CHANGE);
  delay(500);
  detachInterrupt(digitalPinToInterrupt(PIN_GDO0));
  Serial.printf("# 4. fronts sur GDO0       : %lu en 500 ms %s\n", (unsigned long)nbFrontsTest,
                nbFrontsTest > 0 ? "-> fil GDO0 OK" : "-> aucun : verifier le fil GDO0");

  // 5) RSSI a vide : une valeur normale prouve que la reception fonctionne
  float rssi = moyenneRSSI(20, 1000);
  Serial.printf("# 5. RSSI a vide           : %.0f dBm %s\n", rssi,
                (rssi > -125 && rssi < -40) ? "-> reception OK" : "-> valeur anormale");
  radio.standby();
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
  Serial.println("\n# ===== A04 : scan RSSI 433,05 - 434,79 MHz =====");
  Serial.println("SCAN;reglage;bande_rx_hz;passe;freq_hz;rssi_moy_dbm;rssi_max_dbm");

  for (int r = 0; r < 3; r++)
  {
    int code = demarrerRadio(BANDES_SCAN[r]);
    if (code != RADIOLIB_ERR_NONE) { afficher("demarrage scan", code); return; }
    radio.setOOK(true);

    float somme = 0, pic = -130;
    uint32_t freqPic = 0, nb = 0;

    for (int passe = 1; passe <= SCAN_PASSES; passe++)
    {
      for (uint32_t f = SCAN_DEBUT_HZ; f <= SCAN_FIN_HZ; f += SCAN_PAS_HZ)
      {
        radio.setFrequency(f);
        radio.receiveDirectAsync();   // relance la reception sur la nouvelle frequence
        delay(2);                     // calibration du synthetiseur + stabilisation de l'AGC

        float total = 0, maxi = -130;
        for (int i = 0; i < SCAN_LECTURES; i++)
        {
          float rssi = radio.getRSSI();
          total += rssi;
          if (rssi > maxi) maxi = rssi;
          delayMicroseconds(250);
        }
        float moy = total / SCAN_LECTURES;

        Serial.printf("SCAN;P%d;%lu;%d;%lu;%.1f;%.1f\n", r + 1, (unsigned long)BANDES_SCAN[r], passe,
                      (unsigned long)f, moy, maxi);
        somme += moy;
        nb++;
        if (maxi > pic) { pic = maxi; freqPic = f; }
        if (stopDemande()) { radio.standby(); Serial.println("# Scan arrete"); return; }
      }
    }
    Serial.printf("# Reglage P%d (bande %lu Hz) : niveau moyen %.1f dBm, pic %.1f dBm a %lu Hz\n",
                  r + 1, (unsigned long)BANDES_SCAN[r], somme / nb, pic, (unsigned long)freqPic);
  }
  radio.standby();
  Serial.println("# Scan termine");
}

// =====================================================================
//        A04 - Recherche de frequence en direct (commande f)
//  Garder le bouton de la telecommande appuye : la frequence qui
//  ressort a chaque balayage est celle de l'emetteur.
// =====================================================================
void rechercheFrequence()
{
  Serial.println("\n# ===== Recherche de frequence 430 - 440 MHz (x pour arreter) =====");
  int code = demarrerRadio(RECH_BANDE_HZ);
  if (code == RADIOLIB_ERR_NONE) code = radio.setOOK(true);
  afficher("demarrage recherche", code);
  if (code != RADIOLIB_ERR_NONE) return;
  Serial.println("# Maintiens le bouton de la telecommande appuye pres de l'antenne");

  float meilleurPic = -130;      // signal le plus fort vu depuis le debut de la recherche

  while (!stopDemande())
  {
    // Un balayage : on garde la frequence la plus forte et le niveau moyen (= bruit)
    float pic = -130, somme = 0;
    uint32_t freqPic = 0, nb = 0;
    for (uint32_t f = RECH_DEBUT_HZ; f <= RECH_FIN_HZ; f += RECH_PAS_HZ)
    {
      radio.setFrequency(f);
      radio.receiveDirectAsync();
      delay(2);
      float rssi = radio.getRSSI();
      somme += rssi;
      nb++;
      if (rssi > pic) { pic = rssi; freqPic = f; }
    }
    float bruit = somme / nb;
    Serial.printf("# plus fort : %.3f MHz a %.0f dBm (bruit %.0f dBm)", freqPic / 1e6, pic, bruit);

    // Un vrai signal depasse nettement le bruit : on memorise sa frequence
    if (pic - bruit >= RECH_MARGE_DB && pic > meilleurPic)
    {
      meilleurPic = pic;
      frequenceCible = freqPic;
      Serial.print("  <- signal retenu");
    }
    Serial.println();
  }
  radio.standby();
  Serial.printf("# Recherche arretee. Frequence utilisee par r et p : %.3f MHz\n", frequenceCible / 1e6);
}

// =====================================================================
//                     A05 - Capture RAW horodatee
// =====================================================================
// L'interruption range la duree de chaque impulsion : + = haut, - = bas
volatile int32_t  fronts[MAX_FRONTS];
volatile uint16_t nbFronts = 0;
volatile uint32_t nbPerdus = 0;       // impulsions perdues si le buffer est plein
volatile uint32_t dernierFrontUs = 0;
volatile bool     enregistre = false;

void IRAM_ATTR surFront()
{
  uint32_t maintenant = micros();
  int32_t duree = (int32_t)(maintenant - dernierFrontUs);
  dernierFrontUs = maintenant;
  if (!enregistre) return;

  if (digitalRead(PIN_GDO0) == HIGH) duree = -duree;   // on vient de passer a 1 : l'impulsion finie etait basse
  if (nbFronts < MAX_FRONTS)
  {
    fronts[nbFronts] = duree;
    nbFronts = nbFronts + 1;
  }
  else nbPerdus = nbPerdus + 1;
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

void captureRAW()
{
  Serial.println("\n# ===== A05 : capture RAW (x pour arreter) =====");
  Serial.printf("# Frequence : %.3f MHz (tape f pour chercher celle de ta telecommande)\n", frequenceCible / 1e6);
  int code = demarrerRadio(BANDE_RAW_HZ);
  if (code == RADIOLIB_ERR_NONE) code = passerEnOOK();
  afficher("reception OOK", code);
  if (code != RADIOLIB_ERR_NONE) return;

  // Le seuil s'adapte au bruit ambiant
  delay(50);
  float bruit = moyenneRSSI(100, 2000);
  float seuil = bruit + MARGE_SEUIL_DB;
  Serial.printf("# Bruit mesure : %.0f dBm -> seuil de declenchement : %.0f dBm\n", bruit, seuil);
  Serial.println("RAW;num;t_us;rssi_max_dbm;nb_fronts;perdus;durees_us(+haut/-bas)");

  nbFronts = 0;
  nbPerdus = 0;
  enregistre = false;
  attachInterrupt(digitalPinToInterrupt(PIN_GDO0), surFront, CHANGE);

  uint32_t numero = 0;
  bool trameEnCours = false;
  int64_t debutUs = 0;
  float rssiMax = -130;
  uint32_t dernierSignalMs = 0;
  uint32_t dernierAffichageMs = 0;

  while (!stopDemande())
  {
    float rssi = radio.getRSSI();

    // Signal present : on demarre (ou on continue) l'enregistrement
    if (rssi >= seuil)
    {
      if (!trameEnCours)
      {
        noInterrupts();
        nbFronts = 0;
        nbPerdus = 0;
        dernierFrontUs = micros();
        enregistre = true;
        interrupts();
        trameEnCours = true;
        debutUs = tempsUs();
        rssiMax = rssi;
      }
      if (rssi > rssiMax) rssiMax = rssi;
      dernierSignalMs = millis();
    }

    // Fin de trame : silence assez long, ou buffer presque plein
    bool silence = trameEnCours && (millis() - dernierSignalMs > FIN_TRAME_MS);
    bool plein = trameEnCours && (nbFronts >= MAX_FRONTS - MARGE_FRONTS);
    if (silence || plein)
    {
      numero++;
      envoyerTrame(numero, debutUs, rssiMax);
      trameEnCours = false;
    }

    // Toutes les secondes sans trame : on montre qu'on ecoute
    if (!trameEnCours && millis() - dernierAffichageMs >= 1000)
    {
      Serial.printf("# ecoute... RSSI = %.0f dBm (seuil %.0f dBm)\n", rssi, seuil);
      dernierAffichageMs = millis();
    }
    delay(1);
  }

  detachInterrupt(digitalPinToInterrupt(PIN_GDO0));
  enregistre = false;
  radio.standby();
  Serial.println("# Capture RAW arretee");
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

void capturePaquets()
{
  Serial.println("\n# ===== A05 : capture paquets FSK (x pour arreter) =====");
  Serial.printf("# Frequence : %.3f MHz\n", frequenceCible / 1e6);
  int code = demarrerRadio(BANDE_PKT_HZ);
  if (code == RADIOLIB_ERR_NONE) code = radio.packetMode();
  if (code == RADIOLIB_ERR_NONE)
  {
    radio.setGdo0Action(surPaquet, RISING);
    paquetRecu = false;
    code = radio.startReceive();
  }
  afficher("reception paquets", code);
  if (code != RADIOLIB_ERR_NONE) return;
  Serial.println("PKT;num;t_us;rssi_dbm;lqi;longueur;crc_ok;donnees_hex");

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