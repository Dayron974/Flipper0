// =====================================================================
//  Flipper0 - Partie A : radio CC1101 433 MHz sur M5Stack Tab5
//    A03 : test du raccordement            -> commande serie t
//    A04 : scan RSSI, 3 reglages compares  -> commande serie s (et ecran Scanner)
//    A04 : recherche de frequence en direct -> commande serie f
//    A05 : capture RAW horodatee           -> commande serie r (et ecran RAW)
//    A05 : capture paquets FSK horodatee   -> commande serie p (et ecran FSK)
//    B03 : tests du decodeur sans radio    -> commande serie d
//  Les ecrans de l'IHM passent par radio_interface.h.
// =====================================================================

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <cmath>
#include "esp_timer.h"
#include "radio_interface.h"
#include "ihm.h"
#include "decoder.h"

// true = l'IHM recoit des signaux simules (pour travailler sans CC1101)
constexpr bool SIMULATION_RADIO = false;

// ----------------------- Cablage (M-BUS de la Tab5) -----------------------
#define PIN_SCK    5     // broche 11
#define PIN_MISO   19    // broche 9
#define PIN_MOSI   18    // broche 7
#define PIN_CSN    2     // broche 21
#define PIN_GDO0   3     // broche 19
// VCC -> 3V3 (broche 12)   GND -> GND (broche 1)   GDO2 non branche

// ----------------------- Reglages radio -----------------------
#define FREQUENCE_HZ   433920000UL   // frequence par defaut (telecommandes classiques)
#define DEBIT_BPS      4800          // debit des paquets FSK
#define DEVIATION_HZ   5000          // ecart de frequence FSK entre 0 et 1
#define BANDE_RAW_HZ   203000        // large : tolere la derive des telecommandes
#define BANDE_PKT_HZ   135000
#define PUISSANCE_DBM  10

// ----------------------- Reglages scan (A04) -----------------------
#define SCAN_DEBUT_HZ  433050000UL
#define SCAN_FIN_HZ    434790000UL
#define SCAN_PAS_HZ    25000UL
#define SCAN_LECTURES  8             // lectures RSSI par frequence
#define SCAN_PASSES    5             // balayages repetes par reglage
const uint32_t BANDES_SCAN[3] = { 58000, 135000, 325000 };

// ----------------------- Recherche de frequence (f) -----------------------
#define RECH_DEBUT_HZ  430000000UL   // plus large que la bande legale : on cherche ou emet l'appareil
#define RECH_FIN_HZ    440000000UL
#define RECH_PAS_HZ    50000UL       // 201 frequences -> environ 2 balayages par seconde
#define RECH_BANDE_HZ  58000         // bande etroite : meilleure precision en frequence
#define RECH_MARGE_DB  20            // un signal doit depasser le bruit de 20 dB pour etre retenu

// ----------------------- Capture RAW (A05) -----------------------
#define MARGE_SEUIL_DB 10            // seuil = bruit mesure + 10 dB
#define FIN_TRAME_MS   30            // 30 ms sans signal = fin de trame (> synchro EV1527 ~11 ms)
#define MAX_FRONTS     2048          // taille du buffer
#define MARGE_FRONTS   64            // on envoie la trame avant que le buffer deborde
#define MIN_FRONTS     16            // moins d'impulsions = bruit

// ----------------------- Capture paquets (A05) -----------------------
#define LONGUEUR_MAX   61            // FIFO 64 o - 1 o de longueur - 2 o d'etat : au-dela = faux paquet

// Pilote CC1101 de RadioLib, adapte : rend accessible l'ecriture de registre
class CC1101Flipper : public CC1101
{
public:
  CC1101Flipper(Module* m) : CC1101(m) {}
  using CC1101::SPIsetRegValue;
};
static CC1101Flipper radio(new Module(PIN_CSN, PIN_GDO0, RADIOLIB_NC, RADIOLIB_NC, SPI));

// Frequence utilisee par RAW et FSK : 433,92 MHz au demarrage, remplacee par celle trouvee avec f
// Deux frequences distinctes :
//   frequenceRAW : captures RAW / scan / recherche f (telecommandes inconnues)
//   frequenceFSK : liaison avec l'emetteur FSK (ta camarade), fixe par defaut
// On les separe pour qu'une recherche de telecommande ne casse pas la liaison FSK.
static uint32_t frequenceRAW = FREQUENCE_HZ;
static uint32_t frequenceFSK = FREQUENCE_HZ;

// Derniere capture RAW, gardee pour le rejeu (commande j)
static int32_t lastCapture[MAX_FRONTS];
static uint16_t lastCaptureLen = 0;

// Ce que fait la radio en ce moment
enum class ModeRadio { ARRET, RAW, PAQUETS };
static ModeRadio mode = ModeRadio::ARRET;
static bool pourIHM = false;      // capture demandee par un ecran : on s'arrete apres une trame

// Etat vu par l'IHM
static RawRxState etatRaw = RawRxState::IDLE;
static FskRxState etatFsk = FskRxState::IDLE;
static uint32_t debutSimulationMs = 0;

static uint32_t numeroTrame = 0;

// =====================================================================
//                              Outils
// =====================================================================
static int64_t tempsUs() { return esp_timer_get_time(); }

static void afficher(const char* etape, int code)
{
  Serial.printf("# %-24s : %s (code %d)\n", etape, code == RADIOLIB_ERR_NONE ? "OK" : "ERREUR", code);
}

// x tape dans le moniteur = arreter une mesure bloquante (t, s, f)
static bool stopDemande()
{
  return Serial.available() && Serial.read() == 'x';
}

// Demarre le CC1101 avec nos reglages
static int demarrerRadio(uint32_t freqHz, uint32_t bandeRxHz)
{
  ConfigFSK_t cfg;
  cfg.frequency = freqHz;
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
static int passerEnOOK()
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
static float moyenneRSSI(int lectures, int pauseUs)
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
//              Interruptions (RAW et paquets) et arret
// =====================================================================
// RAW : l'interruption range la duree de chaque impulsion (+ = haut, - = bas)
static volatile int32_t  fronts[MAX_FRONTS];
static volatile uint16_t nbFronts = 0;
static volatile uint32_t nbPerdus = 0;       // impulsions perdues si le buffer est plein
static volatile uint32_t dernierFrontUs = 0;
static volatile bool     enregistre = false;

static void IRAM_ATTR surFront()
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

// Paquets : l'interruption leve juste un drapeau
static volatile bool paquetRecu = false;
static void IRAM_ATTR surPaquet() { paquetRecu = true; }

static bool interruptionRAW = false;
static bool interruptionPaquet = false;

// Coupe tout : interruptions, enregistrement, CC1101 en veille
static void arreterRadio()
{
  if (interruptionRAW) detachInterrupt(digitalPinToInterrupt(PIN_GDO0));
  if (interruptionPaquet) radio.clearGdo0Action();
  interruptionRAW = false;
  interruptionPaquet = false;
  enregistre = false;
  if (mode != ModeRadio::ARRET) radio.standby();
  mode = ModeRadio::ARRET;
}

// =====================================================================
//                    A03 - Test du raccordement
// =====================================================================
static volatile uint32_t nbFrontsTest = 0;
static void IRAM_ATTR compterFront() { nbFrontsTest = nbFrontsTest + 1; }

static void testRaccordement()
{
  arreterRadio();
  Serial.println("\n# ===== A03 : test du raccordement =====");

  // 1) Le pilote lit le registre VERSION et configure la puce
  int code = demarrerRadio(frequenceRAW, BANDE_RAW_HZ);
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
  demarrerRadio(frequenceRAW, BANDE_RAW_HZ);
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

// =====================================================================
//              A04 - Scan RSSI et comparaison des reglages
// =====================================================================
// Une mesure : moyenne et maximum du RSSI sur une frequence
static float mesurerRSSI(uint32_t freqHz, float* rssiMax)
{
  radio.setFrequency(freqHz);
  radio.receiveDirectAsync();   // relance la reception sur la nouvelle frequence
  delay(2);                     // calibration du synthetiseur + stabilisation de l'AGC

  float total = 0;
  *rssiMax = -130;
  for (int i = 0; i < SCAN_LECTURES; i++)
  {
    float rssi = radio.getRSSI();
    total += rssi;
    if (rssi > *rssiMax) *rssiMax = rssi;
    delayMicroseconds(250);
  }
  return total / SCAN_LECTURES;
}

// Scan complet depuis le moniteur serie (sortie CSV)
static void scanRSSI()
{
  arreterRadio();
  Serial.println("\n# ===== A04 : scan RSSI 433,05 - 434,79 MHz =====");
  Serial.println("SCAN;reglage;bande_rx_hz;passe;freq_hz;rssi_moy_dbm;rssi_max_dbm");

  for (int r = 0; r < 3; r++)
  {
    int code = demarrerRadio(frequenceRAW, BANDES_SCAN[r]);
    if (code != RADIOLIB_ERR_NONE) { afficher("demarrage scan", code); return; }
    radio.setOOK(true);

    float somme = 0, pic = -130;
    uint32_t freqPic = 0, nb = 0;

    for (int passe = 1; passe <= SCAN_PASSES; passe++)
    {
      for (uint32_t f = SCAN_DEBUT_HZ; f <= SCAN_FIN_HZ; f += SCAN_PAS_HZ)
      {
        float maxi;
        float moy = mesurerRSSI(f, &maxi);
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

// Recherche de la frequence d'une telecommande : garder le bouton appuye
static void rechercheFrequence()
{
  arreterRadio();
  Serial.println("\n# ===== Recherche de frequence 430 - 440 MHz (x pour arreter) =====");
  int code = demarrerRadio(frequenceRAW, RECH_BANDE_HZ);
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
      frequenceRAW = freqPic;
      Serial.print("  <- signal retenu");
    }
    Serial.println();
  }
  radio.standby();
  Serial.printf("# Recherche arretee. Frequence RAW : %.3f MHz (la FSK reste a %.3f MHz)\n", frequenceRAW / 1e6, frequenceFSK / 1e6);
}

// =====================================================================
//                     A05 - Capture RAW horodatee
// =====================================================================
static float    seuilRAW = -70;
static bool     trameEnCours = false;
static int64_t  debutTrameUs = 0;
static float    rssiMaxTrame = -130;
static uint32_t dernierSignalMs = 0;
static uint32_t derniereLectureMs = 0;
static uint32_t dernierAffichageMs = 0;

// Une trame terminee : sortie CSV, decodeur B03, et ecran RAW s'il attend
static void publierRAW(const int32_t* d, uint16_t n, uint32_t perdus, float rssiMax, int64_t debutUs)
{
  if (n < MIN_FRONTS) return;
  numeroTrame++;

  // On garde cette trame pour un eventuel rejeu (commande j)
  lastCaptureLen = n;
  for (uint16_t i = 0; i < n; i++) lastCapture[i] = d[i];

  Serial.printf("RAW;%lu;%lld;%.0f;%u;%lu;", (unsigned long)numeroTrame, (long long)debutUs, rssiMax, n,
                (unsigned long)perdus);
  for (uint16_t i = 0; i < n; i++) Serial.printf("%ld ", (long)d[i]);
  Serial.println();

  analyserRAW(d, n, perdus, numeroTrame);
  afficherCaracterisation(d, n, numeroTrame);   // decrit le codage (Manchester, PWM...)

  if (etatRaw == RawRxState::WAITING)
  {
    bool ok = setRawCapture(d, n, rssiMax, perdus, numeroTrame, debutUs);
    etatRaw = ok ? RawRxState::COMPLETE : RawRxState::ERROR;
    if (!SIMULATION_RADIO) arreterRadio();
  }
}

// Copie le buffer de l'interruption puis publie la trame
static void envoyerTrame()
{
  static int32_t copie[MAX_FRONTS];
  noInterrupts();
  enregistre = false;
  uint16_t n = nbFronts;
  uint32_t perdus = nbPerdus;
  for (uint16_t i = 0; i < n; i++) copie[i] = fronts[i];
  nbFronts = 0;
  nbPerdus = 0;
  interrupts();

  publierRAW(copie, n, perdus, rssiMaxTrame, debutTrameUs);
}

static bool demarrerRAW(bool ihm)
{
  arreterRadio();
  Serial.printf("\n# ===== A05 : capture RAW a %.3f MHz (x pour arreter) =====\n", frequenceRAW / 1e6);
  int code = demarrerRadio(frequenceRAW, BANDE_RAW_HZ);
  if (code == RADIOLIB_ERR_NONE) code = passerEnOOK();
  afficher("reception OOK", code);
  if (code != RADIOLIB_ERR_NONE) return false;

  // Le seuil s'adapte au bruit ambiant
  delay(50);
  float bruit = moyenneRSSI(100, 2000);
  seuilRAW = bruit + MARGE_SEUIL_DB;
  Serial.printf("# Bruit mesure : %.0f dBm -> seuil de declenchement : %.0f dBm\n", bruit, seuilRAW);
  Serial.println("RAW;num;t_us;rssi_max_dbm;nb_fronts;perdus;durees_us(+haut/-bas)");

  nbFronts = 0;
  nbPerdus = 0;
  enregistre = false;
  trameEnCours = false;
  attachInterrupt(digitalPinToInterrupt(PIN_GDO0), surFront, CHANGE);
  interruptionRAW = true;
  mode = ModeRadio::RAW;
  pourIHM = ihm;
  return true;
}

// Appelee a chaque tour de loop() : decide quand une trame commence et finit
static void serviceRAW()
{
  if (millis() - derniereLectureMs < 1) return;
  derniereLectureMs = millis();

  float rssi = radio.getRSSI();

  // Signal present : on demarre (ou on continue) l'enregistrement
  if (rssi >= seuilRAW)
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
      debutTrameUs = tempsUs();
      rssiMaxTrame = rssi;
    }
    if (rssi > rssiMaxTrame) rssiMaxTrame = rssi;
    dernierSignalMs = millis();
  }

  // Fin de trame : silence assez long, ou buffer presque plein
  bool silence = trameEnCours && (millis() - dernierSignalMs > FIN_TRAME_MS);
  bool plein = trameEnCours && (nbFronts >= MAX_FRONTS - MARGE_FRONTS);
  if (silence || plein)
  {
    trameEnCours = false;
    envoyerTrame();
    return;
  }

  // Depuis le moniteur : toutes les secondes, on montre qu'on ecoute
  if (!pourIHM && !trameEnCours && millis() - dernierAffichageMs >= 1000)
  {
    Serial.printf("# ecoute... RSSI = %.0f dBm (seuil %.0f dBm)\n", rssi, seuilRAW);
    dernierAffichageMs = millis();
  }
}

// =====================================================================
//                  A05 - Capture paquets FSK horodatee
// =====================================================================
static uint32_t fauxPaquets = 0;

// Un paquet recu : sortie CSV, decodeur B03, et ecran FSK s'il attend
static void publierFSK(const uint8_t* d, size_t n, size_t longueurOriginale, float rssi, uint8_t lqi,
                       bool crcOk, int64_t t)
{
  numeroTrame++;

  Serial.printf("PKT;%lu;%lld;%.1f;%u;%u;%d;", (unsigned long)numeroTrame, (long long)t, rssi,
                (unsigned)lqi, (unsigned)n, crcOk ? 1 : 0);
  for (size_t i = 0; i < n; i++) Serial.printf("%02X", d[i]);
  Serial.println();

  analyserFSK(d, n, crcOk, n < longueurOriginale, numeroTrame);

  if (etatFsk == FskRxState::WAITING)
  {
    bool ok = setFskCapture(d, n, longueurOriginale, rssi, lqi, crcOk, numeroTrame, t);
    etatFsk = ok ? FskRxState::COMPLETE : FskRxState::ERROR;
    if (!SIMULATION_RADIO) arreterRadio();
  }
}

static bool demarrerPaquets(bool ihm)
{
  arreterRadio();
  Serial.printf("\n# ===== A05 : capture paquets FSK a %.3f MHz (x pour arreter) =====\n", frequenceFSK / 1e6);
  int code = demarrerRadio(frequenceFSK, BANDE_PKT_HZ);
  if (code == RADIOLIB_ERR_NONE) code = radio.packetMode();
  if (code == RADIOLIB_ERR_NONE)
  {
    radio.setGdo0Action(surPaquet, RISING);
    interruptionPaquet = true;
    paquetRecu = false;
    code = radio.startReceive();
  }
  afficher("reception paquets", code);
  if (code != RADIOLIB_ERR_NONE)
  {
    arreterRadio();
    return false;
  }
  Serial.println("PKT;num;t_us;rssi_dbm;lqi;longueur;crc_ok;donnees_hex");
  fauxPaquets = 0;
  mode = ModeRadio::PAQUETS;
  pourIHM = ihm;
  return true;
}

// Appelee a chaque tour de loop() : lit les paquets recus
static void servicePaquets()
{
  if (!pourIHM && millis() - dernierAffichageMs >= 1000)
  {
    Serial.printf("# ecoute des paquets FSK... (%lu faux paquets ignores)\n", (unsigned long)fauxPaquets);
    dernierAffichageMs = millis();
  }

  if (!paquetRecu) return;
  paquetRecu = false;
  int64_t t = tempsUs();

  // Longueur impossible = le "paquet" vient du bruit : on le jette
  size_t longueur = radio.getPacketLength();
  if (longueur == 0 || longueur > LONGUEUR_MAX)
  {
    fauxPaquets++;
    radio.finishReceive();
    radio.startReceive();
    return;
  }

  uint8_t donnees[LONGUEUR_MAX];
  int code = radio.readData(donnees, longueur);
  if (code == RADIOLIB_ERR_NONE || code == RADIOLIB_ERR_CRC_MISMATCH)
    publierFSK(donnees, longueur, longueur, radio.getRSSI(), radio.getLQI(), code == RADIOLIB_ERR_NONE, t);
  else
    afficher("lecture paquet", code);

  // En reception continue (moniteur), on relance l'ecoute
  if (mode == ModeRadio::PAQUETS) radio.startReceive();
}

// =====================================================================
//              Signaux simules (pour travailler sans CC1101)
// =====================================================================
static void simulerRAW()
{
  const int32_t T = 350;
  const uint32_t mot = 0xA5B32C;
  static int32_t demo[1 + 3 * (2 + 2 * 24)];
  uint16_t n = 0;
  demo[n++] = -180;
  for (int r = 0; r < 3; r++)
  {
    demo[n++] = T;
    demo[n++] = -31 * T;
    for (int bit = 23; bit >= 0; bit--)
    {
      bool un = (mot >> bit) & 1;
      demo[n++] = un ? 3 * T : T;
      demo[n++] = un ? -T : -3 * T;
    }
  }
  n--;   // le dernier bas n'est jamais mesure
  publierRAW(demo, n, 0, -54.0f, tempsUs());
}

static void simulerFSK()
{
  const uint8_t demo[] = { 0xA5, 0x32, 0xFF, 0x01, 0x04, 0xB2, 0x8C, 0x00, 0x10, 0x22,
                           0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC };
  publierFSK(demo, sizeof(demo), sizeof(demo), -62.5f, 35, true, tempsUs());
}

// =====================================================================
//              Fonctions appelees par l'IHM (radio_interface.h)
// =====================================================================
bool radioIsSimulated() { return SIMULATION_RADIO; }

uint32_t radioGetFrequency() { return frequenceRAW; }
void radioSetFrequency(uint32_t frequencyHz)
{
  frequenceRAW = frequencyHz;
  Serial.printf("# Frequence de capture RAW : %.3f MHz\n", frequenceRAW / 1e6);
}

// ----- Scanner -----
bool radioScanStart(uint8_t profile)
{
  if (profile >= 3 || radioRawIsRunning() || radioFskIsRunning()) return false;
  if (SIMULATION_RADIO) return true;
  arreterRadio();
  int code = demarrerRadio(frequenceRAW, BANDES_SCAN[profile]);
  if (code == RADIOLIB_ERR_NONE) code = radio.setOOK(true);
  return code == RADIOLIB_ERR_NONE;
}

float radioScanMeasure(uint32_t frequencyHz, float* rssiMax)
{
  if (SIMULATION_RADIO)
  {
    delay(4);
    float ecart = ((float)frequencyHz - 433920000.0f) / 100000.0f;
    float rssi = -110.0f + 60.0f * expf(-0.5f * ecart * ecart);
    *rssiMax = rssi + 3.0f;
    return rssi;
  }
  return mesurerRSSI(frequencyHz, rssiMax);
}

void radioScanStop()
{
  if (!SIMULATION_RADIO) radio.standby();
}

// ----- RAW -----
bool radioRawStart()
{
  if (radioRawIsRunning() || radioFskIsRunning() || isScannerRunning()) return false;
  if (SIMULATION_RADIO) debutSimulationMs = millis();
  else if (!demarrerRAW(true))
  {
    etatRaw = RawRxState::ERROR;
    return false;
  }
  etatRaw = RawRxState::WAITING;
  return true;
}

void radioRawStop()
{
  if (etatRaw == RawRxState::WAITING && !SIMULATION_RADIO) arreterRadio();
  etatRaw = RawRxState::IDLE;
}

bool radioRawIsRunning() { return etatRaw == RawRxState::WAITING; }

RawRxState radioRawPoll()
{
  if (SIMULATION_RADIO && etatRaw == RawRxState::WAITING && millis() - debutSimulationMs >= 700) simulerRAW();
  return etatRaw;
}

// ----- FSK -----
bool radioFskStart()
{
  if (radioFskIsRunning() || radioRawIsRunning() || isScannerRunning()) return false;
  if (SIMULATION_RADIO) debutSimulationMs = millis();
  else if (!demarrerPaquets(true))
  {
    etatFsk = FskRxState::ERROR;
    return false;
  }
  etatFsk = FskRxState::WAITING;
  return true;
}

void radioFskStop()
{
  if (etatFsk == FskRxState::WAITING && !SIMULATION_RADIO) arreterRadio();
  etatFsk = FskRxState::IDLE;
}

bool radioFskIsRunning() { return etatFsk == FskRxState::WAITING; }

FskRxState radioFskPoll()
{
  if (SIMULATION_RADIO && etatFsk == FskRxState::WAITING && millis() - debutSimulationMs >= 700) simulerFSK();
  return etatFsk;
}

// =====================================================================
//              Rejeu de la derniere capture RAW (commande j)
//  A n'utiliser que sur SES PROPRES equipements a code fixe.
//  Sur un code tournant, le rejeu d'un ancien message ne fait rien.
//  Principe : l'inverse de la capture. Au lieu de MESURER les durees
//  sur GDO0, on les IMPOSE : porteuse allumee pour une duree positive,
//  eteinte pour une duree negative.
// =====================================================================
static void rejouerRAW(int repetitions)
{
  if (lastCaptureLen < MIN_FRONTS)
  {
    Serial.println("# Rien a rejouer : fais d'abord une capture avec r");
    return;
  }

  arreterRadio();
  int code = demarrerRadio(frequenceRAW, BANDE_RAW_HZ);
  if (code == RADIOLIB_ERR_NONE) code = radio.setOOK(true);
  if (code == RADIOLIB_ERR_NONE) code = radio.setOutputPower(PUISSANCE_DBM);
  if (code == RADIOLIB_ERR_NONE) code = radio.transmitDirectAsync();   // emission : on pilote GDO0 nous-memes
  afficher("emission OOK", code);
  if (code != RADIOLIB_ERR_NONE) { arreterRadio(); return; }

  Serial.printf("# Rejeu de %u impulsions a %.3f MHz, %d fois (+%d dBm)\n",
                lastCaptureLen, frequenceRAW / 1e6, repetitions, PUISSANCE_DBM);

  pinMode(PIN_GDO0, OUTPUT);
  for (int r = 0; r < repetitions; r++)
  {
    for (uint16_t i = 0; i < lastCaptureLen; i++)
    {
      int32_t d = lastCapture[i];
      digitalWrite(PIN_GDO0, d > 0 ? HIGH : LOW);
      delayMicroseconds((uint32_t)(d > 0 ? d : -d));
    }
    digitalWrite(PIN_GDO0, LOW);   // porteuse eteinte entre deux repetitions
    delay(20);
  }
  pinMode(PIN_GDO0, INPUT);

  arreterRadio();
  Serial.println("# Rejeu termine");
}

// =====================================================================
//                  Demarrage, service et moniteur serie
// =====================================================================
void radioInit()
{
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CSN);
  pinMode(PIN_GDO0, INPUT);
}

void radioService()
{
  if (SIMULATION_RADIO) return;
  if (mode == ModeRadio::RAW) serviceRAW();
  else if (mode == ModeRadio::PAQUETS) servicePaquets();
}

void radioAideSerie()
{
  Serial.println("\n# ===== Flipper0 - CC1101 433 MHz =====");
  Serial.println("# t : test du raccordement (A03)");
  Serial.println("# s : scan RSSI (A04)");
  Serial.println("# f : recherche de la frequence d'une telecommande (A04)");
  Serial.println("# r : capture RAW (A05)");
  Serial.println("# p : capture paquets FSK (A05)");
  Serial.println("# d : tests du decodeur sans radio (B03)");
  Serial.println("# j : rejouer la derniere capture RAW (code fixe, tes equipements)");
  Serial.println("# x : arreter une mesure en cours");
  if (SIMULATION_RADIO) Serial.println("# MODE SIMULATION : t s f r p desactives");
}

void radioCommandeSerie(char c)
{
  if (c == 'd') { testDecodeur(); return; }
  if (c == 'x') { arreterRadio(); Serial.println("# Stop"); return; }
  if (c == 'j' && !SIMULATION_RADIO) { rejouerRAW(5); return; }

  if (SIMULATION_RADIO)
  {
    if (c == 't' || c == 's' || c == 'f' || c == 'r' || c == 'p' || c == 'j')
      Serial.println("# Commande radio desactivee en mode simulation");
    return;
  }

  if (c == 't') testRaccordement();
  else if (c == 's') scanRSSI();
  else if (c == 'f') rechercheFrequence();
  else if (c == 'r') demarrerRAW(false);
  else if (c == 'p') demarrerPaquets(false);
}