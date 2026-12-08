
#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>

// ================= BROCHES SPI =================

#define PIN_SCK   5
#define PIN_MISO  19
#define PIN_MOSI  18
#define PIN_CSN   2
#define PIN_GDO0  3
#define PIN_GDO2  4

// ================= PARAMETRES RADIO =================

#define FREQ_HZ        433920000UL
#define DEBIT_BPS      4800
#define DEVIATION_HZ   5000
#define BANDE_RX_HZ    135000
#define PUISSANCE_DBM  -10

#define INTERVALLE_MS  5000UL
#define MAX_TRAMES     20

CC1101 radio(new Module(
    PIN_CSN,
    PIN_GDO0,
    RADIOLIB_NC,
    PIN_GDO2,
    SPI
));

// ================= VARIABLES =================

bool radioOK = false;
bool modeAuto = false;

unsigned long compteur = 0;
unsigned long derniereEmission = 0;

unsigned int tramesAuto = 0;

uint32_t frequence = FREQ_HZ;

enum Modulation {
    FSK,
    OOK,
    GFSK,
    OOK_PWM
};

Modulation modulation = FSK;

// ================= NOM MODULATION =================

const char* nomModulation() {
    switch (modulation) {
        case FSK:     return "FSK";
        case OOK:     return "OOK";
        case GFSK:    return "GFSK";
        case OOK_PWM: return "OOK-PWM";
        default:      return "INCONNUE";
    }
}

const char* nomCodage() {
    return modulation == OOK_PWM ? "PWM TEST" : "NRZ";
}

// ================= MENU =================

void aide() {
    Serial.println("\n==============================");
    Serial.println("       MODULE VICTIME");
    Serial.println("==============================");

    Serial.println("t : tester le CC1101");
    Serial.println("f : emission FSK-NRZ");
    Serial.println("o : emission OOK-NRZ");
    Serial.println("g : emission GFSK-NRZ");
    Serial.println("w : test PWM synthetique");
    Serial.println("a : emission automatique");
    Serial.println("x : arreter les emissions");

    Serial.println("\n--- FREQUENCES ---");

    Serial.println("1 : 433.200 MHz");
    Serial.println("2 : 433.920 MHz");
    Serial.println("3 : 434.400 MHz");

    Serial.println("\n--- INFORMATIONS ---");

    Serial.println("s : configuration actuelle");
    Serial.println("h : afficher le menu");

    Serial.println("==============================");
}

// ================= CONFIGURATION =================

void afficherConfiguration() {
    Serial.println("\n--- CONFIGURATION RADIO ---");

    Serial.printf("Frequence : %.3f MHz\n",
                  frequence / 1000000.0);

    Serial.printf("Modulation : %s\n",
                  nomModulation());

    Serial.printf("Codage : %s\n",
                  nomCodage());

    Serial.printf("Debit radio : %d bps\n",
                  DEBIT_BPS);

    if (modulation != OOK && modulation != OOK_PWM) {
        Serial.printf("Deviation : %d Hz\n",
                      DEVIATION_HZ);
    }

    Serial.printf("Bande RX : %d Hz\n",
                  BANDE_RX_HZ);

    Serial.printf("Puissance : %d dBm\n",
                  PUISSANCE_DBM);

    Serial.printf("Mode automatique : %s\n",
                  modeAuto ? "ON" : "OFF");

    Serial.println("---------------------------");
}

// ================= INITIALISATION =================

void initialiserRadio() {
    modeAuto = false;
    radioOK = false;

    ConfigFSK_t cfg{};

    cfg.frequency = frequence;
    cfg.bitRate = DEBIT_BPS;
    cfg.frequencyDeviation = DEVIATION_HZ;
    cfg.receiverBandwidth = BANDE_RX_HZ;
    cfg.power = PUISSANCE_DBM;

    int state = radio.begin(cfg);

    if (state == RADIOLIB_ERR_NONE) {
        state = radio.setEncoding(
            RADIOLIB_ENCODING_NRZ
        );
    }

    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("Erreur CC1101 : %d\n", state);
        return;
    }

    modulation = FSK;
    radioOK = true;

    Serial.println("CC1101 initialise : OK");

    Serial.printf("Version : 0x%02X\n",
                  radio.getChipVersion());

    afficherConfiguration();
}

// ================= CHANGEMENT MODULATION =================

bool changerModulation(Modulation nouvelle) {
    if (!radioOK) {
        Serial.println("Radio non initialisee");
        return false;
    }

    modeAuto = false;

    int state = radio.standby();

    if (state == RADIOLIB_ERR_NONE) {
        state = radio.setOOK(false);
    }

    if (state == RADIOLIB_ERR_NONE) {

        if (nouvelle == GFSK) {
            state = radio.setDataShaping(
                RADIOLIB_SHAPING_0_5
            );
        }

        else {
            state = radio.setDataShaping(
                RADIOLIB_SHAPING_NONE
            );
        }
    }

    if (state == RADIOLIB_ERR_NONE &&
        (nouvelle == OOK || nouvelle == OOK_PWM)) {

        state = radio.setOOK(true);
    }

    if (state == RADIOLIB_ERR_NONE) {
        state = radio.setEncoding(
            RADIOLIB_ENCODING_NRZ
        );
    }

    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("Erreur modulation : %d\n", state);
        radioOK = false;
        return false;
    }

    modulation = nouvelle;

    Serial.printf("Modulation active : %s\n",
                  nomModulation());

    Serial.printf("Codage : %s\n",
                  nomCodage());

    return true;
}

// ================= CHANGEMENT FREQUENCE =================

void changerFrequence(uint32_t nouvelleFreq) {
    if (!radioOK) {
        Serial.println("Radio non initialisee");
        return;
    }

    modeAuto = false;

    int state = radio.standby();

    if (state == RADIOLIB_ERR_NONE) {
        state = radio.setFrequency(nouvelleFreq);
    }

    if (state == RADIOLIB_ERR_NONE) {
        frequence = nouvelleFreq;

        Serial.printf("Nouvelle frequence : %.3f MHz\n",
                      frequence / 1000000.0);
    }

    else {
        Serial.printf("Erreur frequence : %d\n", state);
        radioOK = false;
    }
}

// ================= AFFICHAGE DES DONNEES =================

void afficherDonnees(const uint8_t* donnees,
                     size_t longueur) {

    Serial.printf("Longueur : %u octets\n",
                  (unsigned)longueur);

    Serial.printf("Nombre de bits : %u\n",
                  (unsigned)(longueur * 8));

    Serial.print("HEX : ");

    for (size_t i = 0; i < longueur; i++) {
        Serial.printf("%02X", (unsigned)donnees[i]);
    }

    Serial.println();
    Serial.print("BIN : ");

    for (size_t i = 0; i < longueur; i++) {

        for (int b = 7; b >= 0; b--) {
            Serial.print((donnees[i] >> b) & 1);
        }

        Serial.print(" ");
    }

    Serial.println();
}

// ================= TEST PWM SYNTHETIQUE =================

// Motif de laboratoire uniquement.
// Deux symboles de largeur differente,
// transportes dans un paquet OOK.
// Ce profil n'est pas un protocole EV1527.

bool emettrePWM() {

    const uint8_t motif[] = {
        0x88, 0xEE, 0x88, 0xEE,
        0xEE, 0x88, 0xEE, 0x88
    };

    Serial.println("\n--- TEST PWM SYNTHETIQUE ---");

    Serial.printf("Numero : %lu\n", ++compteur);

    Serial.printf("Frequence : %.3f MHz\n",
                  frequence / 1000000.0);

    Serial.printf("Puissance : %d dBm\n",
                  PUISSANCE_DBM);

    afficherDonnees(motif, sizeof(motif));

    unsigned long debut = millis();

    int state = radio.transmit(
        motif,
        sizeof(motif)
    );

    Serial.printf("Duree TX : %lu ms\n",
                  millis() - debut);

    radio.standby();

    if (state == RADIOLIB_ERR_NONE) {
        Serial.println("Motif PWM test emis : OK");
        return true;
    }

    Serial.printf("Erreur emission : %d\n", state);
    modeAuto = false;

    return false;
}

// ================= EMISSION =================

bool emettreTrame() {

    if (!radioOK) {
        Serial.println("Radio non initialisee");
        return false;
    }

    if (modulation == OOK_PWM) {
        return emettrePWM();
    }

    char message[48];

    snprintf(message, sizeof(message),
             "VICTIME_TEST_%s_%lu",
             nomModulation(), ++compteur);

    size_t longueur = strlen(message);

    Serial.println("\n--- EMISSION ---");

    Serial.printf("Numero : %lu\n", compteur);

    Serial.printf("Modulation : %s\n",
                  nomModulation());

    Serial.printf("Codage : %s\n",
                  nomCodage());

    Serial.printf("Frequence : %.3f MHz\n",
                  frequence / 1000000.0);

    Serial.printf("Puissance : %d dBm\n",
                  PUISSANCE_DBM);

    Serial.printf("ASCII : %s\n", message);

    afficherDonnees(
        (const uint8_t*)message,
        longueur
    );

    unsigned long debut = millis();

    int state = radio.transmit(
        (uint8_t*)message,
        longueur
    );

    Serial.printf("Duree TX : %lu ms\n",
                  millis() - debut);

    radio.standby();

    if (state == RADIOLIB_ERR_NONE) {
        Serial.println("Trame emise : OK");
        return true;
    }

    Serial.printf("Erreur emission : %d\n", state);
    modeAuto = false;

    return false;
}

// ================= MODE AUTOMATIQUE =================

void activerModeAuto() {

    if (!radioOK) {
        Serial.println("Radio non initialisee");
        return;
    }

    modeAuto = true;
    tramesAuto = 0;

    derniereEmission = millis() - INTERVALLE_MS;

    Serial.println("Mode automatique active");

    Serial.printf("Mode : %s\n",
                  nomModulation());

    Serial.println("Une trame toutes les 5 secondes");
    Serial.println("Maximum : 20 trames");
    Serial.println("Appuyer sur x pour arreter");
}

// ================= SETUP =================

void setup() {

    Serial.begin(115200);
    delay(2000);

    SPI.begin(
        PIN_SCK,
        PIN_MISO,
        PIN_MOSI,
        PIN_CSN
    );

    pinMode(PIN_GDO0, INPUT);
    pinMode(PIN_GDO2, INPUT);

    initialiserRadio();
    aide();
}

// ================= LOOP =================

void loop() {

    if (Serial.available()) {

        char c = Serial.read();

        switch (c) {

            case 't':
                initialiserRadio();
                break;

            case 'f':
                if (changerModulation(FSK)) {
                    emettreTrame();
                }
                break;

            case 'o':
                if (changerModulation(OOK)) {
                    emettreTrame();
                }
                break;

            case 'g':
                if (changerModulation(GFSK)) {
                    emettreTrame();
                }
                break;

            case 'w':
                if (changerModulation(OOK_PWM)) {
                    emettreTrame();
                }
                break;

            case '1':
                changerFrequence(433200000UL);
                break;

            case '2':
                changerFrequence(433920000UL);
                break;

            case '3':
                changerFrequence(434400000UL);
                break;

            case 'a':
                activerModeAuto();
                break;

            case 'x':
                modeAuto = false;

                if (radioOK) {
                    radio.standby();
                }

                Serial.println("Emissions arretees");
                break;

            case 's':
                afficherConfiguration();
                break;

            case 'h':
                aide();
                break;

            case '\n':
            case '\r':
                break;

            default:
                Serial.println("Commande inconnue");
                break;
        }
    }

    if (modeAuto &&
        millis() - derniereEmission >= INTERVALLE_MS) {

        derniereEmission = millis();

        if (emettreTrame()) {

            tramesAuto++;

            Serial.printf("Progression : %u/%d\n",
                          tramesAuto, MAX_TRAMES);

        } else {
            modeAuto = false;
        }

        if (tramesAuto >= MAX_TRAMES) {

            modeAuto = false;

            Serial.println("Fin du test automatique");
        }
    }
}
