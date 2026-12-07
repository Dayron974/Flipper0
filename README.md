# Analyseur radio 433 MHz — Tab5

Projet de conception d'un analyseur portable de communications radio autour de **433 MHz**, basé sur un **M5Stack Tab5** et un transceiver **CC1101**.

L'objectif est de réaliser un outil capable de détecter et d'analyser des transmissions radio Sub-GHz à l'aide de l'écran tactile du Tab5.

## Fonctionnalités visées

- Configuration du CC1101 depuis le Tab5
- Sélection et balayage de fréquences autour de 433 MHz
- Mesure du RSSI
- Détection d'une transmission radio
- Réception de signaux OOK/ASK et FSK
- Capture de données brutes
- Visualisation temporelle du signal reçu
- Analyse des durées d'impulsions et des répétitions de trames
- Sauvegarde des captures sur carte microSD
- Interface graphique tactile sur le Tab5
- Émission dans le cadre de tests réalisés sur nos propres équipements

À terme, le CC1101 doit pouvoir être remplacé par un **transceiver 433 MHz développé dans le cadre du projet**.

---

## Matériel

- M5Stack Tab5
- Module CC1101 adapté à la bande 433 MHz
- Antenne 433 MHz
- Carte microSD
- Connexion SPI entre le Tab5 et le CC1101

Architecture générale :

```text
Antenne
   │
   ▼
CC1101
   │
   │ SPI + GPIO
   ▼
M5Stack Tab5
   │
   ├── Interface graphique
   ├── Scanner RF
   ├── Acquisition
   ├── Analyse des signaux
   └── Stockage microSD
```

---

## Environnement de développement

Le projet utilise :

- **Visual Studio Code**
- **PlatformIO**
- **Arduino Framework**
- **C/C++**

### Installation de PlatformIO

1. Installer [Visual Studio Code](https://code.visualstudio.com/).
2. Ouvrir l'onglet **Extensions**.
3. Rechercher `PlatformIO IDE`.
4. Installer l'extension **PlatformIO IDE**.
5. Redémarrer Visual Studio Code si nécessaire.
6. Ouvrir directement le dossier du projet dans VS Code.

PlatformIO utilise automatiquement le fichier `platformio.ini` situé à la racine du projet.

## Bibliothèques

Les bibliothèques sont déclarées directement dans `platformio.ini` :

### M5Unified

```ini
https://github.com/M5Stack/M5Unified.git
```

Bibliothèque principale de M5Stack permettant notamment l'accès aux périphériques du Tab5.

### M5GFX

```ini
https://github.com/M5Stack/M5GFX.git
```

Utilisée pour la gestion de l'affichage et de l'interface graphique.

### RadioLib

```ini
jgromes/RadioLib@8.0.0
```

La version est fixée : RadioLib 8 a changé ses fonctions (fréquences en Hz, `begin(ConfigFSK_t)`), le code ne compile pas avec une autre version.

Bibliothèque utilisée pour piloter les transceivers radio, notamment le **CC1101**.

### Installation

Il n'est normalement pas nécessaire d'installer ces bibliothèques manuellement.

Après ouverture du projet, PlatformIO télécharge les dépendances déclarées dans :

```ini
lib_deps =
```

Lors de la première compilation.

---

## Compiler le projet

Depuis VS Code :

1. Ouvrir le projet.
2. Attendre la fin de l'installation des dépendances PlatformIO.
3. Cliquer sur **Build** dans la barre PlatformIO.

Ou depuis un terminal PlatformIO :

```bash
pio run
```

---

## Téléverser sur le Tab5

Connecter le Tab5 en USB puis utiliser :

```bash
pio run -t upload
```

Ou le bouton **Upload** de PlatformIO.

## Moniteur série

Le projet utilise une liaison série à :

```text
115200 bauds
```

Pour ouvrir le moniteur :

```bash
pio device monitor
```

---

## Organisation du code

```text
include/
  radio_interface.h   Interface radio <-> IHM (les écrans n'appellent que ces fonctions)
  decoder.h           Décodeur des trames (B03)
  ihm.h               Écrans, couleurs, captures partagées avec l'analyseur
src/
  main.cpp            setup() / loop() : moniteur série + radio + IHM
  radio/radio.cpp     Partie A : CC1101 (test, scan RSSI, recherche de fréquence, captures RAW et FSK)
  decoder.cpp         Partie B : décodage EV1527 (PWM) des captures RAW, affichage des paquets FSK
  ihm/*.cpp           Partie C : accueil, scanner, visualiseurs RAW et FSK, analyseur
  victime/            Émetteur de test (2e module CC1101) : FSK, OOK, GFSK, mode automatique
docs/                 Spécification radio et analyse des risques cyber
```

### Deux programmes dans le même projet

| Environnement PlatformIO | Programme | Fichiers compilés |
|---|---|---|
| `env:tab5` (par défaut) | Récepteur Flipper0 | tout `src/` sauf `src/victime/` |
| `env:victime` | Émetteur de test | `src/victime/` uniquement |

Choisir l'environnement dans la barre du bas de VS Code, ou `pio run -e victime -t upload`.

### Câblage du CC1101 (M-BUS de la Tab5)

| CC1101 | GPIO Tab5 | Broche M-BUS |
|---|---|---|
| VCC (3,3 V uniquement) | 3V3 | 12 |
| GND | GND | 1 |
| SCK | G5 | 11 |
| MISO (GDO1) | G19 | 9 |
| MOSI | G18 | 7 |
| CSN | G2 | 21 |
| GDO0 | G3 | 19 |
| GDO2 | G4 (émetteur uniquement) | — |

### Commandes du moniteur série (récepteur)

| Touche | Action |
|---|---|
| `t` | A03 – test du raccordement |
| `s` | A04 – scan RSSI 433,05–434,79 MHz, 3 bandes × 5 passes (CSV `SCAN;…`) |
| `f` | A04 – recherche de la fréquence d'une télécommande (bouton appuyé), mémorisée pour RAW/FSK |
| `r` | A05 – capture RAW horodatée (CSV `RAW;…`) + décodage (`DEC_RAW;…`) |
| `p` | A05 – capture paquets FSK horodatée (CSV `PKT;…`) + `DEC_FSK;…` |
| `d` | B03 – tests du décodeur sans radio |
| `x` | arrêter |
| `h` | aide |

### Mode simulation

Dans `src/radio/radio.cpp`, `SIMULATION_RADIO = true` fait recevoir à l'IHM des signaux simulés, pour travailler sur les écrans sans CC1101.

---

## Développement

Le développement est organisé autour de quatre axes principaux :

- communication entre le Tab5 et le CC1101 ;
- acquisition et caractérisation des signaux 433 MHz ;
- interface graphique et stockage des captures ;
- conception d'un transceiver 433 MHz destiné à remplacer à terme le CC1101.

---

## Remarque

Les fonctions d'émission doivent être utilisées uniquement sur des systèmes et équipements de test autorisés, en respectant les fréquences, puissances et conditions d'utilisation applicables à la bande utilisée.
