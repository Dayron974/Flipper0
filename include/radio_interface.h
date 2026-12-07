#pragma once

// =====================================================================
//  Interface entre la radio (partie A) et l'IHM (partie C)
//  L'IHM n'appelle que ces fonctions : elle ne touche jamais au CC1101.
// =====================================================================

#include <stdint.h>

// ================= GENERAL =================

void radioInit();                 // SPI + broches, a appeler dans setup()
void radioService();              // a appeler a chaque tour de loop()
void radioCommandeSerie(char c);  // commandes du moniteur serie (t s f r p d x)
void radioAideSerie();
bool radioIsSimulated();          // true = donnees simulees, pas de CC1101

// Frequence utilisee pour les captures RAW et FSK
uint32_t radioGetFrequency();
void radioSetFrequency(uint32_t frequencyHz);

// ================= SCANNER =================

bool radioScanStart(uint8_t profile);

float radioScanMeasure(
    uint32_t frequencyHz,
    float* rssiMax
);

void radioScanStop();

// ================= RAW =================

enum class RawRxState {
    IDLE,
    WAITING,
    COMPLETE,
    ERROR
};

bool radioRawStart();
void radioRawStop();
bool radioRawIsRunning();
RawRxState radioRawPoll();

// ================= FSK =================

enum class FskRxState {
    IDLE,
    WAITING,
    COMPLETE,
    ERROR
};

bool radioFskStart();
void radioFskStop();
bool radioFskIsRunning();
FskRxState radioFskPoll();
