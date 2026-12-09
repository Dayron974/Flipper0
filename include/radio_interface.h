#pragma once

#include <stdint.h>

// Configuration generale
bool radioIsSimulated();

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
