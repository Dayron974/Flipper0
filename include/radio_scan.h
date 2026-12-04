#pragma once

#include <stdint.h>

bool radioScanStart(uint8_t profile);
float radioScanMeasure(uint32_t frequencyHz, float* rssiMax);
void radioScanStop();