#pragma once
#include <Arduino.h>

// Decodeur B03 adapte a la capture A05 (durees signees en us : + = haut, - = bas)
void analyserRAW(const int32_t* d, size_t n, uint32_t perdus, uint32_t id);
void analyserFSK(const uint8_t* d, size_t n, bool crcOK, bool tronque, uint32_t id);
void testDecodeur();

// --- Caracterisation du signal (ne decode pas le message, decrit le codage) ---
struct RawCharacter {
  bool        valid;        // false si pas assez d'impulsions
  uint32_t    T;            // unite de temps estimee (us)
  float       fracT;        // part des durees ~ 1 T
  float       frac2T;       // part des durees ~ 2 T
  float       frac3T;       // part des durees ~ 3 T
  uint16_t    longGaps;     // silences longs (>= 8 T) = synchros / separations
  uint16_t    frames;       // nombre de trames estime
  const char* encoding;     // "Manchester", "PWM (EV1527/PT2262)", "PPM", "indetermine"
};

RawCharacter caracteriserRAW(const int32_t* d, size_t n);
void afficherCaracterisation(const int32_t* d, size_t n, uint32_t id);  // ligne CARAC;...