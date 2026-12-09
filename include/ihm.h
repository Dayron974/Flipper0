#ifndef IHM_H
#define IHM_H

#include <stdint.h>
#include <stddef.h>

// Couleurs RGB565 communes
constexpr uint16_t COLOR_BG       = 0x10A3;
constexpr uint16_t COLOR_CARD     = 0x1926;
constexpr uint16_t COLOR_BORDER   = 0x32CB;
constexpr uint16_t COLOR_ACCENT   = 0x5EF5;
constexpr uint16_t COLOR_TEXT     = 0xFFFF;
constexpr uint16_t COLOR_MUTED    = 0x94F6;
constexpr uint16_t COLOR_SELECTED = 0x1B69;

// ==================================================
// Enumeration des ecrans
// ==================================================

enum class Screen {
    HOME,
    SCANNER,
    RAW_VIEWER,
    FSK_VIEWER,
    ANALYZER,
    SAVED_SIGNALS,
    SETTINGS
};

void initIHM();
void updateIHM();
void showScreen(Screen screen);

// Menu principal
void drawHome();
void handleHomeTouch(int x, int y);

/* --------------------- Ecrans ----------------*/ 

//Scanner 
void drawScanner();
void updateScanner();
void handleScannerTouch(int x, int y);
void stopScanner();
bool isScannerRunning();

// RAW Viewer
void drawRawViewer();
void updateRawViewer();
void handleRawViewerTouch(int x, int y);
void stopRawViewer();

// Interface de reception des captures
bool setRawCapture(
    const int32_t* data,
    size_t count,
    float rssiMax,
    uint32_t lostPulses,
    uint32_t id,
    int64_t timestampUs
);

// FSK Viewer
void drawFskViewer();
void updateFskViewer();
void handleFskViewerTouch(int x, int y);
void stopFskViewer();

bool setFskCapture(
    const uint8_t* data,
    size_t count,
    size_t originalLength,
    float rssi,
    uint8_t lqi,
    bool crcOK,
    uint32_t id,
    int64_t timestampUs
);
void drawSavedSignals();
void drawSettings();

// Elements graphiques communs
void drawScreenFrame(
    const char* title,
    const char* description
);

// ==========================================================
// Acces aux captures
// ==========================================================

struct RawCaptureView {

    const int32_t* data;
    size_t count;

    float rssiMax;
    uint32_t lostPulses;

    uint32_t id;
    int64_t timestampUs;

    bool simulated;
};

struct FskCaptureView {

    const uint8_t* data;
    size_t count;
    size_t originalLength;

    float rssi;
    uint8_t lqi;
    bool crcOK;

    uint32_t id;
    int64_t timestampUs;

    bool simulated;
};

bool getRawCapture(RawCaptureView& capture);
bool getFskCapture(FskCaptureView& capture);

// ==========================================================
// Analyzer
// ==========================================================

void drawAnalyzer();
void handleAnalyzerTouch(int x, int y);

#endif