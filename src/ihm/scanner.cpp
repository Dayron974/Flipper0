#include <M5Unified.h>
#include "ihm.h"
#include "radio_interface.h"

// Parametres du balayage
static constexpr uint32_t FREQ_MIN = 433050000;
static constexpr uint32_t FREQ_MAX = 434790000;
static constexpr uint32_t FREQ_STEP = 25000;

static constexpr int NB_POINTS =
    (FREQ_MAX - FREQ_MIN) / FREQ_STEP + 1;

// Echelle verticale du graphique
static constexpr float RSSI_MIN = -120.0f;
static constexpr float RSSI_MAX = -40.0f;

// Couleurs specifiques au scanner
static constexpr uint16_t COLOR_PEAK = 0xFFE0;
static constexpr uint16_t COLOR_STOP = 0xA145;

// Un pic doit depasser le niveau moyen de 20 dB pour devenir
// la frequence de capture RAW / FSK (meme regle que la commande f)
static constexpr float PEAK_MARGIN_DB = 20.0f;

// Bandes passantes disponibles, en kHz
static constexpr int bandwidths[] = {58, 135, 325};

// Etat du scanner
static bool running = false;
static int selectedProfile = 0;
static int pointIndex = 0;

// Resultats
static float rssiValues[NB_POINTS];
static float peakRSSI = -130.0f;
static uint32_t peakFrequency = 0;

// Dimensions du graphique
static constexpr int GRAPH_X = 105;
static constexpr int GRAPH_Y = 340;

static int graphWidth;
static int graphHeight;

static int frequencyToX(uint32_t frequency) {

    return GRAPH_X +
        (int)((double)(frequency - FREQ_MIN)
        / (FREQ_MAX - FREQ_MIN) * graphWidth);
}

static int rssiToY(float rssi) {

    if (rssi < RSSI_MIN) rssi = RSSI_MIN;
    if (rssi > RSSI_MAX) rssi = RSSI_MAX;

    return GRAPH_Y +
        (int)((RSSI_MAX - rssi)
        / (RSSI_MAX - RSSI_MIN) * graphHeight);
}

static void drawGrid() {

    M5.Display.fillRect(
        0, 320,
        M5.Display.width(),
        M5.Display.height() - 320,
        COLOR_BG
    );

    M5.Display.setTextSize(2);
    M5.Display.setTextColor(COLOR_MUTED);

    // Graduations RSSI
    for (int r = -120; r <= -40; r += 20) {

        int y = rssiToY(r);

        M5.Display.drawFastHLine(
            GRAPH_X, y, graphWidth, COLOR_BORDER
        );

        char label[16];
        snprintf(label, sizeof(label), "%d", r);

        M5.Display.drawString(label, 35, y - 8);
    }

    // Graduations de frequence
    for (int i = 0; i <= 5; i++) {

        uint32_t f =
            FREQ_MIN + (FREQ_MAX - FREQ_MIN) * i / 5;

        int x = frequencyToX(f);

        M5.Display.drawFastVLine(
            x, GRAPH_Y, graphHeight, COLOR_BORDER
        );

        char label[16];

        snprintf(label, sizeof(label),
                 "%.2f", f / 1000000.0);

        M5.Display.drawString(
            label,
            x - 35,
            GRAPH_Y + graphHeight + 15
        );
    }

    // Axes principaux
    M5.Display.drawFastVLine(
        GRAPH_X, GRAPH_Y, graphHeight, COLOR_TEXT
    );

    M5.Display.drawFastHLine(
        GRAPH_X, GRAPH_Y + graphHeight,
        graphWidth, COLOR_TEXT
    );

    M5.Display.drawString("dBm", 30, GRAPH_Y - 25);

    M5.Display.drawString(
        "MHz",
        M5.Display.width() - 50,
        GRAPH_Y + graphHeight + 40
    );
}

static void drawScannerButton(
    int x, int y, int w, int h,
    const char* text, uint16_t color
) {

    M5.Display.fillRoundRect(
        x, y, w, h, 10, color
    );

    M5.Display.drawRoundRect(
        x, y, w, h, 10, COLOR_BORDER
    );

    M5.Display.setTextSize(2);
    M5.Display.setTextColor(COLOR_TEXT);

    M5.Display.drawString(text, x + 20, y + 20);
}

static void drawControls() {

    drawScannerButton(
        40, 195, 175, 60,
        "START", COLOR_SELECTED
    );

    drawScannerButton(
        235, 195, 175, 60,
        "STOP", COLOR_STOP
    );

    for (int i = 0; i < 3; i++) {

        char label[16];
        snprintf(label, sizeof(label),
                 "%d kHz", bandwidths[i]);

        drawScannerButton(
            440 + i * 165, 195, 150, 60,
            label,
            i == selectedProfile ?
                COLOR_SELECTED : COLOR_CARD
        );
    }
}

static void drawStatus(const char* status) {

    M5.Display.fillRect(
        40, 270,
        M5.Display.width() - 80,
        45, COLOR_BG
    );

    M5.Display.setTextSize(2);
    M5.Display.setTextColor(COLOR_MUTED);

    char buffer[128];

    snprintf(buffer, sizeof(buffer),
             "%s - %d/%d",
             status, pointIndex, NB_POINTS);

    M5.Display.drawString(buffer, 40, 280);

    if (pointIndex > 0) {

        M5.Display.setTextColor(COLOR_ACCENT);

        snprintf(buffer, sizeof(buffer),
                 "Peak: %.1f dBm @ %.3f MHz",
                 peakRSSI,
                 peakFrequency / 1000000.0);

        M5.Display.drawString(buffer, 650, 280);
    }
}

static void resetResults() {

    pointIndex = 0;
    peakRSSI = -130.0f;
    peakFrequency = 0;
}

void drawScanner() {

    drawScreenFrame(
        "Frequency Scanner",
        "RSSI measurement and frequency scanning"
    );

    graphWidth = M5.Display.width() - GRAPH_X - 45;

    graphHeight =
        M5.Display.height() - GRAPH_Y - 65;

    resetResults();

    drawControls();
    drawGrid();
    drawStatus("Ready");
}

static void startScanner() {

    if (running) return;

    resetResults();
    drawGrid();

    if (!radioScanStart(selectedProfile)) {
        drawStatus("Radio error");
        return;
    }

    running = true;

    drawStatus("Scanning");
}

static void finishScanner(const char* status) {

    if (!running) return;

    running = false;

    radioScanStop();

    // Marqueur frequentiel du pic RSSI
    if (pointIndex > 0) {

        int x = frequencyToX(peakFrequency);

        for (int y = GRAPH_Y;
             y < GRAPH_Y + graphHeight;
             y += 12) {

            M5.Display.drawFastVLine(
                x, y, 5, COLOR_PEAK
            );
        }
    }

    // Pic nettement au-dessus du bruit :
    // il devient la frequence des captures RAW et FSK
    const char* message = status;

    if (pointIndex > 0) {

        float sum = 0;

        for (int i = 0; i < pointIndex; i++) {
            sum += rssiValues[i];
        }

        float noise = sum / pointIndex;

        if (peakRSSI - noise >= PEAK_MARGIN_DB) {
            radioSetFrequency(peakFrequency);
            message = "Peak set as capture freq";
        }
    }

    drawStatus(message);
}

void stopScanner() {
    finishScanner("Stopped");
}

bool isScannerRunning() {
    return running;
}

void updateScanner() {

    if (!running) return;

    // Frequence courante
    uint32_t frequency =
        FREQ_MIN + pointIndex * FREQ_STEP;

    // Acquisition radio
    float rssiMax;

    float rssiMean =
        radioScanMeasure(frequency, &rssiMax);

    rssiValues[pointIndex] = rssiMean;

    // Recherche du pic
    if (pointIndex == 0 || rssiMax > peakRSSI) {

        peakRSSI = rssiMax;
        peakFrequency = frequency;
    }

    // Coordonnees du nouveau point
    int x = frequencyToX(frequency);
    int y = rssiToY(rssiMean);

    // Liaison avec le point precedent
    if (pointIndex > 0) {

        uint32_t previousFrequency =
            frequency - FREQ_STEP;

        int previousX =
            frequencyToX(previousFrequency);

        int previousY =
            rssiToY(rssiValues[pointIndex - 1]);

        M5.Display.drawLine(
            previousX, previousY,
            x, y,
            COLOR_ACCENT
        );

    } else {

        M5.Display.drawPixel(x, y, COLOR_ACCENT);
    }

    pointIndex++;

    if (pointIndex >= NB_POINTS) {

        finishScanner("Complete");

    } else if (pointIndex % 5 == 0) {

        drawStatus("Scanning");
    }
}

static bool inside(
    int x, int y,
    int bx, int by, int bw, int bh
) {
    return x >= bx && x < bx + bw &&
           y >= by && y < by + bh;
}

void handleScannerTouch(int x, int y) {

    // START
    if (inside(x, y, 40, 195, 175, 60)) {

        startScanner();
        return;
    }

    // STOP
    if (inside(x, y, 235, 195, 175, 60)) {

        stopScanner();
        return;
    }

    // Interdiction de changer de profil
    // pendant une acquisition
    if (running) return;

    // Selection de la bande passante
    for (int i = 0; i < 3; i++) {

        if (inside(x, y,
                   440 + i * 165, 195,
                   150, 60)) {

            selectedProfile = i;

            resetResults();

            drawControls();
            drawGrid();
            drawStatus("Ready");

            return;
        }
    }
}