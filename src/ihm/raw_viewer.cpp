#include <M5Unified.h>
#include "ihm.h"
#include "radio_interface.h"

// Configuration
static constexpr size_t MAX_PULSES = 2048;
static constexpr uint32_t FREQ_HZ = 433920000;

static constexpr uint64_t DEFAULT_WINDOW_US = 10000;
static constexpr uint64_t MIN_WINDOW_US = 500;

// Donnees de la capture
static int32_t pulses[MAX_PULSES];
static size_t pulseCount = 0;
static uint64_t totalDuration = 0;
static float peakRSSI = 0;
static uint32_t lostCount = 0;
static RawCaptureView rawCaptureInfo = {};

// Etat de l'acquisition
static bool capturing = false;

// Fenetre temporelle visible
static uint64_t viewStart = 0;
static uint64_t viewDuration = DEFAULT_WINDOW_US;

// Dimensions du chronogramme
static constexpr int GRAPH_X = 100;
static constexpr int GRAPH_Y = 390;

static int graphWidth;
static int graphHeight;

static uint64_t minValue(uint64_t a, uint64_t b) {
    return a < b ? a : b;
}

static uint64_t pulseDuration(int32_t pulse) {
    return pulse < 0 ?
        -static_cast<int64_t>(pulse) : pulse;
}

// convertit une durée en microsecondes en une position sur l'axe X.
static int timeToX(uint64_t timeUs) {

    return GRAPH_X +
        (timeUs - viewStart) * graphWidth / viewDuration;
}

// dessine le repère et les impulsions comprises dans cette fenêtre
/* nous ne dessinons que les portions des impulsions comprises dans la fenêtre 
visible. Une impulsion peut commencer avant cette fenêtre ou se terminer après celle
-ci, notamment lorsqu'on zoome.*/
static void drawWaveform() {

    auto& d = M5.Display;

    d.fillRect(
        0, 360,
        d.width(), d.height() - 360,
        COLOR_BG
    );

    int highY = GRAPH_Y + 20;
    int lowY = GRAPH_Y + graphHeight - 20;

    // Niveaux logiques
    d.setTextSize(2);
    d.setTextColor(COLOR_MUTED);

    d.drawString("1", 65, highY - 8);
    d.drawString("0", 65, lowY - 8);

    d.drawFastHLine(
        GRAPH_X, highY, graphWidth, COLOR_BORDER
    );

    d.drawFastHLine(
        GRAPH_X, lowY, graphWidth, COLOR_BORDER
    );

    // Graduations temporelles
    for (int i = 0; i <= 5; i++) {

        int x = GRAPH_X + i * graphWidth / 5;

        uint64_t timeUs =
            viewStart + i * viewDuration / 5;

        d.drawFastVLine(
            x, GRAPH_Y, graphHeight, COLOR_BORDER
        );

        char label[24];

        snprintf(label, sizeof(label),
                 "%.2f", timeUs / 1000.0);

        d.drawString(
            label,
            x - 30,
            GRAPH_Y + graphHeight + 15
        );
    }

    d.drawString(
        "Time (ms)",
        d.width() / 2 - 60,
        GRAPH_Y + graphHeight + 45
    );

    if (pulseCount == 0) {

        d.drawString(
            "Waiting for capture...",
            GRAPH_X + 40,
            GRAPH_Y + graphHeight / 2
        );

        return;
    }

    // Reconstruction du signal
    uint64_t t = 0;
    uint64_t viewEnd = viewStart + viewDuration;

    for (size_t i = 0; i < pulseCount; i++) {

        uint64_t nextT = t + pulseDuration(pulses[i]);

        // Impulsion situee avant la fenetre
        if (nextT <= viewStart) {
            t = nextT;
            continue;
        }

        // Impulsion situee apres la fenetre
        if (t >= viewEnd) {
            break;
        }

        // Limitation de l'impulsion a la zone visible
        uint64_t visibleStart =
            t < viewStart ? viewStart : t;

        uint64_t visibleEnd =
            minValue(nextT, viewEnd);

        int x1 = timeToX(visibleStart);
        int x2 = timeToX(visibleEnd);

        bool high = pulses[i] > 0;

        int y = high ? highY : lowY;

        // Segment horizontal
        d.drawLine(x1, y, x2, y, COLOR_ACCENT);

        // Front montant ou descendant
        if (i > 0 && t > viewStart) {

            bool previousHigh = pulses[i - 1] > 0;

            if (previousHigh != high) {

                d.drawLine(
                    x1, highY,
                    x1, lowY,
                    COLOR_ACCENT
                );
            }
        }

        t = nextT;
    }
}

//
struct RawButton {
    int x;
    int w;
    const char* text;

    bool contains(int tx, int ty) const {
        return tx >= x && tx < x + w &&
               ty >= 195 && ty < 255;
    }
};


// outons et informations sur la capture
static const RawButton buttons[] = {
    {40,   175, "START"},
    {235,  175, "STOP"},
    {440,  150, "ZOOM +"},
    {610,  150, "ZOOM -"},
    {790,  130, "<"},
    {940,  130, ">"}
};

static void drawControls() {

    auto& d = M5.Display;

    for (size_t i = 0; i < 6; i++) {

        const auto& b = buttons[i];

        uint16_t color = COLOR_CARD;

        if (i == 0) color = COLOR_SELECTED;
        if (i == 1) color = 0xA145;

        d.fillRoundRect(
            b.x, 195, b.w, 60, 10, color
        );

        d.drawRoundRect(
            b.x, 195, b.w, 60, 10, COLOR_BORDER
        );

        d.setTextSize(2);
        d.setTextColor(COLOR_TEXT);

        d.drawString(b.text, b.x + 20, 215);
    }
}

static void drawInfo(const char* status) {

    auto& d = M5.Display;

    d.fillRect(
        40, 270,
        d.width() - 80, 85,
        COLOR_CARD
    );

    d.setTextSize(2);
    d.setTextColor(COLOR_ACCENT);

    char buffer[160];

    snprintf(
        buffer, sizeof(buffer),
        "Freq: %.3f MHz   Pulses: %u   Duration: %.2f ms",
        FREQ_HZ / 1000000.0,
        static_cast<unsigned>(pulseCount),
        totalDuration / 1000.0
    );

    d.drawString(buffer, 55, 282);

    d.setTextColor(COLOR_MUTED);

    if (pulseCount > 0) {
        snprintf(
            buffer, sizeof(buffer),
            "RSSI max: %.1f dBm   Lost: %lu   %s",
            peakRSSI,
            static_cast<unsigned long>(lostCount),
            status
        );
    } else {
        snprintf(buffer, sizeof(buffer), "%s", status);
    }

    d.drawString(buffer, 55, 320);
}

// recpetion et stockage d'une capture 
bool setRawCapture(
    const int32_t* data,
    size_t count,
    float rssiMax,
    uint32_t lostPulses,
    uint32_t id,
    int64_t timestampUs
) {

    if (data == nullptr ||
        count == 0 ||
        count > MAX_PULSES) {

        return false;
    }

    uint64_t duration = 0;

    // Validation des donnees
    for (size_t i = 0; i < count; i++) {

        if (data[i] == 0) return false;

        duration += pulseDuration(data[i]);
    }

    // Copie de la capture
    for (size_t i = 0; i < count; i++) {
        pulses[i] = data[i];
    }

    pulseCount = count;
    peakRSSI = rssiMax;
    lostCount = lostPulses;
    totalDuration = duration;

    viewStart = 0;

    viewDuration = minValue(
        DEFAULT_WINDOW_US, totalDuration
    );

    rawCaptureInfo.rssiMax = rssiMax;
    rawCaptureInfo.lostPulses = lostPulses;
    rawCaptureInfo.id = id;
    rawCaptureInfo.timestampUs = timestampUs;
    rawCaptureInfo.simulated = radioIsSimulated();

    return true;
}

// Simuler une attente de 700 ms avant la réception de la trame

static void startCapture() {

    if (capturing) return;

    if (!radioRawStart()) {
        drawInfo("Radio error");
        return;
    }

    capturing = true;

    pulseCount = 0;
    totalDuration = 0;

    viewStart = 0;
    viewDuration = DEFAULT_WINDOW_US;

    drawInfo("Waiting for signal...");
    drawWaveform();
}

void stopRawViewer() {

    if (!capturing) return;

    radioRawStop();

    capturing = false;

    drawInfo("Stopped");
}
void updateRawViewer() {

    if (!capturing) return;

    RawRxState state = radioRawPoll();

    switch (state) {

        case RawRxState::WAITING:
            break;

        case RawRxState::COMPLETE:

            capturing = false;

            drawInfo("Capture complete");
            drawWaveform();

            break;

        case RawRxState::ERROR:

            capturing = false;

            drawInfo("Capture error");

            break;

        case RawRxState::IDLE:

            capturing = false;

            drawInfo("Stopped");

            break;
    }
}

// zoom et deplacement 

static void clampWindow() {

    if (pulseCount == 0) return;

    if (viewDuration > totalDuration) {
        viewDuration = totalDuration;
    }

    if (viewStart > totalDuration - viewDuration) {
        viewStart = totalDuration - viewDuration;
    }
}

static void zoomIn() {

    if (pulseCount == 0) return;

    uint64_t minimum =
        minValue(MIN_WINDOW_US, totalDuration);

    viewDuration /= 2;

    if (viewDuration < minimum) {
        viewDuration = minimum;
    }

    clampWindow();
    drawWaveform();
}

static void zoomOut() {

    if (pulseCount == 0) return;

    viewDuration *= 2;

    clampWindow();
    drawWaveform();
}

static void moveLeft() {

    if (pulseCount == 0) return;

    uint64_t step = viewDuration / 2;

    viewStart =
        viewStart > step ? viewStart - step : 0;

    drawWaveform();
}

static void moveRight() {

    if (pulseCount == 0) return;

    viewStart += viewDuration / 2;

    clampWindow();
    drawWaveform();
}

// Initialisation de l'écran et gestion tactile

void drawRawViewer() {

    drawScreenFrame(
    "Read RAW",
    radioIsSimulated() ?
        "OOK signal capture - DEMO MODE" :
        "OOK signal capture - CC1101"
);

    graphWidth =
        M5.Display.width() - GRAPH_X - 55;

    graphHeight =
        M5.Display.height() - GRAPH_Y - 75;

    drawControls();

    drawInfo(
        pulseCount > 0 ? "Capture complete" : "Ready"
    );

    drawWaveform();
}

void handleRawViewerTouch(int x, int y) {

    for (size_t i = 0; i < 6; i++) {

        if (!buttons[i].contains(x, y)) {
            continue;
        }

        switch (i) {

            case 0:
                startCapture();
                break;

            case 1:
                stopRawViewer();
                break;

            case 2:
                zoomIn();
                break;

            case 3:
                zoomOut();
                break;

            case 4:
                moveLeft();
                break;

            case 5:
                moveRight();
                break;
        }

        return;
    }
}

bool getRawCapture(RawCaptureView& capture) {

    if (pulseCount == 0) {
        return false;
    }

    capture = rawCaptureInfo;

    capture.data = pulses;
    capture.count = pulseCount;

    return true;
}
