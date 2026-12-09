#include <M5Unified.h>
#include "ihm.h"

#include <algorithm>
#include <cstdio>

// ==========================================================
// Configuration
// ==========================================================

static constexpr size_t MAX_RAW_PULSES = 2048;
static constexpr size_t NB_BINS = 9;

static constexpr uint16_t COLOR_WARNING = 0xFD20;
static constexpr uint16_t COLOR_ANALYSIS_ERROR = 0xF800;

static bool rawSelected = true;

// Limites superieures exclusives des classes
static const uint32_t binLimits[NB_BINS - 1] = {
    100,
    250,
    500,
    800,
    1500,
    3000,
    6000,
    12000
};

static const char* binLabels[NB_BINS] = {
    "<100",
    "100-250",
    "250-500",
    "500-800",
    "800-1500",
    "1.5k-3k",
    "3k-6k",
    "6k-12k",
    "12k+"
};

// ==========================================================
// Resultats de l'analyse RAW
// ==========================================================

struct RawAnalysis {

    uint64_t totalUs;
    uint64_t highUs;
    uint64_t lowUs;

    uint32_t minUs;
    uint32_t maxUs;

    double meanUs;
    double dutyCycle;

    uint32_t estimatedT;

    size_t histogram[NB_BINS];

    size_t gapCount;
    size_t comparedIntervals;
    size_t matchingIntervals;
};

// ==========================================================
// Resultats de l'analyse FSK
// ==========================================================

struct FskAnalysis {

    size_t totalBits;
    size_t ones;
    size_t zeros;

    size_t distinctBytes;

    double onesRatio;
};

// ==========================================================
// Valeur absolue d'une duree signee
// ==========================================================

static uint32_t pulseAbs(int32_t value) {

    if (value < 0) {
        return (uint32_t)(-(int64_t)value);
    }

    return (uint32_t)value;
}

// ==========================================================
// Estimation de la duree elementaire T
// ==========================================================

static uint32_t estimateT(
    const RawCaptureView& capture
) {

    static uint32_t samples[MAX_RAW_PULSES];

    size_t n = 0;

    // Ignorer la premiere duree potentiellement tronquee
    for (size_t i = 1; i < capture.count; i++) {

        uint32_t duration = pulseAbs(capture.data[i]);

        if (duration >= 80 &&
            duration <= 3000 &&
            n < MAX_RAW_PULSES) {

            samples[n++] = duration;
        }
    }

    if (n < 8) return 0;

    std::sort(samples, samples + n);

    // Premier quartile
    return samples[(n - 1) / 4];
}

// ==========================================================
// Comparaison de deux intervalles RAW
// Les bornes de fin sont exclues.
// ==========================================================

static bool compareIntervals(
    const int32_t* data,
    size_t start1,
    size_t end1,
    size_t start2,
    size_t end2
) {

    size_t count1 = end1 - start1;
    size_t count2 = end2 - start2;

    if (count1 == 0 || count1 != count2) {
        return false;
    }

    for (size_t i = 0; i < count1; i++) {

        int32_t a = data[start1 + i];
        int32_t b = data[start2 + i];

        // Verification de la polarite
        if ((a > 0) != (b > 0)) {
            return false;
        }

        uint32_t durationA = pulseAbs(a);
        uint32_t durationB = pulseAbs(b);

        uint32_t difference =
            durationA > durationB ?
            durationA - durationB :
            durationB - durationA;

        // Tolerance de 25 % par rapport a A
        if ((uint64_t)difference * 4 > durationA) {
            return false;
        }
    }

    return true;
}

// ==========================================================
// Recherche de motifs repetitifs
// ==========================================================

static void detectRepetitions(
    const RawCaptureView& capture,
    RawAnalysis& result
) {

    if (result.estimatedT == 0) return;

    uint64_t threshold =
        (uint64_t)result.estimatedT * 8;

    size_t previousGap = capture.count;
    size_t olderGap = capture.count;

    for (size_t i = 1; i < capture.count; i++) {

        int32_t value = capture.data[i];

        // Recherche d'un niveau bas suffisamment long
        if (value >= 0 ||
            pulseAbs(value) < threshold) {

            continue;
        }

        result.gapCount++;

        if (olderGap != capture.count &&
            previousGap != capture.count) {

            result.comparedIntervals++;

            if (compareIntervals(
                    capture.data,
                    olderGap + 1,
                    previousGap,
                    previousGap + 1,
                    i
                )) {

                result.matchingIntervals++;
            }
        }

        olderGap = previousGap;
        previousGap = i;
    }
}

// ==========================================================
// Analyse complete RAW
// ==========================================================

static RawAnalysis analyzeRaw(
    const RawCaptureView& capture
) {

    RawAnalysis result = {};

    if (capture.count == 0) return result;

    result.minUs = UINT32_MAX;

    for (size_t i = 0; i < capture.count; i++) {

        int32_t pulse = capture.data[i];
        uint32_t duration = pulseAbs(pulse);

        result.totalUs += duration;

        if (pulse > 0) {
            result.highUs += duration;
        } else {
            result.lowUs += duration;
        }

        if (duration < result.minUs) {
            result.minUs = duration;
        }

        if (duration > result.maxUs) {
            result.maxUs = duration;
        }

        // Recherche de la classe de l'histogramme
        size_t bin = 0;

        while (bin < NB_BINS - 1 &&
               duration >= binLimits[bin]) {

            bin++;
        }

        result.histogram[bin]++;
    }

    result.meanUs =
        (double)result.totalUs / capture.count;

    if (result.totalUs > 0) {

        result.dutyCycle =
            100.0 * result.highUs / result.totalUs;
    }

    // Eviter les interpretations temporelles
    // si des impulsions ont ete perdues.
    if (capture.lostPulses == 0) {

        result.estimatedT = estimateT(capture);

        detectRepetitions(capture, result);
    }

    return result;
}

// ==========================================================
// Analyse complete FSK
// ==========================================================

static FskAnalysis analyzeFsk(
    const FskCaptureView& capture
) {

    FskAnalysis result = {};

    bool seen[256] = {};

    result.totalBits = capture.count * 8;

    for (size_t i = 0; i < capture.count; i++) {

        uint8_t value = capture.data[i];

        if (!seen[value]) {

            seen[value] = true;
            result.distinctBytes++;
        }

        for (int bit = 0; bit < 8; bit++) {

            if ((value >> bit) & 1) {
                result.ones++;
            } else {
                result.zeros++;
            }
        }
    }

    if (result.totalBits > 0) {

        result.onesRatio =
            100.0 * result.ones / result.totalBits;
    }

    return result;
}

// ==========================================================
// Affichage des onglets
// ==========================================================

static void drawTabs() {

    auto& d = M5.Display;

    uint16_t rawColor =
        rawSelected ? COLOR_SELECTED : COLOR_CARD;

    uint16_t fskColor =
        rawSelected ? COLOR_CARD : COLOR_SELECTED;

    d.fillRoundRect(
        40, 195, 175, 60, 10, rawColor
    );

    d.fillRoundRect(
        235, 195, 175, 60, 10, fskColor
    );

    d.drawRoundRect(
        40, 195, 175, 60, 10, COLOR_BORDER
    );

    d.drawRoundRect(
        235, 195, 175, 60, 10, COLOR_BORDER
    );

    d.setTextSize(2);
    d.setTextColor(COLOR_TEXT);

    d.drawString("RAW", 95, 215);
    d.drawString("FSK", 290, 215);
}

// ==========================================================
// Effacement de la zone d'analyse
// ==========================================================

static void clearAnalysis() {

    auto& d = M5.Display;

    d.fillRect(
        0, 265,
        d.width(), d.height() - 265,
        COLOR_BG
    );
}

// ==========================================================
// Affichage de l'histogramme RAW
// ==========================================================

static void drawHistogram(
    const RawAnalysis& result
) {

    auto& d = M5.Display;

    d.fillRoundRect(
        40, 445,
        d.width() - 80, 245,
        10, COLOR_CARD
    );

    d.setTextSize(2);
    d.setTextColor(COLOR_TEXT);

    d.drawString(
        "Pulse duration histogram (us)",
        60, 460
    );

    size_t maxCount = 0;

    for (size_t i = 0; i < NB_BINS; i++) {

        if (result.histogram[i] > maxCount) {
            maxCount = result.histogram[i];
        }
    }

    if (maxCount == 0) return;

    int graphX = 60;
    int baseY = 630;

    int graphW = d.width() - 120;
    int graphH = 110;

    int slotW = graphW / NB_BINS;
    int barW = slotW - 40;

    d.drawFastHLine(
        graphX, baseY,
        graphW, COLOR_BORDER
    );

    for (size_t i = 0; i < NB_BINS; i++) {

        int x = graphX + i * slotW + 20;

        int height = (int)(
            (uint64_t)result.histogram[i] *
            graphH / maxCount
        );

        if (height > 0) {

            d.fillRect(
                x,
                baseY - height,
                barW,
                height,
                COLOR_ACCENT
            );
        }

        char buffer[16];

        snprintf(
            buffer, sizeof(buffer),
            "%u", (unsigned)result.histogram[i]
        );

        d.setTextColor(COLOR_TEXT);

        d.drawString(
            buffer,
            x + 5,
            baseY - height - 23
        );

        d.setTextColor(COLOR_MUTED);

        d.drawString(
            binLabels[i],
            graphX + i * slotW + 3,
            650
        );
    }
}

// ==========================================================
// Affichage de l'analyse RAW
// ==========================================================

static void drawRawAnalysis() {

    auto& d = M5.Display;

    clearAnalysis();

    RawCaptureView capture = {};

    if (!getRawCapture(capture)) {

        d.setTextSize(2);
        d.setTextColor(COLOR_MUTED);

        d.drawString(
            "No RAW capture available.",
            40, 300
        );

        d.drawString(
            "Capture a signal in Read RAW first.",
            40, 340
        );

        return;
    }

    RawAnalysis result = analyzeRaw(capture);

    char buffer[128];

    // Carte gauche : statistiques temporelles
    d.fillRoundRect(
        40, 275, 590, 160,
        10, COLOR_CARD
    );

    // Carte droite : structure du signal
    d.fillRoundRect(
        650, 275, 590, 160,
        10, COLOR_CARD
    );

    d.setTextSize(2);
    d.setTextColor(COLOR_MUTED);

    snprintf(
        buffer, sizeof(buffer),
        "RAW #%lu - %s",
        (unsigned long)capture.id,
        capture.simulated ? "DEMO" : "REAL"
    );

    d.drawString(buffer, 60, 285);

    d.setTextColor(COLOR_ACCENT);

    snprintf(
        buffer, sizeof(buffer),
        "Pulses: %u   RSSI: %.1f dBm",
        (unsigned)capture.count,
        capture.rssiMax
    );

    d.drawString(buffer, 60, 315);

    snprintf(
        buffer, sizeof(buffer),
        "Duration: %.2f ms",
        result.totalUs / 1000.0
    );

    d.drawString(buffer, 60, 345);

    snprintf(
        buffer, sizeof(buffer),
        "Min: %lu   Max: %lu us",
        (unsigned long)result.minUs,
        (unsigned long)result.maxUs
    );

    d.drawString(buffer, 60, 375);

    snprintf(
        buffer, sizeof(buffer),
        "Mean: %.1f us",
        result.meanUs
    );

    d.drawString(buffer, 60, 405);

    // Structure du signal
    d.setTextColor(COLOR_MUTED);
    d.drawString("Signal structure", 670, 285);

    d.setTextColor(COLOR_ACCENT);

    snprintf(
        buffer, sizeof(buffer),
        "Duty cycle: %.1f%%",
        result.dutyCycle
    );

    d.drawString(buffer, 670, 315);

    if (capture.lostPulses > 0) {

        d.setTextColor(COLOR_WARNING);

        snprintf(
            buffer, sizeof(buffer),
            "Lost pulses: %lu",
            (unsigned long)capture.lostPulses
        );

        d.drawString(buffer, 670, 345);

        d.drawString(
            "Timing inference skipped",
            670, 375
        );

    } else if (result.estimatedT == 0) {

        d.setTextColor(COLOR_MUTED);

        d.drawString(
            "Estimated T: unavailable",
            670, 345
        );

        d.drawString(
            "Not enough suitable pulses",
            670, 375
        );

    } else {

        snprintf(
            buffer, sizeof(buffer),
            "Estimated T: %lu us",
            (unsigned long)result.estimatedT
        );

        d.drawString(buffer, 670, 345);

        snprintf(
            buffer, sizeof(buffer),
            "Long low gaps: %u",
            (unsigned)result.gapCount
        );

        d.drawString(buffer, 670, 375);

        if (result.comparedIntervals > 0) {

            snprintf(
                buffer, sizeof(buffer),
                "Matching intervals: %u / %u",
                (unsigned)result.matchingIntervals,
                (unsigned)result.comparedIntervals
            );

            d.drawString(buffer, 670, 405);

        } else {

            d.setTextColor(COLOR_MUTED);

            d.drawString(
                "Not enough complete intervals",
                670, 405
            );
        }
    }

    drawHistogram(result);
}

// ==========================================================
// Affichage de l'analyse FSK
// ==========================================================

static void drawFskAnalysis() {

    auto& d = M5.Display;

    clearAnalysis();

    FskCaptureView capture = {};

    if (!getFskCapture(capture)) {

        d.setTextSize(2);
        d.setTextColor(COLOR_MUTED);

        d.drawString(
            "No FSK packet available.",
            40, 300
        );

        d.drawString(
            "Capture a packet in Read FSK first.",
            40, 340
        );

        return;
    }

    FskAnalysis result = analyzeFsk(capture);

    char buffer[128];

    d.fillRoundRect(
        40, 275, 590, 160,
        10, COLOR_CARD
    );

    d.fillRoundRect(
        650, 275, 590, 160,
        10, COLOR_CARD
    );

    d.setTextSize(2);
    d.setTextColor(COLOR_MUTED);

    snprintf(
        buffer, sizeof(buffer),
        "FSK #%lu - %s",
        (unsigned long)capture.id,
        capture.simulated ? "DEMO" : "REAL"
    );

    d.drawString(buffer, 60, 285);

    d.setTextColor(COLOR_ACCENT);

    snprintf(
        buffer, sizeof(buffer),
        "Packet length: %u bytes",
        (unsigned)capture.count
    );

    d.drawString(buffer, 60, 315);

    snprintf(
        buffer, sizeof(buffer),
        "RSSI: %.1f dBm",
        capture.rssi
    );

    d.drawString(buffer, 60, 345);

    snprintf(
        buffer, sizeof(buffer),
        "LQI: %u",
        (unsigned)capture.lqi
    );

    d.drawString(buffer, 60, 375);

    d.setTextColor(
        capture.crcOK ?
        COLOR_ACCENT :
        COLOR_ANALYSIS_ERROR
    );

    d.drawString(
        capture.crcOK ? "CRC: OK" : "CRC: KO",
        60, 405
    );

    // Analyse des donnees
    d.setTextColor(COLOR_MUTED);

    d.drawString("Data statistics", 670, 285);

    d.setTextColor(COLOR_ACCENT);

    snprintf(
        buffer, sizeof(buffer),
        "Payload bits: %u",
        (unsigned)result.totalBits
    );

    d.drawString(buffer, 670, 315);

    snprintf(
        buffer, sizeof(buffer),
        "Bits 1: %u",
        (unsigned)result.ones
    );

    d.drawString(buffer, 670, 345);

    snprintf(
        buffer, sizeof(buffer),
        "Bits 0: %u",
        (unsigned)result.zeros
    );

    d.drawString(buffer, 670, 375);

    snprintf(
        buffer, sizeof(buffer),
        "Distinct bytes: %u",
        (unsigned)result.distinctBytes
    );

    d.drawString(buffer, 670, 405);

    // Zone graphique
    d.fillRoundRect(
        40, 445,
        d.width() - 80, 245,
        10, COLOR_CARD
    );

    d.setTextColor(COLOR_TEXT);

    d.drawString(
        "Payload bit distribution",
        60, 460
    );

    int barX = 60;
    int barY = 515;

    int barW = d.width() - 120;
    int barH = 60;

    d.fillRect(
        barX, barY, barW, barH,
        COLOR_BORDER
    );

    if (result.totalBits > 0) {

        int onesWidth = (int)(
            result.onesRatio * barW / 100.0
        );

        d.fillRect(
            barX, barY, onesWidth, barH,
            COLOR_ACCENT
        );

        d.setTextColor(COLOR_ACCENT);

        snprintf(
            buffer, sizeof(buffer),
            "1: %.1f%%",
            result.onesRatio
        );

        d.drawString(buffer, 60, 595);

        d.setTextColor(COLOR_MUTED);

        snprintf(
            buffer, sizeof(buffer),
            "0: %.1f%%",
            100.0 - result.onesRatio
        );

        d.drawString(buffer, 650, 595);

    } else {

        d.setTextColor(COLOR_MUTED);
        d.drawString("Empty payload", 60, 595);
    }

    if (capture.originalLength > capture.count) {

        d.setTextColor(COLOR_WARNING);

        snprintf(
            buffer, sizeof(buffer),
            "Truncated packet: %u bytes announced",
            (unsigned)capture.originalLength
        );

        d.drawString(buffer, 60, 650);
    }
}

// ==========================================================
// Actualisation du contenu
// ==========================================================

static void drawAnalysisContent() {

    if (rawSelected) {
        drawRawAnalysis();
    } else {
        drawFskAnalysis();
    }
}

// ==========================================================
// Gestion tactile
// ==========================================================

void handleAnalyzerTouch(int x, int y) {

    if (y < 195 || y >= 255) return;

    // Onglet RAW
    if (x >= 40 && x < 215) {

        rawSelected = true;

        drawTabs();
        drawAnalysisContent();
    }

    // Onglet FSK
    else if (x >= 235 && x < 410) {

        rawSelected = false;

        drawTabs();
        drawAnalysisContent();
    }
}

// ==========================================================
// Affichage initial
// ==========================================================

void drawAnalyzer() {

    drawScreenFrame(
        "Signal Analysis",
        "Analysis of the last captured signal"
    );

    drawTabs();
    drawAnalysisContent();
}
