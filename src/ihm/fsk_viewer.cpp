#include <M5Unified.h>
#include "ihm.h"
#include "radio_interface.h"
#include <cstdio>

// ==========================================================
// Configuration
// ==========================================================

static constexpr size_t MAX_BYTES = 64;
static constexpr size_t BYTES_PER_PAGE = 16;
static constexpr size_t BYTES_PER_ROW = 4;

static constexpr uint16_t COLOR_ERROR = 0xF800;

// ==========================================================
// Stockage de la derniere capture
// ==========================================================

static uint8_t packetData[MAX_BYTES];

static size_t packetLength = 0;
static size_t originalLength = 0;

static float packetRSSI = 0;
static uint8_t packetLQI = 0;
static bool packetCRC = false;

static uint32_t packetId = 0;
static int64_t packetTimestamp = 0;

// Etat de l'IHM
static bool capturing = false;
static bool hasPacket = false;

static size_t currentPage = 0;
static const char* status = "Ready";

// ==========================================================
// Reception des donnees depuis main.cpp
// ==========================================================

bool setFskCapture(
    const uint8_t* data,
    size_t count,
    size_t originalCount,
    float rssi,
    uint8_t lqi,
    bool crcOK,
    uint32_t id,
    int64_t timestampUs
) {

    if (count > MAX_BYTES ||
        originalCount < count ||
        (count > 0 && data == nullptr)) {

        return false;
    }

    for (size_t i = 0; i < count; i++) {
        packetData[i] = data[i];
    }

    packetLength = count;
    originalLength = originalCount;

    packetRSSI = rssi;
    packetLQI = lqi;
    packetCRC = crcOK;

    packetId = id;
    packetTimestamp = timestampUs;

    currentPage = 0;
    hasPacket = true;

    return true;
}

// ==========================================================
// Conversion et pagination
// ==========================================================

static void byteToBinary(uint8_t value, char* result) {

    for (int i = 0; i < 8; i++) {
        result[i] =
            ((value >> (7 - i)) & 1) ? '1' : '0';
    }

    result[8] = '\0';
}

static size_t getPageCount() {

    if (packetLength == 0) return 1;

    return (packetLength + BYTES_PER_PAGE - 1)
           / BYTES_PER_PAGE;
}

// ==========================================================
// Boutons
// ==========================================================

struct FskButton {
    int x;
    int w;
    const char* text;

    bool contains(int tx, int ty) const {

        return tx >= x && tx < x + w &&
               ty >= 195 && ty < 255;
    }
};

static const FskButton buttons[] = {
    {40,  175, "START"},
    {235, 175, "STOP"},
    {440, 150, "PREV"},
    {610, 150, "NEXT"}
};

// ==========================================================
// Affichage des commandes
// ==========================================================

static void drawControls() {

    auto& d = M5.Display;

    for (size_t i = 0; i < 4; i++) {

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

// ==========================================================
// Affichage du paquet et des informations
// ==========================================================

static void drawPacket() {

    auto& d = M5.Display;

    // Effacement de la zone dynamique
    d.fillRect(
        0, 265,
        d.width(), d.height() - 265,
        COLOR_BG
    );

    // Zone des informations
    d.fillRoundRect(
        40, 275,
        d.width() - 80, 105,
        10, COLOR_CARD
    );

    d.setTextSize(2);
    d.setTextColor(COLOR_MUTED);

    d.drawString(
        "433.920 MHz - 4800 bit/s",
        60, 290
    );

    char buffer[160];

    if (hasPacket) {

        // RSSI, LQI et longueur
        d.setTextColor(COLOR_ACCENT);

        snprintf(
            buffer, sizeof(buffer),
            "RSSI: %.1f dBm    LQI: %u    Length: %u bytes",
            packetRSSI,
            (unsigned)packetLQI,
            (unsigned)packetLength
        );

        d.drawString(buffer, 60, 320);

        // CRC
        d.setTextColor(
            packetCRC ? COLOR_ACCENT : COLOR_ERROR
        );

        d.drawString(
            packetCRC ? "CRC: OK" : "CRC: KO",
            60, 350
        );

        // Indication de troncature
        if (originalLength > packetLength) {

            d.setTextColor(COLOR_ERROR);

            snprintf(
                buffer, sizeof(buffer),
                "TRUNCATED: %u bytes announced",
                (unsigned)originalLength
            );

            d.drawString(buffer, 240, 350);
        }

        // Identifiant du paquet
        d.setTextColor(COLOR_MUTED);

        snprintf(
            buffer, sizeof(buffer),
            "Packet #%lu",
            (unsigned long)packetId
        );

        d.drawString(buffer, 950, 290);
    }

    // ======================================================
    // Zone des donnees
    // ======================================================

    d.fillRoundRect(
        40, 390,
        d.width() - 80, 260,
        10, COLOR_CARD
    );

    if (hasPacket) {

        // En-tetes du tableau
        d.setTextColor(COLOR_MUTED);

        d.drawString("Offset", 60, 405);
        d.drawString("Hexadecimal", 230, 405);
        d.drawString("Binary", 520, 405);

        size_t firstByte =
            currentPage * BYTES_PER_PAGE;

        // Quatre lignes de quatre octets
        for (size_t row = 0; row < 4; row++) {

            size_t rowStart =
                firstByte + row * BYTES_PER_ROW;

            if (rowStart >= packetLength) break;

            int y = 450 + row * 48;

            // Offset
            d.setTextColor(COLOR_MUTED);

            snprintf(
                buffer, sizeof(buffer),
                "%04X", (unsigned)rowStart
            );

            d.drawString(buffer, 60, y);

            for (size_t col = 0;
                 col < BYTES_PER_ROW;
                 col++) {

                size_t index = rowStart + col;

                if (index >= packetLength) break;

                uint8_t value = packetData[index];

                // Representation hexadecimale
                char hex[3];

                snprintf(
                    hex, sizeof(hex),
                    "%02X", (unsigned)value
                );

                d.setTextColor(COLOR_ACCENT);

                d.drawString(
                    hex, 230 + col * 50, y
                );

                // Representation binaire
                char binary[9];

                byteToBinary(value, binary);

                d.setTextColor(COLOR_TEXT);

                d.drawString(
                    binary, 520 + col * 150, y
                );
            }
        }

        if (packetLength == 0) {

            d.setTextColor(COLOR_MUTED);

            d.drawString(
                "Empty packet", 60, 470
            );
        }

    } else {

        d.setTextColor(COLOR_MUTED);

        d.drawString(
            "Waiting for packet...",
            60, 470
        );
    }

    // ======================================================
    // Barre d'etat
    // ======================================================

    d.setTextColor(COLOR_ACCENT);
    d.drawString(status, 40, 675);

    if (hasPacket) {

        d.setTextColor(COLOR_MUTED);

        snprintf(
            buffer, sizeof(buffer),
            "Page %u / %u",
            (unsigned)(currentPage + 1),
            (unsigned)getPageCount()
        );

        d.drawString(buffer, 1030, 675);
    }
}

// ==========================================================
// Demarrage de la reception
// ==========================================================

static void startCapture() {

    if (capturing) return;

    if (!radioFskStart()) {

        status = "Radio error";
        drawPacket();

        return;
    }

    // Conserver le dernier paquet tant que le suivant n'est pas recu.
    capturing = true;

    status = "Waiting for signal";

    drawPacket();
}

// ==========================================================
// Arret de la reception
// ==========================================================

void stopFskViewer() {

    if (!capturing) return;

    radioFskStop();

    capturing = false;
    status = "Stopped";

    drawPacket();
}

// ==========================================================
// Mise a jour cyclique
// ==========================================================

void updateFskViewer() {

    if (!capturing) return;

    switch (radioFskPoll()) {

        case FskRxState::WAITING:
            break;

        case FskRxState::COMPLETE:

            capturing = false;
            status = "Packet received";

            drawPacket();
            break;

        case FskRxState::ERROR:

            capturing = false;
            status = "Reception error";

            drawPacket();
            break;

        case FskRxState::IDLE:

            capturing = false;
            status = "Stopped";

            drawPacket();
            break;
    }
}

// ==========================================================
// Gestion des commandes tactiles
// ==========================================================

void handleFskViewerTouch(int x, int y) {

    for (size_t i = 0; i < 4; i++) {

        if (!buttons[i].contains(x, y)) {
            continue;
        }

        switch (i) {

            // START
            case 0:

                startCapture();
                break;

            // STOP
            case 1:

                stopFskViewer();
                break;

            // PREV
            case 2:

                if (hasPacket && currentPage > 0) {

                    currentPage--;
                    drawPacket();
                }

                break;

            // NEXT
            case 3:

                if (hasPacket &&
                    currentPage + 1 < getPageCount()) {

                    currentPage++;
                    drawPacket();
                }

                break;
        }

        return;
    }
}

// ==========================================================
// Affichage initial de l'ecran
// ==========================================================

void drawFskViewer() {

    drawScreenFrame(
        "Read FSK",
        radioIsSimulated() ?
            "FSK packet reception - DEMO MODE" :
            "FSK packet reception - CC1101"
    );

    drawControls();
    drawPacket();
}

bool getFskCapture(FskCaptureView& capture) {

    if (!hasPacket) {
        return false;
    }

    capture.data = packetData;
    capture.count = packetLength;
    capture.originalLength = originalLength;

    capture.rssi = packetRSSI;
    capture.lqi = packetLQI;
    capture.crcOK = packetCRC;

    capture.id = packetId;
    capture.timestampUs = packetTimestamp;

    capture.simulated = radioIsSimulated();

    return true;
}
