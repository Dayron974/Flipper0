// =====================================================================
//  Flipper0 - analyseur radio 433 MHz (M5Stack Tab5 + CC1101)
//    Partie A (radio)   : src/radio/radio.cpp
//    Partie B (analyse) : src/decoder.cpp
//    Partie C (IHM)     : src/ihm/*.cpp
//  Emetteur de test "victime" : src/victime (environnement PlatformIO "victime")
// =====================================================================

#include <Arduino.h>
#include <M5Unified.h>
#include "ihm.h"
#include "radio_interface.h"

void setup()
{
  Serial.begin(115200);
  delay(2000);                    // laisse le CC1101 demarrer et le temps d'ouvrir le moniteur
  initIHM();                      // M5.begin + ecran d'accueil
  M5.Power.setExtOutput(true);    // alimente les ports d'extension (M-BUS)
  radioInit();                    // SPI vers le CC1101
  radioAideSerie();
}

void loop()
{
  // ---------- Commandes du moniteur serie ----------
  if (Serial.available())
  {
    char c = Serial.read();

    if (c == '\n' || c == '\r') { }
    else if (c == 'h') radioAideSerie();

    // Un ecran utilise la radio : seul x est accepte
    else if (isScannerRunning())
    {
      if (c == 'x') stopScanner();
      else Serial.println("# Radio occupee : ecran Scanner");
    }
    else if (radioRawIsRunning())
    {
      if (c == 'x') radioRawStop();
      else Serial.println("# Radio occupee : ecran RAW");
    }
    else if (radioFskIsRunning())
    {
      if (c == 'x') radioFskStop();
      else Serial.println("# Radio occupee : ecran FSK");
    }

    else radioCommandeSerie(c);
  }

  // ---------- Acquisition radio ----------
  radioService();

  // ---------- Interface graphique ----------
  updateIHM();
}
