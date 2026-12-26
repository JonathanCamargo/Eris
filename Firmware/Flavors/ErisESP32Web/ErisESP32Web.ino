// ErisESP32Web: Eris over WiFi, with a live web page served by the board.
//
// Open the page from any phone or laptop on the same network:
//   http://<board-ip>/     (printed on USB Serial at boot)
//   http://eris.local/     (station mode, where mDNS resolves)
//   http://192.168.4.1/    (access-point mode, see configuration.h)
//
// The page plots every sample of the selected features, records to CSV, and
// has a command console. The Python driver connects to the same board with
//   Eris(['SINE', 'ADC'], port='<board-ip>', transport='wifi')
// USB Serial keeps working as usual until a network client connects.
//
// The WiFi transport lives in eriscommon (modules/wifi_transport.h); this
// flavor is just sensors + the one-line useWiFi() call. Any ESP32 flavor can
// do the same.

#include "configuration.h"
#include "Eris.h"
#include <modules/heartbeat.h>
#include <modules/sinewave.h>
#include "serialcommands.h"
#include "adc.h"
#include <eris_params.h>

// Literal includes: they are what put the WiFi and mDNS libraries on the
// include path (Arduino library discovery, lessons_learned.md §16). Without
// <WiFi.h> here, the WiFi transport compiles to nothing and useWiFi() only
// prints a warning.
#include <WiFi.h>
#include <ESPmDNS.h>
#if defined(ERIS_OTA_PASS)
#include <ArduinoOTA.h>   // only when OTA is wanted: it costs ~60 KB of flash
#endif
#if defined(ERIS_WIFI_SETUP)
#include <Preferences.h>  // where the setup page saves the network
#endif

const char firmwareInfo[] = FIRMWARE_INFO;

// A parameter of the flavor's own, next to the sine's sine.freq / sine.amp:
// the web page shows it as a checkbox, Python sets it with eris.set('led', 1).
static volatile bool ledOn = false;
static void applyLed() { digitalWrite(PIN_LED, ledOn ? HIGH : LOW); }

void start() {
  Heartbeat::start();
  Error::start();   // Start error notification task (Do not disable)

  SineWave::start();   // registers sine.freq and sine.amp
  ADC::start();
  ErisParams::addBool("led", &ledOn, applyLed);

  SerialCom::start();   // also brings WiFi up (useWiFi/useWiFiAP below)

  // Boot streaming both features as text, so Serial Monitor/Plotter show data
  // over USB with nothing typed. The web page and the Python driver switch to
  // binary (S_MODE BIN) when they connect.
  SerialCom::bootDefaults("SINE ADC", true);
}

void setup() {
  Serial.begin(ERIS_SERIAL_BAUD);
  unsigned long t = millis();
  while (!Serial && (millis() - t) < 2000) {}
  delay(500);

  Serial.println("HELLO, This is Eris");
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

#if defined(ERIS_WIFI_SETUP)
  SerialCom::useWiFiSetup(ERIS_AP_SSID, ERIS_AP_PASS, ERIS_WIFI_HOSTNAME);
#elif defined(ERIS_WIFI_SSID)
  SerialCom::useWiFi(ERIS_WIFI_SSID, ERIS_WIFI_PASS, ERIS_WIFI_HOSTNAME);
#else
  SerialCom::useWiFiAP(ERIS_AP_SSID, ERIS_AP_PASS);
#endif
#if defined(ERIS_WIFI_TOKEN)
  SerialCom::setWiFiToken(ERIS_WIFI_TOKEN);
#endif
#if defined(ERIS_OTA_PASS)
  SerialCom::useOTA(ERIS_OTA_PASS);
#endif

  // Returns immediately on ESP32: the scheduler is already running.
  ERIS_RUN(start);
}

void loop() {
  // Must yield: the Eris threads share this core.
  eris_sleep_ms(10000);
}
