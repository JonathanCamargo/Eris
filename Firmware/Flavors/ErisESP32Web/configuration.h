#ifndef CONFIGURATION_H
#define CONFIGURATION_H

#include <Arduino.h>
#include <eris_board.h>   // board detection + PIN_LED / ERIS_ADC / ERIS_SERIAL_BAUD

#define FIRMWARE_VERSION "v3.0"

#if !defined(ESP32) && !defined(ARDUINO_ARCH_ESP32)
#error "ErisESP32Web targets the ESP32 family. Select an ESP32 board, or use another flavor."
#endif

////////////////////////////////////////////////
/// WIFI
/// Two ways to connect:
///
///  1. Join your network (station mode): copy wifi_secrets.example.h to
///     wifi_secrets.h next to this file and fill in the SSID and password.
///     wifi_secrets.h is git-ignored, so credentials never reach the repo.
///     The board prints its address on USB Serial once it is connected, and
///     answers at http://<ERIS_WIFI_HOSTNAME>.local/ as well.
///
///  2. No wifi_secrets.h: the board creates its own network (access point).
///     Join it from a phone or laptop and open http://192.168.4.1/.
///     Works anywhere, no router needed.
///
///  3. Setup mode (#define ERIS_WIFI_SETUP in wifi_secrets.h or here): no
///     credentials in the source at all. The board joins the network saved by
///     its own setup page; with none saved it opens the access point below and
///     serves http://192.168.4.1/setup to pick one from a phone.
///
/// Optional, also from wifi_secrets.h:
///   ERIS_WIFI_TOKEN "..."  every network client must present this token
///   ERIS_OTA_PASS   "..."  firmware updates over WiFi (Arduino IDE network port)
#if __has_include("wifi_secrets.h")
  #include "wifi_secrets.h"
#endif

#ifndef ERIS_WIFI_HOSTNAME
#define ERIS_WIFI_HOSTNAME "eris"
#endif
#ifndef ERIS_AP_SSID
#define ERIS_AP_SSID "Eris-Web"
#endif
#ifndef ERIS_AP_PASS
#define ERIS_AP_PASS "erisdemo"       // >= 8 characters, or NULL for an open network
#endif

////////////////////////////////////////////////
/// LED
ERIS_PIN_ASSERT_OUTPUT(PIN_LED);

////////////////////////////////////////////////
/// ANALOG INPUTS
/// ERIS_ADC(n) maps onto ADC1, the only ADC that keeps working while WiFi is
/// on (ADC2 reads garbage then -- see eris_board.h).
#define ADC_NUMCHANNELS 4
#define ADC_FREQUENCY_HZ 100
#define PIN_ADC_0 ERIS_ADC(0)
#define PIN_ADC_1 ERIS_ADC(1)
#define PIN_ADC_2 ERIS_ADC(2)
#define PIN_ADC_3 ERIS_ADC(3)
ERIS_PIN_ASSERT_ADC1(PIN_ADC_0);
ERIS_PIN_ASSERT_ADC1(PIN_ADC_1);
ERIS_PIN_ASSERT_ADC1(PIN_ADC_2);
ERIS_PIN_ASSERT_ADC1(PIN_ADC_3);

/////////// MEMORY CONFIGURATION
#define TXBUFFERSIZE 16       // max samples per feature per packet
#define STRBUFFERSIZE 64

/////////////////////////////////////////////////////
/// CORE AFFINITY
/// Eris threads (the WiFi transport's included) are pinned to core 1; the
/// WiFi/lwIP stack itself runs on core 0. See ErisESP32/README.md.
//#define ERIS_ESP32_CORE 0

// DEBUGGING FLAGS
#define DEBUG false

#define FIRMWARE_INFO TOSTRING(FIRMWARE_VERSION) "ErisESP32Web by ossip"

#endif
