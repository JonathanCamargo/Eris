// Copy this file to wifi_secrets.h (same folder) and fill it in.
// wifi_secrets.h is git-ignored; this example file is not -- keep real
// credentials out of it.
//
// With wifi_secrets.h present the board JOINS this network. Without it, the
// board creates its own network instead (see configuration.h).

#define ERIS_WIFI_SSID "your-network"
#define ERIS_WIFI_PASS "your-password"

// Optional: the name the board answers to, http://<name>.local/
//#define ERIS_WIFI_HOSTNAME "eris"

// Optional: instead of the two lines above, pick the network from a phone
// (the board's own setup page). Remove ERIS_WIFI_SSID/PASS when using this.
//#define ERIS_WIFI_SETUP

// Optional: shared token every network client must present (page asks once;
// Python: Eris(..., token='...')). Keeps casual users of the network out; it
// is sent in plain text, so it is not a substitute for a trusted network.
//#define ERIS_WIFI_TOKEN "change-me"

// Optional: firmware updates over WiFi. The board then shows up as a network
// port in the Arduino IDE (Tools > Port); uploads ask for this password.
//#define ERIS_OTA_PASS "change-me-too"
