// Site configuration for the ESP32 bridge. Copy this file to
// include/bridge_secrets.h (gitignored) and fill in the real values.
// Never commit bridge_secrets.h.
#pragma once

// Wi-Fi network the bridge joins.
#define BRIDGE_WIFI_SSID "your-network"
#define BRIDGE_WIFI_PASSWORD "your-password"

// The ground station laptop. Telemetry is sent here, and it is the ONLY
// address whose UDP packets are forwarded to the Teensy (allow-list).
// Comma-separated octets. Can also be overridden with a build flag, e.g.
//   build_flags = ... '-DBRIDGE_GROUND_IP=192,168,1,100'
#ifndef BRIDGE_GROUND_IP
#define BRIDGE_GROUND_IP 192, 168, 1, 100
#endif
