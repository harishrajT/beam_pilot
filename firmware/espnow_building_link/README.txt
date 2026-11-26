BeamPilot - building-to-building setup (ESP-NOW)
================================================

beampilot_tx/beampilot_tx.ino   FIXED unit (other building)
  - ESP32-WROOM-32U + small omni or panel antenna (connect antenna BEFORE power-on)
  - Broadcasts an ESP-NOW beacon 20 times per second on Wi-Fi channel 1
  - Power: any 5 V USB supply

beampilot_rx/beampilot_rx.ino   ALIGNING unit (motorised Yagi)
  - ESP32-WROOM-32U, Yagi on the ESP32's U.FL connector, NEMA-17 + driver
  - Factory default = ESP-NOW mode (measures the beacon's RSSI and packet loss)
  - Wi-Fi "BeamPilot" (password 12345678) -> http://192.168.4.1
      dashboard, Settings (allowed range, mode, device password),
      CSV download, wireless firmware update
  - PC dashboard (LaptopB_Dashboard) works with this unit as well

Both: Arduino IDE, board "ESP32 Dev Module", ESP32 board package 3.x.
RX also needs the "Adafruit SSD1306" and "Adafruit GFX" libraries.

Order: power the TX first, then the RX. Point the RX antenna at the 0 deg
direction (or rely on its saved position), set the allowed range in Settings.
No Wi-Fi or router passwords are stored in these files.
