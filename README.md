# LoRa APRS for LILYGO T-Deck Plus

An Arduino IDE sketch with seven display pages, including a local grid map, keyboard and trackball controls, LoRa APRS messaging, station distance and bearing, and GPS/station information.

## Features

- **Stations:** Received callsigns, distance in km, and bearing in degrees (north = 0°, east = 90°). Positions are decoded from uncompressed APRS coordinates. The most recently heard station appears at the top, followed by older stations.
- **Station details:** Click a station row in the browser. On the T-Deck, select a station with trackball up/down and press the trackball. The beacon and status text are shown; click again or press Backspace to return to the list. Text comes from the most recently received position or status packet and is not archived on the SD card.
- **Grid map (page 2):** Station positions appear on a local north-up grid. With a GPS fix, the map marks and centers on your position; without a fix, it centers on the received stations. The scale bar adjusts to the positions shown.
- **Messages (page 3):** Received and sent messages, free entry of recipient callsign and message text, message IDs, and automatic ACK replies. The newest message appears first.
- A 500 ms, 1750 Hz beep plays through the I2S speaker when a new message addressed to your callsign is received.
- The message tone can be enabled or disabled in the device settings and on the website; the choice is saved.
- Message IDs such as `{1` remain in transmitted packets for APRS acknowledgements, but are hidden in the local message list and readable receive output.
- **Settings:** Callsign, APRS symbol, comment, and status; settings persist across restarts.
- **Language:** The first setting on page 4, **Options**, selects **Deutsch** or **English**. The choice is saved in non-volatile Preferences and restored after a restart. The display, website, and serial-console status messages use the selected language. Raw NMEA sentences and APRS packets retain their original format. Terms that are intentionally English, such as **Drivemode**, remain English in both languages. In English, the battery indicator at the top of the display is labeled **Accu**.
- **Position source (page 4):** Choose GPS or Manual and enter latitude/longitude in decimal degrees. Manual mode pauses GPS UART input; both coordinates must be valid before positions can be sent. Beacons, distances, the grid map, and APRS-IS then use the fixed manual position. Without GPS data, no speed, altitude, or GPS timestamp is added.
- **Battery:** Charge level and voltage are shown using the battery ADC on GPIO4. The displayed charge is an estimate derived from cell voltage. On page 4, **Battery in status** enables or disables including the battery level in the APRS status. **Status interval** sets how many position beacons are sent between status packets (1–100, default 10). Both options are available on the website where applicable.
- **Battery-saving clock:** CPU frequency drops to 80 MHz below 25% battery. It returns to 160 MHz only above 30%.
- **SmartBeaconing:** Position beacons are sent based on speed and course changes. SmartBeaconing is enabled by default and can be turned off on page 4. When disabled, the existing fixed interval of three minutes applies.
- **Position precision (page 5):** Speed and altitude can be included in position beacons independently. Position precision has five APRS ambiguity levels, from `DD° MM.mm'` to `DD°`; less precise digits are masked in the position field. When current GPS values are available, speed is transmitted as APRS course/speed in knots and altitude as an `/A=` value in feet.
- **Wireless:** The Wireless, SSID, and password fields are near the bottom of page 4. Wireless mode can be Client, AP, Off, or Bluetooth. SSID and password apply to Wi-Fi. Bluetooth starts BLE-KISS as a TNC and turns off Wi-Fi and the web server. The six-digit pairing PIN stored on the device is shown below the Wireless mode.
- **APRS-IS:** Requires Wireless mode **Client**. Page 4 toggles the APRS-IS connection. On page 5 under **APRS-IS:** set the server, passcode, and radius filter (1–100 km), **Send beacon** for your own position/status beacons, and **RX-Gate Yes/No** to forward received LoRa packets. These controls and parameters are also available on the website under **APRS-IS**. RX-Gate is enabled by default; station packets and messages are forwarded with `qAR`. Forwarding your own beacons is disabled by default; LoRa beacons are still sent. Messages and ACKs can use APRS-IS independently. The default server is `rotate.aprs2.net`, port 14580. APRS-IS positions within the radius and messages addressed to your callsign are processed. Without a passcode, receive-only mode is available. APRS-IS login uses unencrypted TCP.
- **Website:** Shows received stations with coordinates, distance, and bearing, plus a dynamic grid map directly below the station list. It also shows received and sent messages and lets you create or reply to messages in the browser. Under **Radio settings → Position**, choose the position source and enter decimal-degree coordinates.
- **Station list:** Up to 50 stations remain visible in memory and on the display. The SD card stores the 50 most recently heard stations, including position and receive time, for the next startup. Timestamps use GPS date and time in UTC; if valid GPS time is unavailable, the timestamp remains unknown. Without your own GPS fix, page 1 shows stored coordinates; with a fix, it shows distance and bearing. On page 1, select a station and press `d` to remove it from the list and SD card. The website also has a delete button.
- **Message archive:** Received APRS messages addressed to your callsign are stored with their receive time on the integrated SD card. After a restart, the sketch loads up to 200 messages and timestamps into the message list. New outgoing messages also receive a GPS timestamp for display but are not archived. If valid GPS time is unavailable, no timestamp is set; older archive entries are retained and displayed without a time.
- **Drivemode (page 7, T-Deck display only):** Live speed in km/h, GPS course in degrees with a compass rose, and GPS time in UTC. Placeholders appear when current GPS values are unavailable. This page is not shown on the website. Hold `T` for at least one second to toggle the 60-second display timeout on this page. The timeout is enabled again when you leave the page and after every restart; this choice is not saved.
- **SD file format:** Both archives are compact binary files, not CSV or text files. `/aprs_rx.bin` contains fixed 124-byte records (32-bit marker `0x41505259`, 16-byte callsign field, 100-byte text field, and a 32-bit UTC Unix timestamp in seconds; `0` means unknown). `/aprs_stations.bin` contains fixed 41-byte records (32-bit marker `0x41505254`, callsign field, latitude and longitude as `double`, position flag, and UTC timestamp). Previous record versions are migrated at startup; older records receive timestamp `0`. Two hundred messages use about 24.8 KB; 50 stations use about 2.05 KB.
- **Deleting messages:** On page 3, select a message and press `d` on the keyboard. On the website, use **Delete** next to any message. Deletion is also applied to the SD archive.
- **Beacon content:** Position reports include the comment and symbol. The APRS status is sent separately after the configured number of successfully transmitted position beacons.

## Controls

- Trackball **left/right** switches between Stations, Grid Map, Messages, Options, Details, Log, and Drivemode.
- Trackball **up/down** moves the selection. The grid map is on page 2; it fits all station positions to the grid and marks your position when GPS has a fix.
- On page 1, a trackball click opens beacon/status details for the selected station. Click again or press Backspace to return to the list.
- **Clicking** the trackball starts a reply to the selected message on page 3 or edits the selected setting.
- On page 1, **holding the trackball for two seconds** sends a manual position beacon immediately. After successful transmission, **Beacon sent** appears briefly.
- **Page 4 – Options:** Callsign, APRS symbol, comment, status, and **Language** are at the top. The Language setting is the first row; select **Deutsch** or **English** with Enter or a trackball click. The choice is saved and also controls the website language. Next are **Battery in status** and **Status interval**, position source (**GPS / Manual**), latitude and longitude, SmartBeaconing, then Wireless, message tone, APRS-IS, and key-lock settings. Enter coordinates as decimal degrees using a period, for example `52.312429` and `9.652095`. Key lock can be set to Off, 10, 20, 30, or 60 seconds. While locked, the keyboard and trackball are ignored except for the unlock sequence: press `A`, then `L` within five seconds. SmartBeaconing can be turned on or off here with click/Enter.
- **Page 5 – Details:** **SmartBeaconing:** and **APRS Symbol:** contain beacon parameters and symbol shortcuts; **Position precision:** contains speed, altitude, and precision options; **APRS-IS:** contains **Send beacon**, **RX-Gate Yes/No**, server, passcode, and radius. Select numeric values and replace them with the keyboard; Enter saves, Backspace deletes. Click/Enter on a symbol shortcut or position option applies it.
- The **Message tone** setting on the Options page enables or disables the receive beep. The website has the same control above the station list.
- **Battery in status** enables or disables including the battery value in periodic APRS status packets. **Status interval** sets the number of position beacons between status packets.
- Use click/Enter on **Wireless** to cycle through Client → AP → Off → Bluetooth. SSID and password apply to Wi-Fi. An AP requires a password of at least eight characters. In Client mode, the line below the mode shows the IP address; in Bluetooth mode, it shows the BLE PIN and connection status. The T-Deck appears as a BLE-KISS TNC using the CA2RXU BLE-KISS service; enter the displayed PIN when pairing. Wi-Fi and Bluetooth never run at the same time.
- When Wi-Fi is active, open the displayed IP address in a browser. In AP mode, the default address is `http://192.168.4.1/`; in Client mode, use the IP shown in the menu. The website refreshes stations and messages automatically and provides a new-message form and reply buttons for received messages.
- The symbol shortcuts **Phone /$**, **Car />**, **Van /v**, **Truck /k**, **Human /[**, **Tractor /F**, and **Ship /s** are on page 5. The **Symbol** field on page 4 still accepts a custom character from the primary APRS symbol table.
- Keyboard: type characters, press **Enter** to confirm or move to the next field, and **Backspace** to delete.
- The keyboard backlight turns on when a key is pressed and switches off after five seconds without further input.
- The display backlight switches off after 60 seconds without input. Trackball or keyboard input and received LoRa packets turn it on again.
- On the Messages page, press `m` to create a new message. Enter the recipient callsign, press Enter, type the message, then press Enter to send.
- To reply on page 3, select a message with the trackball and press it (or press `r` on the keyboard). The callsign is filled in; type the reply and press Enter to send. Pressing `Enter` or `m` starts a message to a new callsign.
- The USB serial monitor provides status output and commands: `gps` shows GNSS status and parser counters, `gpsraw` toggles live NMEA output, `b` sends a beacon, and `m CALLSIGN-SSID message` sends a message. `p` and `roh` remain short aliases; `?` displays help.

## Arduino IDE

1. Install the Espressif ESP32 board package.
2. Required libraries: **RadioLib 8.x**, **TinyGPSPlus**, and **TFT_eSPI**. `Wire`, `Preferences`, and BLE are included with the ESP32 board package. The sketch uses the legacy BLE API on ESP32 Core 3.x and the new `BLE.h` API on Core 4.x.
3. Copy `LoRaAPRS_TDeckPlus.ino`, `tft_setup.h`, and `web_page.h` into the same sketch folder, then open the `.ino` file. The setup header provides the T-Deck display parameters and corrects the SPI register host for ESP32-S3/Core 3.x; you do not need to modify the installed library.
4. Check `LORA_MHZ`, `LORA_BW_KHZ`, `LORA_SF`, `LORA_CR`, `LORA_SYNC_WORD`, and `LORA_TX_DBM` for your peers and local radio regulations. The default frequency of 433.775 MHz is not a general authorization to transmit.
5. Select **ESP32S3 Dev Module**. Under **Tools**, set **Flash Size: 16MB (128Mb)**, **PSRAM: OPI PSRAM**, and **Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)**. Also recommended: **USB CDC On Boot: Enabled** and **USB Mode: Hardware CDC and JTAG**. The sketch sets the CPU to 160 MHz at startup.
6. Upload the sketch. If upload fails, hold the trackball center while connecting USB, upload, then press Reset.

Change callsign, symbol, comment, and status in the device settings. The default callsign is `N0CALL-7`.

SmartBeaconing defaults: Slow rate 10 min, Fast rate 60 s, Low/High speed 5/60 km/h, Turn angle 25°, Turn slope 255 (degrees·km/h), and Turn time 30 s. There is no additional fixed 30-second minimum pause; speed-based intervals follow the classic curve `Fast rate × High speed ÷ current speed`, bounded by Slow/Fast rate. Course-change beacons use the configurable Turn Time value. The course-change threshold is `Turn angle + Turn slope ÷ speed`, capped at 120°. Beaconing requires a valid position source: a current GPS fix or valid manual coordinates.

The symbol shortcuts use the primary APRS symbol table. Each symbol is transmitted using the `/` table code and its symbol character; see [APRS Symbols New](https://www.aprs.org/symbols/symbols-new.txt).

## Protocol note

The sketch sends TNC2 APRS text with the RadioLib header for APRS-over-LoRa (`3C FF 01`). It is not compatible with conventional AX.25/AFSK on 144.800 MHz. LoRa frequency and modem parameters must match the APRS-over-LoRa peers in use.

Hardware pin assignments follow the [LILYGO T-Deck Plus documentation](https://wiki.lilygo.cc/products/t-deck-series/t-deck-plus/): ST7789 display via TFT_eSPI (Setup 210 in `User_Setup_Select.h`); keyboard at I²C address `0x55` on GPIO18/8 with interrupt GPIO46; trackball on GPIO3/2/15/1 plus click on GPIO0; GPS UART1 with ESP32 RX GPIO44 and TX GPIO43; I²S speaker on GPIO7 (BCK), GPIO5 (WS), and GPIO6 (DOUT).

## General notes

This code was created with the ChatGPT Codex application from my specifications. It may contain errors; use it at your own risk.
