# LoRa APRS für LILYGO T-Deck Plus

Arduino-IDE-Sketch mit fünf Displayseiten, darunter eine lokale Rasterkarte, Tastatur-/Trackballbedienung, LoRa-APRS-Nachrichten, Stationsentfernung und Richtung sowie GPS-/Stationsmeldungen.

## Funktionen

- **Stationen:** empfangene Rufzeichen, Entfernung in km und Peilung in Grad (Nord = 0°, Ost = 90°); Positionen werden aus unkomprimierten APRS-Koordinaten gelesen. Die zuletzt gehörte Station steht oben, ältere folgen darunter.
- **Stationsdetails:** Im Browser eine Stationszeile anklicken. Auf dem T-Deck die Station mit Trackball hoch/runter auswählen und den Trackball drücken. Angezeigt werden Bakentext und Statustext; ein weiterer Klick oder Backspace kehrt zur Liste zurück. Die Texte stammen aus dem zuletzt empfangenen Positions- bzw. Statuspaket und werden nicht auf SD archiviert.
- **Rasterkarte (Seite 2):** Stationspositionen erscheinen auf einem lokalen, nach Norden ausgerichteten Raster. Mit GPS-Fix markiert die Karte den eigenen Standort und zentriert darauf; ohne Fix zentriert sie die empfangenen Stationen. Der Maßstabsbalken passt sich an die sichtbaren Positionen an.
- **Nachrichten (Seite 3):** Empfangene und gesendete Nachrichten, freies Zielrufzeichen und Nachrichtentext, Nachrichten-ID und automatische ACK-Antworten. Die neueste Nachricht steht oben, ältere folgen darunter.
- Bei einer neu empfangenen Nachricht an das eigene Rufzeichen ertönt ein 500-ms-Piep mit 1750 Hz über den I2S-Lautsprecher.
- Der Nachrichtenton lässt sich in den Geräteeinstellungen und auf der Webseite ein- und ausschalten; die Auswahl wird gespeichert.
- Nachrichten-IDs wie `{1` bleiben im Funkpaket für APRS-ACKs erhalten, werden aber in der lokalen Nachrichtenliste und der lesbaren Empfangsanzeige ausgeblendet.
- **Einstellungen:** Rufzeichen, APRS-Symbol, Kommentar und Status; Einstellungen bleiben nach dem Neustart gespeichert.
- **Positionsquelle (Seite 4):** Zwischen GPS und Manuell wechseln und Latitude/Longitude als Dezimalgrad eingeben. Manuell pausiert den GPS-UART-Empfang; beide gültigen Koordinaten sind nötig, bevor Positionen gesendet werden. Baken, Entfernungen, Rasterkarte und APRS-IS verwenden dann diese feste Position. Ohne GPS-Daten werden keine Geschwindigkeit, Höhe oder GPS-Zeitstempel angefügt.
- **Akku:** Ladezustand und Spannung werden anhand des Akku-ADC an GPIO4 angezeigt. Die Anzeige ist eine aus der Zellspannung abgeleitete Schätzung. Auf Seite 4 lässt sich **Akku im Status** schalten; bei eingeschalteter Option wird die Akkuangabe zusammen mit dem benutzerdefinierten APRS-Status nach jeweils zehn Positionsbaken gesendet. Der Schalter ist auch auf der Webseite verfügbar.
- **Akkuspar-Takt:** Der CPU-Takt sinkt bei weniger als 25 % Akku auf 80 MHz. Erst oberhalb von 30 % wechselt er zurück auf 160 MHz.
- **SmartBeaconing:** Positionsbeacons werden abhängig von Geschwindigkeit und Kursänderung gesendet; SmartBeaconing ist standardmäßig aktiv und kann auf Seite 4 abgeschaltet werden. Im ausgeschalteten Zustand gilt das bisherige Festintervall von drei Minuten.
- **Positionsgenauigkeit (Seite 5):** Geschwindigkeit und Höhe lassen sich separat in Positionsbaken ein- oder ausschalten. Die Genauigkeit durchläuft fünf APRS-Mehrdeutigkeitsstufen von `DD° MM.mm'` bis `DD°`; dabei werden weniger genaue Stellen im Positionsfeld maskiert. Geschwindigkeit wird als APRS-Kurs/Geschwindigkeit in Knoten und Höhe als `/A=`-Angabe in Fuß übertragen, sofern aktuelle GPS-Werte vorliegen.
- **Wireless:** Die drei Wireless-Felder liegen am Ende von Seite 4. Der Modus wechselt zwischen Client, AP, Aus und Bluetooth. SSID und Passwort gelten für WLAN. Im Bluetooth-Modus startet BLE-KISS als TNC und WLAN/Webserver werden abgeschaltet. Der sechsstellige, im Gerät gespeicherte Kopplungs-PIN steht direkt unter dem Wireless-Modus.
- **APRS-IS:** Benötigt den Wireless-Modus **Client**. Seite 4 schaltet die APRS-IS-Verbindung ein oder aus. Auf Seite 5 unter **APRS-IS:** Server, Passcode und Radiusfilter (1–100 km) einstellen, **Bake auch senden** für eigene Positions-/Statusbaken und **RX-Gate Ja/Nein** für die Weiterleitung empfangener LoRa-Pakete. Diese Schalter und Parameter sind auch auf der Webseite unter **APRS-IS** verfügbar. RX-Gate ist standardmäßig eingeschaltet; Stationspakete und Nachrichten werden mit `qAR` weitergereicht. Die eigene Bake-Option ist standardmäßig aus; LoRa-Baken werden weiterhin gesendet. Nachrichten und ACKs können unabhängig davon über APRS-IS laufen. Standardserver ist `rotate.aprs2.net`, Port 14580; APRS-IS-Positionen im Radius sowie Nachrichten an das eigene Rufzeichen werden verarbeitet. Ohne Passcode ist nur Empfang möglich. Der APRS-IS-Login erfolgt über unverschlüsseltes TCP.
- **Webseite:** Empfangene Stationen mit Koordinaten, Entfernung und Peilung sowie eine dynamische Rasterkarte direkt unter der Stationsliste; empfangene und gesendete Nachrichten; neue Nachrichten und Antworten lassen sich im Browser senden. Unter **Funknetzeinstellungen → Position** lassen sich Modus und Dezimalgrad-Koordinaten einstellen.
- **Stationsliste:** Im Arbeitsspeicher und auf dem Display bleiben bis zu 50 Stationen sichtbar. Die SD-Karte hält die 50 zuletzt gehörten Stationen samt Position und Empfangszeit für den nächsten Start vor. Der Zeitpunkt wird aus GPS-Datum und GPS-Uhrzeit als UTC gespeichert; ohne gültige GPS-Zeit bleibt er unbekannt. Ohne eigenen GPS-Fix zeigt Seite 1 die gespeicherten Koordinaten; mit GPS-Fix zeigt sie Entfernung und Richtung. Auf Seite 1 die Station auswählen und `d` drücken, um sie aus Liste und SD-Speicher zu löschen; auf der Webseite gibt es ebenfalls eine Löschtaste.
- **Nachrichtenarchiv:** An das eigene Rufzeichen adressierte, empfangene APRS-Nachrichten werden mit Empfangszeit auf der integrierten SD-Karte gespeichert. Nach einem Neustart lädt der Sketch bis zu 200 Nachrichten samt Zeit in die Nachrichtenliste. Auch neue ausgehende Nachrichten erhalten zur Anzeige einen GPS-Zeitstempel, werden aber nicht dauerhaft archiviert. Ohne gültige GPS-Zeit wird kein Zeitstempel gesetzt; alte Archiveinträge werden erhalten und erscheinen ohne Zeit.
- **SD-Dateiformat:** Beide Archive sind kompakte Binärdateien, keine CSV- oder Textdateien. `/aprs_rx.bin` enthält je Nachricht einen festen 124-Byte-Datensatz (32-Bit-Kennung `0x41505259`, Rufzeichenfeld mit 16 Byte, Textfeld mit 100 Byte, Unix-Zeitstempel in UTC als 32-Bit-Sekundenzahl; `0` bedeutet unbekannt). `/aprs_stations.bin` enthält je Station einen festen 41-Byte-Datensatz (32-Bit-Kennung `0x41505254`, Rufzeichenfeld, Breiten- und Längengrad als `double`, Positionskennzeichen und UTC-Zeitstempel). Vorherige Datensatzversionen werden beim Start übernommen; historische Datensätze erhalten den Wert `0`. 200 Nachrichten belegen rund 24,8 KB, 50 Stationen rund 2,05 KB.
- **Nachrichten löschen:** Auf Seite 3 eine Nachricht auswählen und `d` auf der Tastatur drücken. In der Webseite kann jede Nachricht über **Löschen** entfernt werden. Das Löschen wird auch im SD-Archiv übernommen.
- **Beacon-Inhalt:** Positionsmeldung mit Kommentar/Symbol; der APRS-Status wird nach jeweils zehn erfolgreich gesendeten Positionsbeacons einmal separat gesendet.

## Bedienung

- Trackball **links/rechts** wechselt zwischen Stationen, Rasterkarte, Nachrichten, Optionen und Details.
- Trackball **hoch/runter** bewegt die Auswahl. Die Rasterkarte liegt auf Seite 2; sie passt alle Stationspositionen in das Raster ein und markiert den eigenen Standort bei GPS-Fix.
- Auf Seite 1 öffnet ein Trackball-Klick die Bakentext-/Statustextdetails der ausgewählten Station; ein weiterer Klick oder Backspace kehrt zur Liste zurück.
- Trackball **klicken** startet auf Seite 3 das Antworten auf die ausgewählte Nachricht oder bearbeitet ein Einstellungsfeld.
- Auf Seite 1 sendet ein **zwei Sekunden langer Trackball-Druck** sofort eine manuelle Positionsbake. Nach erfolgreicher Übertragung erscheint kurz „Bake gesendet“.
- **Seite 4 – Optionen:** Rufzeichen, eigenes APRS-Symbol, Kommentar und Status; danach **Position: GPS / Manuell**, **Latitude** und **Longitude**; anschließend SmartBeaconing sowie Wireless-, Ton- und Tastensperrenoptionen. Koordinaten als Dezimalgrad mit Punkt eingeben, zum Beispiel `52.312429` und `9.652095`. Die Tastensperre kann auf Off, 10, 20, 30 oder 60 Sekunden gestellt werden. Bei aktiver Sperre blockiert sie Tastatur und Trackball; zum Entsperren `A`, danach innerhalb von fünf Sekunden `L` drücken. SmartBeaconing wird hier mit Klick/Enter ein- oder ausgeschaltet.
- **Seite 5 – Details:** Die Abschnitte **SmartBeaconing:** und **APRS Symbol:** enthalten die Beacon-Parameter und Symbolkürzel; **Positionsgenauigkeit:** bietet die Tempo-, Höhen- und Genauigkeitsoptionen; **APRS-IS:** enthält **Bake auch senden**, **RX-Gate Ja/Nein**, Server, Passcode und Radius. Zahlenwerte werden ausgewählt und per Tastatur ersetzt; Enter speichert, Backspace löscht. Klick/Enter auf einem Symbolkürzel oder einer Positionsoption übernimmt sie.
- Der Eintrag **Nachrichtenton** am Ende der Einstellungsseite schaltet den Empfangston um. Auf der Webseite gibt es denselben Schalter oberhalb der Stationenliste.
- **Akku im Status** am Ende der Einstellungsseite schaltet den Akkuwert im periodischen APRS-Status ein oder aus.
- **Wireless** mit Klick/Enter durch Client → AP → Aus → Bluetooth schalten. SSID und Passwort gelten für WLAN. Ein AP benötigt ein Passwort mit mindestens acht Zeichen. Im Clientmodus zeigt die Zeile unter dem Modus die IP; im Bluetooth-Modus stehen dort BLE-PIN und Verbindungsstatus. Das T-Deck wird als BLE-KISS-TNC mit dem CA2RXU-BLE-KISS-Dienst sichtbar; beim Koppeln den angezeigten PIN eingeben. WLAN und Bluetooth laufen nie gleichzeitig.
- Sobald WLAN aktiv ist, öffne die angezeigte IP im Browser. Im AP-Modus ist die Standardadresse `http://192.168.4.1/`; im Clientmodus verwendest du die im Menü angezeigte IP. Die Webseite aktualisiert Stationen und Nachrichten automatisch und hat ein Feld für neue Nachrichten sowie Antwortknöpfe bei empfangenen Nachrichten.
- Die Symbol-Kürzel **Telefon /$**, **Auto />**, **Van /v**, **LKW /k**, **Mensch /[**, **Trecker /F** und **Schiff /s** liegen auf Seite 5. Das Feld **Symbol** auf Seite 4 erlaubt weiterhin ein eigenes Zeichen aus der primären APRS-Tabelle.
- Tastatur: Zeichen eingeben, **Enter** zum Bestätigen/Weiterschalten, **Backspace** zum Löschen.
- Die Tastaturbeleuchtung schaltet sich bei einer Taste ein und nach fünf Sekunden ohne weitere Eingabe wieder aus.
- Die Displaybeleuchtung geht nach 60 Sekunden ohne Eingabe aus. Trackball- oder Tastatureingaben sowie empfangene LoRa-Pakete schalten sie wieder ein.
- Auf der Nachrichtenseite startet die Taste `m` ebenfalls eine neue Nachricht. Zielrufzeichen eingeben, Enter drücken, Text eingeben und mit Enter senden.
- Zum Antworten auf Seite 3 die Nachricht mit dem Trackball auswählen und den Trackball drücken (oder `r` auf der Tastatur). Das Rufzeichen wird übernommen; direkt den Antworttext eingeben und mit Enter senden. `Enter` oder `m` startet weiterhin eine Nachricht an ein neues Rufzeichen.
- USB-Seriellmonitor bleibt mit Statusmeldungen und Befehlen verfügbar: `?`, `p`, `b`, `m ZIEL-SSID Nachricht`.

## Arduino IDE

1. Installiere das Espressif-ESP32-Boardpaket.
2. Benötigte Bibliotheken: **RadioLib 8.x**, **TinyGPSPlus** und **TFT_eSPI**. `Wire`, `Preferences` und BLE sind im ESP32-Boardpaket enthalten. Der Sketch verwendet auf ESP32-Core 3.x die bisherige BLE-API und auf Core 4.x die neue `BLE.h`-API.
3. Kopiere `LoRaAPRS_TDeckPlus.ino`, `tft_setup.h` und `web_page.h` gemeinsam in denselben Sketch-Ordner und öffne die `.ino`-Datei. Der Setup-Header enthält die T-Deck-Displayparameter selbst und korrigiert die SPI-Registerportnummer für ESP32-S3/Core 3.x; eine Änderung der installierten Bibliothek ist nicht nötig.
4. Prüfe `LORA_MHZ`, `LORA_BW_KHZ`, `LORA_SF`, `LORA_CR`, `LORA_SYNC_WORD` und `LORA_TX_DBM` für deine Gegenstellen und die örtlichen Funkregeln. Der Standardwert 433.775 MHz ist keine allgemeine Frequenzfreigabe.
5. Wähle **ESP32S3 Dev Module**. Stelle unter **Werkzeuge** ein: **Flash Size: 16MB (128Mb)**, **PSRAM: OPI PSRAM** und **Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)**. Zusätzlich empfohlen: **USB CDC On Boot: Enabled** und **USB Mode: Hardware CDC and JTAG**. Der Sketch setzt die CPU beim Start auf 160 MHz.
6. Lade den Sketch hoch. Bei Upload-Problemen Trackball-Mitte gedrückt halten und USB verbinden, dann hochladen und Reset drücken.

Rufzeichen, Symbol, Kommentar und Status änderst du über die Einstellungsseite am Gerät. Der Startwert des Rufzeichens ist `DK8HC-11`.

SmartBeaconing-Standardwerte: Slow rate 10 min, Fast rate 60 s, Low/High speed 5/60 km/h, Turn angle 25°, Turn slope 255 (Grad·km/h) und Turn time 30 s. Es gibt keine zusätzliche feste 30-Sekunden-Mindestpause; Geschwindigkeitsintervalle folgen der klassischen Kurve `Fast rate × High speed ÷ aktuelle Geschwindigkeit`, begrenzt durch Slow/Fast rate. Kursänderungsbaken beachten den einstellbaren Turn-Time-Wert. Die Kursänderungsschwelle ist `Turn angle + Turn slope ÷ Geschwindigkeit` und wird auf 120° begrenzt. Beaconing benötigt eine gültige Positionsquelle: aktuellen GPS-Fix oder gültige manuelle Koordinaten.

Die Symbol-Kürzel entsprechen der primären APRS-Symboltabelle. Sie sendet jeweils den Tabellencode `/` zusammen mit dem Symbolzeichen; die Referenz ist [APRS Symbols New](https://www.aprs.org/symbols/symbols-new.txt).

## Protokollhinweis

Der Sketch sendet TNC2-APRS-Text mit dem RadioLib-Header für APRS-over-LoRa (`3C FF 01`). Er ist nicht mit klassischem AX.25/AFSK auf 144.800 MHz kompatibel. LoRa-Frequenz und Modemparameter müssen zu den verwendeten APRS-over-LoRa-Gegenstellen passen.

Die Hardware-Pins folgen der [LILYGO T-Deck Plus-Dokumentation](https://wiki.lilygo.cc/products/t-deck-series/t-deck-plus/): Display ST7789 über TFT_eSPI (Setup 210 in `User_Setup_Select.h`); Tastatur I²C-Adresse `0x55` an GPIO18/8 mit Interrupt GPIO46; Trackball GPIO3/2/15/1 plus Klick GPIO0; GPS UART1 mit ESP32-RX GPIO44 und TX GPIO43; I²S-Lautsprecher GPIO7 (BCK), GPIO5 (WS) und GPIO6 (DOUT).

## Allgemeiner Hinweise

Der Code wurde mit der Codex Anwendung von ChatGPT nach meinen Vorgaben erstellt, er kann Fehler enthalten, Nutzung auf eigene Gefahr
