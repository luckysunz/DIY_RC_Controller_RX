# DIY RC Controller – Empfänger (RX)

Arduino-Empfänger für eine selbstgebaute 2,4-GHz-Fernsteuerung auf Basis des **nRF24L01**.
Der passende Sender-Code liegt im Repo [DIY_RC_Controller_TX](https://github.com/luckysunz/DIY_RC_Controller_TX).
Die Grundidee stammt aus dem DIY-RC-Projekt von Dejan Nedelkovski ([HowToMechatronics](https://howtomechatronics.com)) und wurde für eigene Fahrzeuge angepasst.

> Hinweise mit **(Annahme)** sind aus dem Code abgeleitet und nicht an der Hardware geprüft.

## Sketches im Überblick

| Sketch | Fahrzeug / Zweck | Ausgänge | Passender Sender | Funkadresse |
|---|---|---|---|---|
| `DIY_RC_Controller_RX_GoKart.ino` | RC-GoKart | Lenkservo + ESC | Black-Controller | `MAR23` |
| `DIY_RC_Controller_RX_Snowplow.ino` | Schneepflug | 4 Servos + 2 ESCs | Black-Controller | `MAR23` |
| `DIY_RC_Controller_RX_4Stepper_FINAL.ino` | Schrittmotor-Steuerung (X/Y/Z) | 3 Schrittmotoren | Green-Controller | `FM14c` |

Sender und Empfänger finden sich nur, wenn **Funkadresse** und **Datenpaket (Struct)** übereinstimmen.

## Hardware

- **Arduino**: ATmega328P-Board, 5 V / 16 MHz. Beim GoKart/Snowplow vermutlich ein Arduino Pro Mini oder Nano auf der Empfängerplatine aus dem HowToMechatronics-Projekt (Kommentar „CH9 on PCB board“) **(Annahme)**.
- **Funkmodul**: nRF24L01 bzw. nRF24L01+PA/LNA, an Hardware-SPI (D11 MOSI, D12 MISO, D13 SCK). Ein 10-µF-Kondensator direkt an VCC/GND des Moduls wird empfohlen, 3,3 V Versorgung.
- **GoKart/Snowplow**: Standard-Servos (50 Hz) und Brushless-/Brushed-ESCs mit Servo-Signal. Der ESC an D10 liefert per BEC die Versorgung **(Annahme, laut Kommentar „ESC CH9 BEC“)**.
- **4Stepper**: Schrittmotortreiber mit STEP/DIR-Eingang (z. B. A4988/DRV8825). Die Pinbelegung X/Y/Z = D2/D3/D4 (STEP) und D5/D6/D7 (DIR) entspricht einem **Arduino CNC-Shield V3 (Annahme)**. Auf dem CNC-Shield liegt Enable an D8, im Code ist ein Enable-Pin (D13) nur auskommentiert. Trotz des Namens werden nur 3 Motoren angesteuert.

## Pinbelegung

### GoKart

| Pin | Funktion | Gesteuert von (Sender) |
|---|---|---|
| D3 / D2 | nRF24 CE / CSN | – |
| D5 | `servo2` – Lenkung (CH2) | Joystick 2 X |
| D6 | `servo3` (CH3) – angeschlossen, Ausgabe im Code auskommentiert | Poti 2 |
| D10 | `esc1` – Fahrmotor (CH9, BEC), Pulsbereich 900–2050 µs | Joystick 1 Y |
| D8 | `esc2` (CH5) – `attach` auskommentiert, derzeit ohne Funktion | Joystick 1 X |

Tasten: **Button 4** = Reset auf Mittelstellung, **Toggle-Switch 2** = Begrenzungsmodus (kleinerer Servo-/Gasbereich).

### Snowplow

| Pin | Funktion | Gesteuert von (Sender) |
|---|---|---|
| D3 / D2 | nRF24 CE / CSN | – |
| D4 | `servo1` (CH1) | Joystick 1 Y |
| D5 | `servo2` (CH2) | Joystick 2 Y |
| D6 | `servo3` (CH3) | Poti 1 |
| D7 | `servo4` – Verbindungsanzeige: 30° = Signal, 0° = kein Signal | – |
| D8 | `esc5` | Joystick 1 X |
| D9 | `esc6` (gleiches Signal wie esc5) | Joystick 1 X |

Tasten: **Button 2** = Reset, **Toggle-Switch 2** = Begrenzungsmodus.

### 4Stepper

| Pin | Funktion |
|---|---|
| D9 / D10 | nRF24 CE / CSN |
| D2 / D5 | Motor X STEP / DIR |
| D3 / D6 | Motor Y STEP / DIR |
| D4 / D7 | Motor Z STEP / DIR |

Bedienung: Joystick X/Y fährt Motor X bzw. Y schrittweise, das Poti gibt die Zielposition für Motor Z vor. Der **Joystick-Button** setzt die Positionen auf 0 und schaltet die Steuerung ein bzw. aus (`CMDActive`). Maximalgeschwindigkeit 30 Schritte/s.

## Funk-Einstellungen

| Parameter | GoKart / Snowplow | 4Stepper |
|---|---|---|
| Adresse | `MAR23` | `FM14c` |
| Datenrate | 250 kbit/s | 250 kbit/s |
| Sendeleistung | `RF24_PA_HIGH` | `RF24_PA_LOW` |
| Kanal | Standard der RF24-Library (76) | Standard (76) |
| Auto-ACK | an | an |

## Datenpaket

Max. 32 Byte (Puffergröße nRF24). Jeder Wert ist ein Byte: Analogwerte 0–255 (Mitte 127), Tasten/Schalter 0 = gedrückt (Pull-up).

**GoKart / Snowplow** (passend zum Black-Controller):

```cpp
struct Data_Package {
  byte j1PotX, j1PotY, j1Button;
  byte j2PotX, j2PotY, j2Button;
  byte poti1, poti2;
  byte tSwitch1, tSwitch2;
  byte button1, button2, button3, button4;
  byte act;   // erst mit PR #2, der Sender schickt es bereits mit (15 Byte)
};
```

**4Stepper** (passend zum Green-Controller):

```cpp
struct Data_Package {
  byte j1PotX, j1PotY, j1Button;
  byte pot1;
  byte tSwitch1;   // wird vom Green-Sender nicht gelesen, bleibt 1
};
```

Bei Änderungen am Struct immer Sender **und** Empfänger gemeinsam anpassen.

## Benötigte Bibliotheken

Über den Bibliotheksverwalter der Arduino IDE installieren:

- **RF24** von TMRh20 – <https://github.com/nRF24/RF24>
- **elapsedMillis** von Paul Stoffregen
- **Servo** (in der Arduino IDE enthalten) – GoKart, Snowplow
- **AccelStepper** von Mike McCauley – 4Stepper
- **SPI** (enthalten)

## Flashen

1. Arduino IDE (oder arduino-cli) installieren und die Bibliotheken oben hinzufügen.
2. Die gewünschte `.ino`-Datei öffnen. Die Arduino IDE verlangt einen gleichnamigen Ordner und bietet an, ihn anzulegen.
3. Board wählen, z. B. *Arduino Nano* (ggf. Prozessor „ATmega328P (Old Bootloader)“) oder *Arduino Pro or Pro Mini, 5 V 16 MHz*.
4. Hochladen. Für den Pro Mini wird ein USB-Seriell-Adapter (FTDI) benötigt.
5. Seriellen Monitor mit **115200 Baud** öffnen. Erwartet wird `RX Listening ...`. Erscheint `radio hardware is not responding!!`, Verkabelung und 3,3-V-Versorgung des nRF24 prüfen.

**Sicherheit:** Beim ersten Test Räder bzw. Propeller abnehmen. Die ESCs werden beim Start mit einer Kalibrierfolge angesteuert, Motoren können dabei kurz anlaufen.

## Failsafe (Verhalten bei Signalverlust)

**Stand `main`:**

- GoKart: kein automatischer Failsafe. Die letzten empfangenen Werte bleiben aktiv, Reset nur per Button 4.
- Snowplow: `servo4` zeigt den Verbindungsverlust an, die übrigen Ausgänge behalten den letzten Wert.
- 4Stepper: kein Failsafe.

**Nach den offenen Pull Requests:**

- GoKart / Snowplow (PR #2): nach **1 s** ohne Paket gehen alle Joystick-Achsen auf Mitte, Servos fahren geglättet zurück. Beim Snowplow zeigt `servo4` die Verbindung weiter an.
- 4Stepper (PR #3): nach **500 ms** ohne Paket gehen X/Y auf Mitte (Motoren stoppen), das Poti bleibt, damit Z nicht wegfährt.

## Offene Pull Requests (Stand 28.11.2026)

Die Sender senden seit den gemergten TX-PRs alle **20 ms** (50 Pakete/s). Die Empfänger auf `main` lesen dagegen nur alle 200 ms. Die folgenden PRs passen die Empfänger an:

| PR | Inhalt |
|---|---|
| [#1](https://github.com/luckysunz/DIY_RC_Controller_RX/pull/1) | GoKart/Snowplow: ESC-Mapping auf den Attach-Bereich abstimmen, Neutral 1500 µs (Annahme: Vor/Rück-ESCs) |
| [#2](https://github.com/luckysunz/DIY_RC_Controller_RX/pull/2) | GoKart/Snowplow: `writeMicroseconds()` statt Grad (ca. 1850 statt 180 Stufen), Totzone ±3, Glättung (`SERVO_SMOOTH`), jedes Paket lesen, Failsafe 1 s |
| [#3](https://github.com/luckysunz/DIY_RC_Controller_RX/pull/3) | 4Stepper: jedes Paket lesen, Failsafe 500 ms, keine blockierenden `delay()`, Button mit Flankenerkennung |

PR #1 und #2 ändern dieselben Dateien, je nach Merge-Reihenfolge entsteht ein Konflikt.

### Feineinstellung nach PR #2

Am Anfang von GoKart und Snowplow:

```cpp
const int DEADBAND = 3;                  // Totzone um Mitte 127
const float SERVO_SMOOTH = 0.30;         // 0.05 = sehr weich, 1.0 = keine Glättung
const unsigned long OUTPUT_MS = 10;      // Ausgabetakt Servos/ESC
const unsigned long FAILSAFE_MS = 1000;  // Signalverlust -> Mittelstellung
```

## Lizenz

Siehe [LICENSE](LICENSE).
