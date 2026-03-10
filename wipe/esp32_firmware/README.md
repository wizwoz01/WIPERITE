# ESP32-WROOM Firmware for WIPERITE

ESP32 Chip model = ESP32-D0WD-V3 Rev 301
This chip has 2 cores
Chip ID: 10232796

## Overview
This firmware runs on the ESP32-WROOM module and bridges the TM4C123 microcontroller
to WiFi using UART AT-style communication.  The TM4C123 sends plain-text commands
over UART1 (115200 8N1) and the ESP32 sends back responses/events.

## Hardware Wiring

```
TM4C123 Pin   Signal        ESP32-WROOM Pin
-----------   ------        ---------------
PB0  (TX)  -> UART1 TX  ->  GPIO3  (RX0 / U0RXD)
PB1  (RX)  <- UART1 RX  <-  GPIO1  (TX0 / U0TXD)
3.3V             VCC          3.3V  (use dedicated LDO, ESP32 can spike 250mA)
GND              GND          GND
GPIO0 pulled HIGH for normal run (LOW = serial download mode)
EN   pulled HIGH via 10k (reset)
```

> No level shifters needed – both sides are 3.3V logic.
> Do NOT power the ESP32 from the TM4C123's 3.3V rail; use a separate 3.3V/500mA LDO.

## Protocol (TM4C -> ESP32)

All commands are terminated with `\n`.

| Command sent by TM4C123        | Meaning                                      |
|--------------------------------|----------------------------------------------|
| `WIFI_CONNECT:<ssid>,<pass>\n` | Join AP                                      |
| `WIFI_STATUS\n`                | Query connection state                       |
| `SERVER_OPEN:<port>\n`         | Open TCP server on given port                |
| `SERVER_CLOSE\n`               | Close server and any client                  |
| `CLIENT_SEND:<len>,<data>\n`   | Send <len> bytes of <data> to connected client |
| `CLIENT_CLOSE\n`               | Close current client connection              |
| `VIDEO_OPEN:<port>\n`          | Open second TCP server for video frames      |
| `VIDEO_CLOSE\n`                | Close video server                           |
| `PING\n`                       | Heartbeat / alive check                      |

## Protocol (ESP32 -> TM4C123)

All responses are terminated with `\r\n`.

| Response                       | Meaning                                      |
|--------------------------------|----------------------------------------------|
| `OK\r\n`                       | Last command succeeded                       |
| `ERR:<msg>\r\n`                | Last command failed                          |
| `WIFI_CONNECTED\r\n`           | Joined AP successfully                       |
| `WIFI_DISCONNECTED:<reason>\r\n`| Dropped / failed                            |
| `IP:<a.b.c.d>\r\n`            | IP address after DHCP                        |
| `GW:<a.b.c.d>\r\n`            | Gateway address after DHCP                   |
| `CLIENT_CONNECTED\r\n`         | A TCP client connected to the command server |
| `CLIENT_DISCONNECTED\r\n`      | TCP client disconnected                      |
| `DATA:<len>,<bytes>\r\n`       | Received <len> bytes from client             |
| `VIDEO_CLIENT_CONNECTED\r\n`   | Video TCP client connected                   |
| `VIDEO_CLIENT_DISCONNECTED\r\n`| Video TCP client disconnected                |
| `VIDEO_DATA:<len>,<bytes>\r\n` | Received video frame data                    |
| `PONG\r\n`                     | Response to PING                             |

## Flashing

### Option A – Arduino IDE (recommended)

1. Install the **esp32** board package by Espressif:
   `https://dl.espressif.com/dl/package_esp32_index.json`
2. Board: **ESP32 Dev Module**
3. Flash frequency: 80 MHz, partition: Default 4MB
4. Open `wiperite_esp32.ino` and click Upload.

### Option B – esptool (pre-built binary)

```sh
esptool.py --chip esp32 --port COM<N> --baud 921600 write_flash \
  0x1000  bootloader.bin \
  0x8000  partitions.bin \
  0xe000  ota_data_initial.bin \
  0x10000 wiperite_esp32.bin
```

Binaries are produced by the Arduino IDE build (enable verbose output to find the path).

## Building / Dependencies

- Arduino ESP32 core >= 2.0.17
- No extra libraries required (uses built-in `WiFi.h`, `WiFiServer.h`)
