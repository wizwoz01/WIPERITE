/*
 * esp32at.h – TM4C123 driver for the WIPERITE ESP32-WROOM WiFi bridge.
 *
 * Replaces cc3100/simplelink entirely.
 * Communication is over UART1 (PB0 TX, PB1 RX) at 115200 8N1.
 *
 * The ESP32 firmware (wiperite_esp32.ino) must be flashed first.
 * See esp32_firmware/README.md for wiring and flashing instructions.
 *
 * API design goals:
 *  - Non-blocking poll model, matching the old _SlNonOsMainLoopTask() usage.
 *  - Callbacks mirror the old SimpleLink WLAN/NetApp event handlers.
 *  - Thin "socket" abstraction that routes through the ESP32's WiFiServer.
 */

#ifndef ESP32AT_H
#define ESP32AT_H

#include <stdint.h>
#include <stddef.h>

/* Return total raw bytes received by the UART1 ISR since boot.
   Useful for diagnosing wiring: if this stays 0, no bytes are arriving. */
uint16_t ESP32AT_GetRawBytesReceived(void);

// =====================================================================
// Initialization
// =====================================================================

/* Initialize UART1 (PB0/PB1) and start the driver.
   Must be called after SysTick_Init(). */
void ESP32AT_Init(void);

/* Call frequently from the main loop (replaces _SlNonOsMainLoopTask).
   Reads any pending bytes from UART1, parses responses, and fires
   event callbacks. */
void ESP32AT_Poll(void);

// =====================================================================
// WiFi control
// =====================================================================

/* Connect to an AP.  Connection result arrives asynchronously via the
   WLAN event callback. */
void ESP32AT_WlanConnect(const char *ssid, const char *password);

/* Query whether the driver believes WiFi is currently connected. */
uint8_t ESP32AT_IsConnected(void);

/* Query whether an IP has been acquired (DHCP done). */
uint8_t ESP32AT_IsIPAcquired(void);

/* Return dotted-decimal IP string (valid after IsIPAcquired). */
const char *ESP32AT_GetIP(void);

/* Return dotted-decimal gateway string (valid after IsIPAcquired). */
const char *ESP32AT_GetGW(void);

/* Return last disconnect reason code (0 = none yet). */
uint32_t ESP32AT_GetLastDisconnectReason(void);

// =====================================================================
// TCP server (command channel, port 5000)
// =====================================================================

/* Open a TCP server on the given port.  Returns 0 on success, -1 on
   error.  Only one command server is supported at a time. */
int ESP32AT_ServerOpen(uint16_t port);

/* Close the command server (and any connected client). */
void ESP32AT_ServerClose(void);

/* Returns 1 if a TCP client is currently connected. */
uint8_t ESP32AT_ClientConnected(void);

/* Send <len> bytes from <data> to the connected TCP client.
   Returns number of bytes sent, or -1 on error / no client. */
int ESP32AT_ClientSend(const uint8_t *data, int len);

/* Close the current client connection without closing the server. */
void ESP32AT_ClientClose(void);

/* Dequeue one received data byte.  Returns -1 if buffer is empty. */
int ESP32AT_ClientRecvByte(void);

/* Number of bytes currently available in the RX buffer. */
int ESP32AT_ClientRecvAvail(void);

/* Discard all bytes waiting in the command RX ring buffer. */
void ESP32AT_FlushCmdRx(void);

// =====================================================================
// TCP server (video channel, port 5001)
// =====================================================================

int     ESP32AT_VideoOpen(uint16_t port);
void    ESP32AT_VideoClose(void);
uint8_t ESP32AT_VideoClientConnected(void);
int     ESP32AT_VideoRecvByte(void);
int     ESP32AT_VideoRecvAvail(void);

// =====================================================================
// Event callbacks (implement these in main.c / video.c)
// =====================================================================

/* Called when WIFI_CONNECTED is received from the ESP32. */
void ESP32AT_OnWifiConnected(void);

/* Called when WIFI_DISCONNECTED:<reason> is received.
   reason mirrors the ESP32 WiFi disconnect reason codes. */
void ESP32AT_OnWifiDisconnected(uint32_t reason);

/* Called when IP:<addr> and GW:<addr> are received. */
void ESP32AT_OnIPAcquired(const char *ip, const char *gw);

/* Called when CLIENT_CONNECTED is received. */
void ESP32AT_OnClientConnected(void);

/* Called when CLIENT_DISCONNECTED is received. */
void ESP32AT_OnClientDisconnected(void);

/* Called when VIDEO_CLIENT_CONNECTED is received. */
void ESP32AT_OnVideoClientConnected(void);

/* Called when VIDEO_CLIENT_DISCONNECTED is received. */
void ESP32AT_OnVideoClientDisconnected(void);

#endif /* ESP32AT_H */
