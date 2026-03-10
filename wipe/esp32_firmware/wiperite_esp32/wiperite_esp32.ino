/*
 * wiperite_esp32.ino
 *
 * ESP32-WROOM firmware for WIPERITE WiFi bridge.
 *
 * Receives commands from TM4C123 over UART (Serial, GPIO1/GPIO3, 115200 baud).
 * Bridges them to WiFi using the Arduino ESP32 WiFi stack.
 *
 * See README.md for the full command/response protocol.
 *
 * Pin connections (TM4C123 communication – Serial2, UART2):
 *   ESP32 GPIO17 (TX2)  ->  TM4C123 PB1 (UART1 RX)
 *   ESP32 GPIO16 (RX2)  <-  TM4C123 PB0 (UART1 TX)
 *
 * Serial (GPIO1 TX0 / GPIO3 RX0) is reserved for USB-Serial / Arduino
 * Serial Monitor debug output ONLY.  Do NOT connect TM4C wires to GPIO1/3;
 * the USB-Serial chip holds GPIO3 HIGH (UART idle) and will corrupt any
 * TM4C→ESP32 data sent on that pin when the COM port is open.
 *
 * Hardware flow control is NOT used – the baud rate is low enough that
 * the RX FIFO on both sides never overflows at the data volumes used here.
 */

#include <WiFi.h>
#include <WiFiServer.h>
#include <WiFiClient.h>

// ---- tunables -------------------------------------------------------
#define UART_BAUD       115200
#define CMD_BUF_LEN     256
#define DATA_CHUNK      128   // bytes per DATA: message to TM4C

// Hardcoded fallback credentials – used if TM4C123 never sends WIFI_CONNECT
// within FALLBACK_TIMEOUT_MS of boot (e.g. wiring not yet connected).
// Set to "" to disable the fallback.
#define FALLBACK_SSID          "Moto"
#define FALLBACK_PASS          "WIPERITE-t9!"
#define FALLBACK_TIMEOUT_MS    12000   // 12 s after boot

// ---- internal state -------------------------------------------------
static WiFiServer *cmdServer  = nullptr;
static WiFiServer *vidServer  = nullptr;
static WiFiClient  cmdClient;
static WiFiClient  vidClient;
static char        cmdBuf[CMD_BUF_LEN];
static int         cmdBufLen = 0;
static bool        g_wifiCmdReceived = false;  // set when TM4C sends WIFI_CONNECT
static bool        g_cmdClientWasConnected = false; // tracks previous connected state
static uint8_t     g_cmdDisconnectDebounce  = 0;    // consecutive not-connected count

// ---- debug output --------------------------------------------------
// Serial  (GPIO1/GPIO3, USB-Serial)  – debug visible in Arduino Serial Monitor.
// Serial2 (GPIO17/GPIO16)            – TM4C123 communication ONLY.
// DBG_* still goes to Serial so the user can see it in Serial Monitor without
// interfering with the TM4C UART line (which is now on different pins).
#define DBG_PRINT(msg)   do { Serial.print("# "); Serial.println(msg); } while(0)
#define DBG_PRINTF(...)  do { char _d[128]; snprintf(_d,sizeof(_d),__VA_ARGS__); DBG_PRINT(_d); } while(0)

// ---- helpers --------------------------------------------------------

static void tm_send(const char *s) {
  Serial2.print(s);
  Serial2.print("\r\n");
}

static void tm_sendf(const char *fmt, ...) {
  char tmp[128];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  tm_send(tmp);
}

// Parse "WIFI_CONNECT:<ssid>,<pass>" into ssid/pass buffers.
// Returns true on success.
static bool parse_wifi_connect(const char *line, char *ssid, int ssidLen, char *pass, int passLen) {
  const char *p = strchr(line, ':');
  if (!p) return false;
  p++; // skip ':'
  const char *comma = strchr(p, ',');
  if (!comma) return false;
  int sl = (int)(comma - p);
  if (sl <= 0 || sl >= ssidLen) return false;
  strncpy(ssid, p, sl);
  ssid[sl] = '\0';
  strncpy(pass, comma + 1, passLen - 1);
  pass[passLen - 1] = '\0';
  return true;
}

// ---- command dispatch -----------------------------------------------

static void handle_command(const char *line) {
  DBG_PRINTF("TM4C> %s", line);   // log every command received from TM4C
  if (strcmp(line, "PING") == 0) {
    tm_send("PONG");

  } else if (strncmp(line, "WIFI_CONNECT:", 13) == 0) {
    char ssid[64], pass[64];
    if (!parse_wifi_connect(line, ssid, sizeof(ssid), pass, sizeof(pass))) {
      tm_send("ERR:bad WIFI_CONNECT format");
      return;
    }
    g_wifiCmdReceived = true;
    // If already connected to the same network, skip disconnect/reconnect
    // and immediately re-report the current state to the TM4C123.
    // This avoids a ~5-second outage every time TM4C reboots.
    if (WiFi.status() == WL_CONNECTED && strcmp(WiFi.SSID().c_str(), ssid) == 0) {
      DBG_PRINTF("Already on '%s' – re-reporting state", ssid);
      tm_sendf("IP:%s", WiFi.localIP().toString().c_str());
      tm_sendf("GW:%s", WiFi.gatewayIP().toString().c_str());
      tm_send("WIFI_CONNECTED");
      return;
    }
    WiFi.disconnect(true);
    WiFi.begin(ssid, pass);
    DBG_PRINTF("Connecting to SSID: %s", ssid);
    tm_send("OK");

  } else if (strcmp(line, "WIFI_STATUS") == 0) {
    if (WiFi.status() == WL_CONNECTED) {
      tm_sendf("IP:%s", WiFi.localIP().toString().c_str());
    } else {
      tm_send("WIFI_DISCONNECTED:not_connected");
    }

  } else if (strncmp(line, "SERVER_OPEN:", 12) == 0) {
    int port = atoi(line + 12);
    if (port <= 0 || port > 65535) { tm_send("ERR:bad port"); return; }
    if (cmdServer) {
      // Server already open – don't tear it down; that would kill any active
      // client connection and race against the auto-open in loop().
      DBG_PRINTF("SERVER_OPEN:%d ignored, server already running", port);
    } else {
      cmdServer = new WiFiServer(port);
      cmdServer->begin();
      cmdServer->setNoDelay(true);
      DBG_PRINTF("TCP command server opened on port %d", port);
    }
    tm_send("OK");

  } else if (strcmp(line, "SERVER_CLOSE") == 0) {
    if (cmdClient.connected()) { cmdClient.stop(); }
    if (cmdServer) { cmdServer->close(); delete cmdServer; cmdServer = nullptr; }
    tm_send("OK");

  } else if (strncmp(line, "CLIENT_SEND:", 12) == 0) {
    // Format: CLIENT_SEND:<len>,<data>
    const char *p = line + 12;
    int len = atoi(p);
    const char *comma = strchr(p, ',');
    if (!comma || len <= 0) { tm_send("ERR:bad CLIENT_SEND"); return; }
    comma++;
    if (cmdClient.connected()) {
      cmdClient.write((const uint8_t *)comma, len);
      tm_send("OK");
    } else {
      tm_send("ERR:no client");
    }

  } else if (strcmp(line, "CLIENT_CLOSE") == 0) {
    if (cmdClient.connected()) cmdClient.stop();
    tm_send("OK");

  } else if (strncmp(line, "VIDEO_OPEN:", 11) == 0) {
    int port = atoi(line + 11);
    if (port <= 0 || port > 65535) { tm_send("ERR:bad port"); return; }
    if (vidServer) {
      DBG_PRINTF("VIDEO_OPEN:%d ignored, server already running", port);
    } else {
      vidServer = new WiFiServer(port);
      vidServer->begin();
      vidServer->setNoDelay(true);
      DBG_PRINTF("TCP video server opened on port %d", port);
    }
    tm_send("OK");

  } else if (strcmp(line, "VIDEO_CLOSE") == 0) {
    if (vidClient.connected()) vidClient.stop();
    if (vidServer) { vidServer->close(); delete vidServer; vidServer = nullptr; }
    tm_send("OK");

  } else {
    tm_sendf("ERR:unknown cmd '%s'", line);
  }
}

// ---- Arduino entry points -------------------------------------------

// Periodic status ticker
static uint32_t g_lastStatusMs = 0;

void setup() {
  // Serial  (GPIO1 TX / GPIO3 RX) – USB debug / Serial Monitor only
  Serial.begin(UART_BAUD);
  // Serial2 (GPIO16=RX2, GPIO17=TX2) – TM4C123 UART1 communication
  // Pin numbers passed explicitly to guard against board-package default differences.
  Serial2.begin(UART_BAUD, SERIAL_8N1, 16 /*RX*/, 17 /*TX*/);
  delay(200);
  DBG_PRINT("WIPERITE ESP32 bridge starting...");
  DBG_PRINT("TM4C comms on Serial2 (GPIO17=TX, GPIO16=RX)");
  DBG_PRINT("Serial Monitor: set baud to 115200");
  // Startup beacon on Serial2: lets TM4C wiring test confirm GPIO16/17
  // are correctly wired before any WiFi commands arrive.
  // Starts with "# " so TM4C parser ignores the content.
  for (int _i = 0; _i < 8; _i++) {
    Serial2.print("# ESP32 Serial2 ready\r\n");
    delay(50);
  }

  // WiFi in station mode
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  // Register WiFi events
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    switch (event) {
      case ARDUINO_EVENT_WIFI_STA_CONNECTED:
        // IP not yet assigned; wait for GOT_IP
        break;
      case ARDUINO_EVENT_WIFI_STA_GOT_IP:
        DBG_PRINTF("WiFi connected! IP: %s  GW: %s",
          WiFi.localIP().toString().c_str(),
          WiFi.gatewayIP().toString().c_str());
        tm_sendf("IP:%s", WiFi.localIP().toString().c_str());
        tm_sendf("GW:%s", WiFi.gatewayIP().toString().c_str());
        tm_send("WIFI_CONNECTED");
        break;
      case ARDUINO_EVENT_WIFI_STA_DISCONNECTED: {
        uint8_t reason = info.wifi_sta_disconnected.reason;
        DBG_PRINTF("WiFi disconnected (reason=%u)", (unsigned)reason);
        // Close any live connections on disconnect
        if (cmdClient.connected()) cmdClient.stop();
        if (vidClient.connected()) vidClient.stop();
        // Tear down servers – they will be re-created in loop() on reconnect
        if (cmdServer) { cmdServer->close(); delete cmdServer; cmdServer = nullptr; }
        if (vidServer) { vidServer->close(); delete vidServer; vidServer = nullptr; }
        tm_sendf("WIFI_DISCONNECTED:%u", (unsigned)reason);
        break;
      }
      default:
        break;
    }
  });
}

void loop() {
  // -- Read commands from TM4C123 over Serial2 (GPIO16 RX) -----------
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n' || c == '\r') {
      if (cmdBufLen > 0) {
        cmdBuf[cmdBufLen] = '\0';
        handle_command(cmdBuf);
        cmdBufLen = 0;
      }
    } else if (cmdBufLen < CMD_BUF_LEN - 1) {
      cmdBuf[cmdBufLen++] = c;
    }
    // overflow guard: reset buffer silently
    else { cmdBufLen = 0; }
  }

  // -- Periodic status (every 5 s, Serial Monitor only) ------------
  uint32_t now = millis();
  if (now - g_lastStatusMs >= 5000) {
    g_lastStatusMs = now;
    if (WiFi.status() == WL_CONNECTED) {
      DBG_PRINTF("[OK] WiFi up  IP:%s  srv:%s  cmd_client:%s  vid_client:%s",
        WiFi.localIP().toString().c_str(),
        cmdServer ? "open" : "NONE",
        cmdClient.connected() ? "yes" : "no",
        vidClient.connected() ? "yes" : "no");
    } else {
      DBG_PRINTF("[--] WiFi down (status=%d)", (int)WiFi.status());
    }
  }

  // -- Fallback: auto-connect if TM4C123 never sent WIFI_CONNECT -----
  if (!g_wifiCmdReceived &&
      WiFi.status() != WL_CONNECTED &&
      millis() > FALLBACK_TIMEOUT_MS &&
      strlen(FALLBACK_SSID) > 0) {
    g_wifiCmdReceived = true;  // only try once
    DBG_PRINTF("No WIFI_CONNECT from TM4C – fallback connect to '%s'", FALLBACK_SSID);
    WiFi.begin(FALLBACK_SSID, FALLBACK_PASS);
  }

  // -- Auto-open TCP servers once WiFi is up -------------------------
  // Don't wait for SERVER_OPEN/VIDEO_OPEN from TM4C; open them here
  // as soon as WiFi has an IP.  The SERVER_OPEN command still works as
  // a no-op override (it just recreates the server on the same port).
  if (WiFi.status() == WL_CONNECTED) {
    if (!cmdServer) {
      cmdServer = new WiFiServer(5000);
      cmdServer->begin();
      cmdServer->setNoDelay(true);
      DBG_PRINT("Auto-opened TCP command server on port 5000");
    }
    if (!vidServer) {
      vidServer = new WiFiServer(5001);
      vidServer->begin();
      vidServer->setNoDelay(true);
      DBG_PRINT("Auto-opened TCP video server on port 5001");
    }
  }

  // -- Accept new command client -------------------------------------
  if (cmdServer) {
    WiFiClient newClient = cmdServer->accept();
    if (newClient) {
      if (cmdClient.connected()) cmdClient.stop(); // reject old
      cmdClient = newClient;
      cmdClient.setNoDelay(true);
      g_cmdClientWasConnected = true;
      DBG_PRINTF("TCP client connected from %s", newClient.remoteIP().toString().c_str());
      // Send greeting
      cmdClient.print("Connected to TM4C WiFi Robot\r\n");
      tm_send("CLIENT_CONNECTED");
    }
  }

  // -- Detect client disconnect (debounced: filters ESP32 lwIP transients) ------
  // connected() can briefly return false during WiFi stack processing.  Require
  // 10 consecutive false samples (~10 ms) before declaring a real disconnect.
  if (g_cmdClientWasConnected) {
    if (!cmdClient.connected()) {
      if (++g_cmdDisconnectDebounce >= 3) {
        DBG_PRINT("TCP client disconnected");
        tm_send("CLIENT_DISCONNECTED");
        g_cmdClientWasConnected = false;
        g_cmdDisconnectDebounce = 0;
      }
    } else {
      g_cmdDisconnectDebounce = 0; // reset on any healthy sample
    }
  }

  // -- Forward command client RX -> TM4C123 --------------------------
  if (cmdClient.connected()) {
    uint8_t buf[DATA_CHUNK];
    int n = cmdClient.read(buf, sizeof(buf));
    if (n > 0) {
      // Send as DATA:<len>,<bytes>
      // Build header first
      char hdr[32];
      snprintf(hdr, sizeof(hdr), "DATA:%d,", n);
      Serial2.print(hdr);
      Serial2.write(buf, n);
      Serial2.print("\r\n");
    }
  }

  // -- Accept new video client ---------------------------------------
  if (vidServer) {
    WiFiClient newVid = vidServer->accept();
    if (newVid) {
      if (vidClient.connected()) vidClient.stop();
      vidClient = newVid;
      vidClient.setNoDelay(true);
      tm_send("VIDEO_CLIENT_CONNECTED");
    }
  }

  // -- Forward video client RX -> TM4C123 ---------------------------
  if (vidClient.connected()) {
    uint8_t vbuf[DATA_CHUNK];
    int n = vidClient.read(vbuf, sizeof(vbuf));
    if (n > 0) {
      char hdr[32];
      snprintf(hdr, sizeof(hdr), "VIDEO_DATA:%d,", n);
      Serial2.print(hdr);
      Serial2.write(vbuf, n);
      Serial2.print("\r\n");
    }
    if (!vidClient.connected()) {
      tm_send("VIDEO_CLIENT_DISCONNECTED");
    }
  }

  delay(1); // yield CPU briefly
}
