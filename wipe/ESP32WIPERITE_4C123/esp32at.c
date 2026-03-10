/*
 * esp32at.c – TM4C123 UART1 driver for WIPERITE ESP32-WROOM WiFi bridge.
 *
 * UART1:  PB0 = TX --> ESP32 GPIO16 (Serial2 RX2)
 *         PB1 = RX <-- ESP32 GPIO17 (Serial2 TX2)
 *
 * NOTE: Do NOT wire to ESP32 GPIO3/GPIO1 (UART0).  Those pins are shared
 * with the USB-Serial chip which holds GPIO3 HIGH when the COM port is open,
 * corrupting TM4C transmissions.  Use Serial2 (GPIO16/17) on the ESP32 side.
 *         115200 8N1, no hardware flow control
 *
 * The protocol is newline-terminated ASCII lines in both directions.
 * See esp32at.h for the full command/response vocabulary.
 */

#include "esp32at.h"
#include "../inc/tm4c123gh6pm.h"
#include "UART0.h"     // UART_OutString / UART_OutUDec for debug console
#include <string.h>
#include <stdlib.h>    // atoi
#include <stdio.h>     // snprintf

// GPIOB_intHandler: stub required by startup_rvmdk.S vector table.
// Was previously the CC3100 SPI IRQ handler.  Port B is now used only
// for UART1 TX/RX which does not use GPIO interrupts; this ISR should
// never fire, but must exist to satisfy the linker.
void GPIOB_intHandler(void){}

// --- TM4C register aliases needed for UART1 -------------------------
// Uses legacy SYSCTL_RCGC1_R / RCGC2_R which are defined in tm4c123gh6pm.h
// SYSCTL_RCGCGPIO_PORTB used with SYSCTL_RCGCGPIO_R (also in tm4c123gh6pm.h)
#define SYSCTL_RCGCGPIO_PORTB   (1u << 1)

// Baud rate divisor for 115200 at 50 MHz, HSE=0 (÷16 clock)
// System clock = 50 MHz (initClk via PLL, SYSDIV_4 – matches UART0.c)
// BRD = 50e6 / (16 * 115200) = 27.127
// IBRD = 27, FBRD = round(0.127 * 64) = 8
#define UART1_IBRD_VAL  27
#define UART1_FBRD_VAL  8

// --- Raw UART1 soft ring buffer (filled by ISR, drained by Poll) ----
// This prevents the 16-byte hardware FIFO from overflowing when the
// ESP32 sends a burst response (IP: + GW: + WIFI_CONNECTED = ~54 bytes)
// before the main loop gets a chance to call ESP32AT_Poll().
#define RAW_BUF_SIZE  512u
#define RAW_BUF_MASK  (RAW_BUF_SIZE - 1u)
static volatile uint8_t  g_raw_rx[RAW_BUF_SIZE];
static volatile uint16_t g_raw_head = 0;  // written by ISR
static volatile uint16_t g_raw_tail = 0;  // read by Poll()

// Called from UART1 ISR – drains hardware FIFO into soft ring buffer.
// Declared void/void to match ARM CMSIS convention; name must match
// startup_rvmdk.S vector table entry.
void UART1_Handler(void){
  // Read until RX FIFO empty (RXFE=1) or OE/BE/PE/FE flags cleared
  while((UART1_FR_R & 0x10u) == 0u){       // while RXFE=0 (data present)
    uint8_t b = (uint8_t)(UART1_DR_R & 0xFFu); // reading DR clears error flags
    uint16_t next = (g_raw_head + 1u) & RAW_BUF_MASK;
    if(next != g_raw_tail){                 // drop byte only if buffer full
      g_raw_rx[g_raw_head] = b;
      g_raw_head = next;
    }
  }
  // Clear any residual interrupt flags
  UART1_ICR_R = 0x7FFu;
}

// --- RX ring buffers -------------------------------------------------
#define RX_BUF_SIZE  512u
#define RX_BUF_MASK  (RX_BUF_SIZE - 1u)

static uint8_t  g_cmd_rx[RX_BUF_SIZE];   // command channel RX
static uint16_t g_cmd_rx_head = 0;
static uint16_t g_cmd_rx_tail = 0;

static uint8_t  g_vid_rx[RX_BUF_SIZE];   // video channel RX
static uint16_t g_vid_rx_head = 0;
static uint16_t g_vid_rx_tail = 0;

static inline void cmd_rx_push(uint8_t b){
  uint16_t next = (g_cmd_rx_head + 1u) & RX_BUF_MASK;
  if(next != g_cmd_rx_tail){ g_cmd_rx[g_cmd_rx_head] = b; g_cmd_rx_head = next; }
}
static inline void vid_rx_push(uint8_t b){
  uint16_t next = (g_vid_rx_head + 1u) & RX_BUF_MASK;
  if(next != g_vid_rx_tail){ g_vid_rx[g_vid_rx_head] = b; g_vid_rx_head = next; }
}

// --- UART1 line-parsing state ----------------------------------------
#define LINE_BUF_SIZE  256
static char    g_line_buf[LINE_BUF_SIZE];
static int     g_line_idx = 0;

// Binary data (DATA: / VIDEO_DATA:) pass-through state
// When > 0 we are receiving raw bytes (not text lines).
static int     g_binary_remaining_cmd = 0;
static int     g_binary_remaining_vid = 0;

// --- State mirrors ---------------------------------------------------
static uint8_t g_connected   = 0;
static uint8_t g_ip_acquired = 0;
static char    g_ip_str[20]  = "0.0.0.0";
static char    g_gw_str[20]  = "0.0.0.0";
static uint32_t g_disc_reason = 0;
static uint8_t g_client_connected = 0;
static uint8_t g_vid_client_connected = 0;

// =====================================================================
// UART1 Hardware Init
// =====================================================================

void ESP32AT_Init(void){
  // Enable UART1 and Port B clocks (legacy RCGC registers)
  SYSCTL_RCGC1_R |= SYSCTL_RCGC1_UART1;
  SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_PORTB;
  while((SYSCTL_PRGPIO_R & SYSCTL_RCGCGPIO_PORTB) == 0){}

  // Configure PB0 (TX) and PB1 (RX) for UART1 alternate function
  GPIO_PORTB_AFSEL_R |= 0x03u;
  GPIO_PORTB_DEN_R   |= 0x03u;
  GPIO_PORTB_AMSEL_R &= ~0x03u;
  // PCTL: PB0=U1Tx(1), PB1=U1Rx(1)
  GPIO_PORTB_PCTL_R   = (GPIO_PORTB_PCTL_R & 0xFFFFFF00u) | 0x00000011u;

  // Configure UART1: 115200 8N1, FIFOs enabled
  UART1_CTL_R  = 0;                            // disable while configuring
  UART1_IBRD_R = UART1_IBRD_VAL;
  UART1_FBRD_R = UART1_FBRD_VAL;
  UART1_LCRH_R = 0x70u;                       // 8-bit, no parity, 1 stop, FIFOs
  // Enable RX and RX-timeout interrupts so the ISR drains the FIFO
  UART1_IM_R   = (1u << 4) | (1u << 6);       // RXIM | RTIM
  // Lower RX FIFO trigger to 1/4 full (4 bytes) for faster ISR response
  UART1_IFLS_R = (UART1_IFLS_R & ~0x38u) | (0x01u << 3); // RXIFLSEL=001
  UART1_CTL_R  = 0x301u;                       // RXE | TXE | UARTEN

  // Enable UART1 interrupt in NVIC (IRQ #6, EN0 bit 6)
  NVIC_EN0_R  |= (1u << 6);

  UART_OutString((uint8_t*)"ESP32AT: UART1 ready at 115200\r\n");
}

// =====================================================================
// UART1 raw I/O helpers
// =====================================================================

static void uart1_putchar(char c){
  while(UART1_FR_R & 0x20u){} // wait while TX FIFO full
  UART1_DR_R = (uint32_t)c;
}

static void uart1_puts(const char *s){
  while(*s){ uart1_putchar(*s++); }
  uart1_putchar('\n');
}

static uint8_t uart1_rx_ready(void){
  return (g_raw_head != g_raw_tail);  // soft ring buffer has data
}

static uint8_t uart1_getchar(void){
  uint8_t b = g_raw_rx[g_raw_tail];
  g_raw_tail = (g_raw_tail + 1u) & RAW_BUF_MASK;
  return b;
}

// =====================================================================
// Command builder helpers
// =====================================================================

static char g_tx_scratch[320]; // scratch buffer for building commands

static void send_cmd1(const char *cmd){ uart1_puts(cmd); }

// =====================================================================
// Response parser
// =====================================================================

static void process_line(const char *line){
  // Echo to UART0, but skip high-frequency DATA:/VIDEO_DATA: lines to
  // avoid blocking UART0 on every incoming command byte.
  if(strncmp(line, "DATA:", 5) != 0 && strncmp(line, "VIDEO_DATA:", 11) != 0){
    UART_OutString((uint8_t*)"ESP32> ");
    UART_OutString((uint8_t*)line);
    UART_OutString((uint8_t*)"\r\n");
  }

  if(strcmp(line, "WIFI_CONNECTED") == 0){
    g_connected = 1;
    ESP32AT_OnWifiConnected();

  } else if(strncmp(line, "WIFI_DISCONNECTED:", 18) == 0){
    g_connected = 0;
    g_ip_acquired = 0;
    g_disc_reason = (uint32_t)atoi(line + 18);
    ESP32AT_OnWifiDisconnected(g_disc_reason);

  } else if(strncmp(line, "IP:", 3) == 0){
    strncpy(g_ip_str, line + 3, sizeof(g_ip_str) - 1);
    g_ip_str[sizeof(g_ip_str)-1] = '\0';
    // Wait for GW before firing OnIPAcquired (it arrives right afterward)

  } else if(strncmp(line, "GW:", 3) == 0){
    strncpy(g_gw_str, line + 3, sizeof(g_gw_str) - 1);
    g_gw_str[sizeof(g_gw_str)-1] = '\0';
    g_ip_acquired = 1;
    ESP32AT_OnIPAcquired(g_ip_str, g_gw_str);

  } else if(strcmp(line, "CLIENT_CONNECTED") == 0){
    g_client_connected = 1;
    ESP32AT_OnClientConnected();

  } else if(strcmp(line, "CLIENT_DISCONNECTED") == 0){
    g_client_connected = 0;
    ESP32AT_OnClientDisconnected();

  } else if(strcmp(line, "VIDEO_CLIENT_CONNECTED") == 0){
    g_vid_client_connected = 1;
    ESP32AT_OnVideoClientConnected();

  } else if(strcmp(line, "VIDEO_CLIENT_DISCONNECTED") == 0){
    g_vid_client_connected = 0;
    ESP32AT_OnVideoClientDisconnected();

  } else if(strncmp(line, "DATA:", 5) == 0){
    // DATA:<len>,<binary bytes follow on same "line" before \r\n>
    // The raw bytes were already routed to cmd_rx during binary drain phase.
    // Nothing more to do here.
    (void)0;

  } else if(strncmp(line, "VIDEO_DATA:", 11) == 0){
    (void)0; // same – bytes already in vid_rx

  } else if(strcmp(line, "PONG") == 0){
    // heartbeat acknowledged – nothing to do

  } else if(strcmp(line, "OK") == 0){
    // generic ack

  } else if(strncmp(line, "ERR:", 4) == 0){
    UART_OutString((uint8_t*)"!! ESP32 ERR: ");
    UART_OutString((uint8_t*)(line + 4));
    UART_OutString((uint8_t*)"\r\n");
  }
  // else: ignore unknown lines
}

// =====================================================================
// Poll – call from main loop
// =====================================================================

void ESP32AT_Poll(void){
  while(uart1_rx_ready()){
    uint8_t b = uart1_getchar();

    // --- Binary pass-through (DATA: payload) ---
    if(g_binary_remaining_cmd > 0){
      cmd_rx_push(b);
      g_binary_remaining_cmd--;
      // After all bytes consumed the \r\n that follows will be absorbed
      // harmlessly as an empty line.
      continue;
    }
    if(g_binary_remaining_vid > 0){
      vid_rx_push(b);
      g_binary_remaining_vid--;
      continue;
    }

    // --- Text line accumulation ---
    if(b == '\r') continue; // ignore CR
    if(b == '\n'){
      if(g_line_idx > 0){
        g_line_buf[g_line_idx] = '\0';

        // Before dispatching, detect DATA:/VIDEO_DATA: and extract len
        // so subsequent raw bytes go to the right RX buffer.
        if(strncmp(g_line_buf, "DATA:", 5) == 0){
          int len = atoi(g_line_buf + 5);
          // The binary payload immediately follows the comma and is already
          // in the UART FIFO; set the drain counter.
          // Find comma to skip the len field header
          const char *comma = strchr(g_line_buf + 5, ',');
          if(comma && len > 0){
            // Any bytes after comma in this line are payload bytes
            int header_payload = (int)(g_line_idx - (int)(comma + 1 - g_line_buf));
            if(header_payload > 0){
              const uint8_t *p = (const uint8_t *)(comma + 1);
              for(int i = 0; i < header_payload && i < len; i++) cmd_rx_push(p[i]);
              g_binary_remaining_cmd = len - header_payload;
              if(g_binary_remaining_cmd < 0) g_binary_remaining_cmd = 0;
            } else {
              g_binary_remaining_cmd = len;
            }
          }
          process_line(g_line_buf);
        } else if(strncmp(g_line_buf, "VIDEO_DATA:", 11) == 0){
          int len = atoi(g_line_buf + 11);
          const char *comma = strchr(g_line_buf + 11, ',');
          if(comma && len > 0){
            int header_payload = (int)(g_line_idx - (int)(comma + 1 - g_line_buf));
            if(header_payload > 0){
              const uint8_t *p = (const uint8_t *)(comma + 1);
              for(int i = 0; i < header_payload && i < len; i++) vid_rx_push(p[i]);
              g_binary_remaining_vid = len - header_payload;
              if(g_binary_remaining_vid < 0) g_binary_remaining_vid = 0;
            } else {
              g_binary_remaining_vid = len;
            }
          }
          process_line(g_line_buf);
        } else {
          process_line(g_line_buf);
        }
        g_line_idx = 0;
      }
    } else {
      if(g_line_idx < LINE_BUF_SIZE - 1){
        g_line_buf[g_line_idx++] = (char)b;
      } else {
        // overflow: discard line
        g_line_idx = 0;
      }
    }
  }
}

uint16_t ESP32AT_GetRawBytesReceived(void){ return g_raw_head; }

// =====================================================================
// WiFi API
// =====================================================================

void ESP32AT_WlanConnect(const char *ssid, const char *password){
  snprintf(g_tx_scratch, sizeof(g_tx_scratch), "WIFI_CONNECT:%s,%s", ssid, password);
  uart1_puts(g_tx_scratch);
}

uint8_t ESP32AT_IsConnected(void)   { return g_connected;    }
uint8_t ESP32AT_IsIPAcquired(void)  { return g_ip_acquired;  }
const char *ESP32AT_GetIP(void)     { return g_ip_str;        }
const char *ESP32AT_GetGW(void)     { return g_gw_str;        }
uint32_t ESP32AT_GetLastDisconnectReason(void){ return g_disc_reason; }

// =====================================================================
// TCP server – command channel
// =====================================================================

int ESP32AT_ServerOpen(uint16_t port){
  UART_OutString((uint8_t*)"ESP32AT: -> SERVER_OPEN:");
  UART_OutUDec(port);
  UART_OutString((uint8_t*)"\r\n");
  snprintf(g_tx_scratch, sizeof(g_tx_scratch), "SERVER_OPEN:%u", (unsigned)port);
  uart1_puts(g_tx_scratch);
  return 0; // result confirmed asynchronously via OK/ERR
}

void ESP32AT_ServerClose(void){
  send_cmd1("SERVER_CLOSE");
  g_client_connected = 0;
}

uint8_t ESP32AT_ClientConnected(void){ return g_client_connected; }

int ESP32AT_ClientSend(const uint8_t *data, int len){
  if(!g_client_connected || len <= 0) return -1;
  // Build header
  int hlen = snprintf(g_tx_scratch, sizeof(g_tx_scratch), "CLIENT_SEND:%d,", len);
  // Write header (without the trailing \n that uart1_puts would add)
  for(int i = 0; i < hlen; i++) uart1_putchar(g_tx_scratch[i]);
  // Write raw payload
  for(int i = 0; i < len; i++) uart1_putchar(data[i]);
  // Terminate
  uart1_putchar('\n');
  return len;
}

void ESP32AT_ClientClose(void){
  send_cmd1("CLIENT_CLOSE");
  g_client_connected = 0;
}

int ESP32AT_ClientRecvByte(void){
  if(g_cmd_rx_head == g_cmd_rx_tail) return -1;
  uint8_t b = g_cmd_rx[g_cmd_rx_tail];
  g_cmd_rx_tail = (g_cmd_rx_tail + 1u) & RX_BUF_MASK;
  return (int)b;
}

int ESP32AT_ClientRecvAvail(void){
  return (int)((g_cmd_rx_head - g_cmd_rx_tail + RX_BUF_SIZE) & RX_BUF_MASK);
}

void ESP32AT_FlushCmdRx(void){
  g_cmd_rx_tail = g_cmd_rx_head; // discard all pending bytes
}

// =====================================================================
// TCP server – video channel
// =====================================================================

int ESP32AT_VideoOpen(uint16_t port){
  snprintf(g_tx_scratch, sizeof(g_tx_scratch), "VIDEO_OPEN:%u", (unsigned)port);
  uart1_puts(g_tx_scratch);
  return 0;
}

void ESP32AT_VideoClose(void){
  send_cmd1("VIDEO_CLOSE");
  g_vid_client_connected = 0;
}

uint8_t ESP32AT_VideoClientConnected(void){ return g_vid_client_connected; }

int ESP32AT_VideoRecvByte(void){
  if(g_vid_rx_head == g_vid_rx_tail) return -1;
  uint8_t b = g_vid_rx[g_vid_rx_tail];
  g_vid_rx_tail = (g_vid_rx_tail + 1u) & RX_BUF_MASK;
  return (int)b;
}

int ESP32AT_VideoRecvAvail(void){
  return (int)((g_vid_rx_head - g_vid_rx_tail + RX_BUF_SIZE) & RX_BUF_MASK);
}
