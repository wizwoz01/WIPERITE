/*
 * main.c  -  WIPERITE WiFi Robot Controller (ESP32-WROOM edition)
 *
 * TM4C123 LaunchPad + ESP32-WROOM WiFi bridge
 *
 * WiFi is handled by an ESP32-WROOM module connected on UART1:
 *   TM4C123 PB0 (TX) -> ESP32 GPIO16 (UART2 RX)
 *   TM4C123 PB1 (RX) <- ESP32 GPIO17 (UART2 TX)
 *
 *
 * UART0 (PA0/PA1)  - debug console to PC, 115200 baud
 * I2C   (PA6/PA7)  - PCA9685 servo controller
 * PWM   (PD0/PD1)  - DC motor speed
 * ST7735 TFT       - SSI0 (PA2-PA5), DC=PA4, RST=PF0
 *
 * All networking goes through esp32at.h / esp32at.c.
 */

#include <stdint.h>
#include <stdbool.h>  /* required by driverlib/gpio.h and driverlib/sysctl.h */
#include <string.h>
#include <stdlib.h>

#include "esp32at.h"

#include "inc/hw_memmap.h"
#include "inc/hw_types.h" 
#include "driverlib/debug.h"
#include "driverlib/fpu.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/rom.h"
#include "driverlib/sysctl.h"

#include "LED.h"
#include "ST7735.h"
#include "../inc/tm4c123gh6pm.h"
#include "bmps.h"
#include "UART0.h"
#include "motor.h"
#include "PWM.h"
#include "SysTick.h"
#include "video.h"


/* WiFi credentials */
#define SSID_NAME   "Moto"
#define PASSKEY     "WIPERITE-t9!"

/* TCP server port */
#define LISTEN_PORT 5000

/* Cooperative ms delay - polls ESP32 bridge during wait */
static inline void delay_ms(uint32_t ms){
  for(uint32_t i=0;i<ms;i++){
    SysTick_Wait(T1ms);
    ESP32AT_Poll();
  }
}

/* Motion watchdog timeouts */
#define MANUAL_MOTION_TIMEOUT_MS  120u
#define SPEED_HOLD_TIMEOUT_MS     250u

static volatile uint32_t g_motion_timeout_ms  = 0;
static volatile uint32_t g_led_blue_pulse_ms  = 0;
static volatile uint8_t  g_ui_dirty           = 1;
static volatile char     g_last_cmd           = 0;
static volatile uint32_t g_rx_count           = 0;

/* Reconnect backoff */
static uint8_t  g_wifi_connecting      = 0;
static uint32_t g_reconnect_backoff_ms = 0;
static uint32_t g_reconnect_timer_ms   = 0;
static uint8_t  g_reconnect_attempts   = 0;

/* Motor state */
static uint8_t g_motors_locked  = 0;
static uint8_t g_motors_enabled = 0;

/* Escape sequence state */
static uint8_t g_rx_escape_state = 0;

/* Command queue */
#define CMD_Q_SIZE  32u
#define CMD_Q_MASK  (CMD_Q_SIZE-1u)
static volatile uint8_t g_cmd_q[CMD_Q_SIZE];
static volatile uint8_t g_cmd_head = 0;
static volatile uint8_t g_cmd_tail = 0;
static inline int     cmdq_is_full(void)  { return (((g_cmd_head+1u)&CMD_Q_MASK)==g_cmd_tail); }
static inline int     cmdq_is_empty(void) { return (g_cmd_head==g_cmd_tail); }
static inline void    cmdq_push(uint8_t c){ if(!cmdq_is_full()){ g_cmd_q[g_cmd_head]=c; g_cmd_head=(g_cmd_head+1u)&CMD_Q_MASK; } }
static inline uint8_t cmdq_pop(void)      { uint8_t c=0; if(!cmdq_is_empty()){ c=g_cmd_q[g_cmd_tail]; g_cmd_tail=(g_cmd_tail+1u)&CMD_Q_MASK; } return c; }

static void ui_render(void);
static void motors_stop_and_silence(void);
static void motors_enable(void);
static void wifi_attempt_connect(void);

/* ===================================================================
 * ESP32AT event callbacks
 * =================================================================== */

void ESP32AT_OnWifiConnected(void){
  g_wifi_connecting      = 0;
  g_reconnect_backoff_ms = 0;
  g_reconnect_timer_ms   = 0;
  g_reconnect_attempts   = 0;
  g_ui_dirty = 1;
  UART_OutString((uint8_t*)"WiFi: connected\r\n");
}

void ESP32AT_OnWifiDisconnected(uint32_t reason){
  UART_OutString((uint8_t*)"WiFi: disconnected rc=");
  UART_OutUDec(reason);
  UART_OutString((uint8_t*)"\r\n");
  motors_stop_and_silence();
  g_motors_enabled = 0;
  if(g_reconnect_backoff_ms==0) g_reconnect_backoff_ms=1000;
  else if(g_reconnect_backoff_ms<8000) g_reconnect_backoff_ms<<=1;
  g_reconnect_timer_ms = g_reconnect_backoff_ms;
  g_wifi_connecting = 0;
  g_ui_dirty = 1;
}

void ESP32AT_OnIPAcquired(const char *ip, const char *gw){
  UART_OutString((uint8_t*)"\r\n*** WIFI CONNECTED ***\r\n");
  UART_OutString((uint8_t*)"IP: "); UART_OutString((uint8_t*)ip); UART_OutString((uint8_t*)"\r\n");
  UART_OutString((uint8_t*)"GW: "); UART_OutString((uint8_t*)gw); UART_OutString((uint8_t*)"\r\n");
  UART_OutString((uint8_t*)"TCP server listening on port 5000\r\n");
  UART_OutString((uint8_t*)"**********************\r\n");
  ST7735_OutString("IP: "); ST7735_OutString((char*)ip); ST7735_OutString("\r\n");
  g_wifi_connecting      = 0;
  g_reconnect_backoff_ms = 0;
  g_ui_dirty = 1;
  ESP32AT_ServerOpen(LISTEN_PORT);
  Video_Init(5001);
}

void ESP32AT_OnClientConnected(void){
  UART_OutString((uint8_t*)"CLIENT CONNECTED\r\n");
  LED_GreenOn();
  const char *hello = "Connected to TM4C WiFi Robot\r\n";
  ESP32AT_ClientSend((const uint8_t*)hello,(int)strlen(hello));
  if(!g_motors_locked && !g_motors_enabled) motors_enable();
  g_ui_dirty = 1;
}

void ESP32AT_OnClientDisconnected(void){
  UART_OutString((uint8_t*)"CLIENT DISCONNECTED\r\n");
  LED_GreenOff();
  LED_BlueOff();
  motors_stop_and_silence();
  g_motors_enabled = 0;
  MotorControl_SetEnableAllowed(0);
  g_last_cmd          = 0;
  g_rx_count          = 0;
  g_motion_timeout_ms = 0;
  g_led_blue_pulse_ms = 0;
  g_rx_escape_state   = 0;
  /* Flush all stale commands so nothing executes after disconnect */
  ESP32AT_FlushCmdRx();
  while(!cmdq_is_empty()) cmdq_pop();
  g_ui_dirty = 1;
}

void ESP32AT_OnVideoClientConnected(void)    { g_ui_dirty = 1; }
void ESP32AT_OnVideoClientDisconnected(void) { g_ui_dirty = 1; }

/* ===================================================================
 * Helpers
 * =================================================================== */

static void motors_stop_and_silence(void){
  Car_ProcessCommand('s');
  PWM_DisableOutputs();
  PWM_PinsToHiZ();
}

static void motors_enable(void){
  PWM_PinsToPWM();
  MotorPWM_Enable();
  g_motors_enabled = 1;
  MotorControl_SetEnableAllowed(1);
  UART_OutString((uint8_t*)"Motors enabled\r\n");
}

static void wifi_attempt_connect(void){
  if(g_wifi_connecting) return;
  UART_OutString((uint8_t*)"WiFi: attempting connect...\r\n");
  ESP32AT_WlanConnect(SSID_NAME,PASSKEY);
  g_wifi_connecting = 1;
  if(g_reconnect_backoff_ms==0) g_reconnect_backoff_ms=1000;
  g_reconnect_timer_ms = g_reconnect_backoff_ms;
  if(g_reconnect_attempts<255) g_reconnect_attempts++;
  g_ui_dirty = 1;
}

/* ===================================================================
 * Incoming byte processing
 * =================================================================== */

static void process_rx_byte(char c){
  if(c=='\r'||c=='\n') return;

  if(c=='\x1b'){ g_rx_escape_state=1; return; }
  if(g_rx_escape_state==1){ g_rx_escape_state=(c=='[')?2:0; return; }
  if(g_rx_escape_state==2){
    uint8_t mapped=0;
    switch(c){
      case 'A': mapped='F'; break;
      case 'B': mapped='B'; break;
      case 'C': mapped='R'; break;
      case 'D': mapped='L'; break;
      default:  mapped=0; break;
    }
    g_rx_escape_state=0;
    if(mapped==0) return;
    c=(char)mapped;
  }

  switch(c){
    case 'w': case 'W': c='F'; break;
    case 'a': case 'A': c='L'; break;
    case 'd':           c='R'; break;
    default: break;
  }

  if(c=='H'||c==' '){ c='s'; }

  if(c=='Q'||c=='q'){
    const char *bye="Bye\r\n";
    ESP32AT_ClientSend((const uint8_t*)bye,(int)strlen(bye));
    ESP32AT_ClientClose();
    return;
  }

  cmdq_push((uint8_t)c);
  g_rx_count++;
  UART_OutString((uint8_t*)"RX: ");
  UART_OutChar(c);
  UART_OutString((uint8_t*)"\r\n");
  g_last_cmd=c;
  g_ui_dirty=1;
}

/* ===================================================================
 * main
 * =================================================================== */

void Crash(uint32_t time){
  while(1){
    for(int i=time;i;i--){};
    LED_RedToggle();
  }
}

/* initClk: set system clock to 50 MHz via PLL (16 MHz crystal).
 * NOTE: UART0 baud divisors in UART0.c are calibrated for 50 MHz.
 * Was previously provided by CC3100 platform board.c. */
static void initClk(void){
  ROM_SysCtlClockSet(SYSCTL_SYSDIV_4 | SYSCTL_USE_PLL |
                     SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);
}

void HardFault_Handler(void){
  LED_GreenOff();
  LED_BlueOff();
  while(1){
    for(volatile int i=0;i<200000;i++){}
    LED_RedToggle();
  }
}

int main(void){
  initClk();
  UART_Init();
  LED_Init();
  ST7735_InitR(INITR_REDTAB);

  UART_OutString((uint8_t*)"WiFi WIPERITE Control (ESP32)\n\r");
  ST7735_OutString("WiFi WIPERITE (ESP32)\n\r");

  MotorControl_Init();
  SysTick_Init();

  /* Init ESP32 UART1 bridge (hardware only – WiFi connect happens after all init) */
  ESP32AT_Init();

  /* PCA9685 / writing arm / motor drawing skipped – not connected */
  // WritingArm_Init(PCA9685_I2C_ADDR_DEFAULT);
  // WritingArm_Home();
  // MotorDraw_Init();

  /* PF4 draw mode disabled while PCA9685 not connected */
  uint8_t pf4_held = 0;
  g_motors_locked=pf4_held;
  MotorControl_SetEnableAllowed(!g_motors_locked);

  /* Start WiFi now – all blocking init is done, main loop polling starts next */
  wifi_attempt_connect();

  /* --- WIRING DIAGNOSTIC (3 seconds) ----------------------------
   * Polls UART1 raw byte count. If it stays 0 the wire between
   * TM4C PB1 (RX) and ESP32 GPIO1 (TX) is not connected.
   * Expected wiring:  TM4C PB0 (TX) --> ESP32 GPIO3 (RX)
   *                   TM4C PB1 (RX) <-- ESP32 GPIO1 (TX)
   *                   GND <--> GND  (common ground REQUIRED)
   * --------------------------------------------------------------- */
  {
    UART_OutString((uint8_t*)"UART1 wiring test (3s)...\r\n");
    uint16_t prev = 0;
    for(uint32_t i = 0; i < 300; i++){          // 300 x 10ms = 3s
      ESP32AT_Poll();
      for(volatile uint32_t d=0;d<800000;d++){} // ~10ms at 50MHz
      uint16_t now = ESP32AT_GetRawBytesReceived();
      if(now != prev){
        UART_OutString((uint8_t*)"UART1 RX bytes: ");
        UART_OutUDec(now);
        UART_OutString((uint8_t*)"\r\n");
        prev = now;
      }
    }
    if(ESP32AT_GetRawBytesReceived() == 0){
      UART_OutString((uint8_t*)"!! UART1 RX = 0 bytes: check wiring PB1<-ESP32_GPIO1 and GND\r\n");
    } else {
      UART_OutString((uint8_t*)"UART1 RX OK\r\n");
    }
  }
  /* --- end wiring diagnostic ------------------------------------ */

  UART_OutString((uint8_t*)"Commands: F,B,L,R,H/space(stop),U,D,8,C,S,Z. WASD/arrows.\r\n");
  UART_OutString((uint8_t*)"Draw: ~ enter, A-Z/0-9, shapes, +/- scale, Q exit.\r\n");
  g_ui_dirty=1;

  while(1){
    /* Service ESP32 bridge */
    ESP32AT_Poll();

    /* Retry WiFi if not connected */
    if(!ESP32AT_IsConnected()||!ESP32AT_IsIPAcquired()){
      // Clear stuck connecting flag when backoff timer expires
      if(g_reconnect_timer_ms==0) g_wifi_connecting=0;
      if(g_reconnect_timer_ms==0&&!g_wifi_connecting){
        wifi_attempt_connect();
      }
    }

    /* Drain received bytes from command channel – only while client connected */
    {
      int avail = ESP32AT_ClientRecvAvail();
      if(avail > 0 && !ESP32AT_ClientConnected()){
        UART_OutString((uint8_t*)"!! DATA arrived but ClientConnected=0, avail=");
        UART_OutUDec((uint32_t)avail);
        UART_OutString((uint8_t*)"\r\n");
      }
      if(ESP32AT_ClientConnected()){
        while(avail-->0){
          int b=ESP32AT_ClientRecvByte();
          if(b>=0) process_rx_byte((char)b);
        }
      }
    }

    /* Cooperative sleep */
    if(g_reconnect_timer_ms){
      uint32_t step=(g_reconnect_timer_ms>10)?10:g_reconnect_timer_ms;
      delay_ms(step);
      g_reconnect_timer_ms-=step;
    } else {
      delay_ms(10);
    }

    /* Execute queued commands */
    for(int i=0;i<4&&!cmdq_is_empty();i++){
      uint8_t c=cmdq_pop();
      LED_BlueOn();
      g_led_blue_pulse_ms=50;

      Car_ProcessCommand((unsigned char)c);

      switch(c){
        case 'F': case 'f': case 'B': case 'b':
        case 'L': case 'l': case 'R': case 'r':
          g_motion_timeout_ms=MANUAL_MOTION_TIMEOUT_MS; break;
        case 'U': case 'u': case 'D': case 'd':
          g_motion_timeout_ms=SPEED_HOLD_TIMEOUT_MS; break;
        case 's':
          g_motion_timeout_ms=0; break;
        default: break;
      }
    }

    /* Motion watchdog */
    if(g_motion_timeout_ms){
      uint32_t dec=(g_motion_timeout_ms>10)?10:g_motion_timeout_ms;
      g_motion_timeout_ms-=dec;
      if(g_motion_timeout_ms==0){
        Car_ProcessCommand('s');
        g_last_cmd='s';
        LED_BlueOff();
        g_led_blue_pulse_ms=0;
        g_ui_dirty=1;
      }
    }

    /* Blue LED: stays on while motor is running; brief flash for other cmds */
    if(g_led_blue_pulse_ms){
      uint32_t dec2=(g_led_blue_pulse_ms>10)?10:g_led_blue_pulse_ms;
      g_led_blue_pulse_ms-=dec2;
      if(g_led_blue_pulse_ms==0 && g_motion_timeout_ms==0) LED_BlueOff();
    }

    /* UI refresh */
    if(g_ui_dirty){
      ui_render();
      g_ui_dirty=0;
    }

    /* Poll video server */
    Video_Poll();
  }
}

/* ---- UI renderer -------------------------------------------------- */
static void ui_render(void){
  ST7735_FillScreen(ST7735_BLACK);
  ST7735_SetTextColor(ST7735_WHITE);
  ST7735_SetCursor(0,0);
  ST7735_OutString("WIPERITE (ESP32)");

  ST7735_SetCursor(0,2);
  if(ESP32AT_IsConnected()){
    ST7735_OutString("WiFi: Connected");
  } else {
    ST7735_OutString("WiFi: Disconnected");
    ST7735_SetCursor(0,3);
    ST7735_OutString("rc="); ST7735_OutUDec(ESP32AT_GetLastDisconnectReason());
  }

  ST7735_SetCursor(0,4);
  if(ESP32AT_IsIPAcquired()){
    ST7735_OutString("IP: ");
    ST7735_OutString((char*)ESP32AT_GetIP());
  } else {
    ST7735_OutString("IP: -");
  }

  ST7735_SetCursor(0,6);
  ST7735_OutString("Server: TCP 5000");

  ST7735_SetCursor(0,7);
  if(ESP32AT_ClientConnected()){ ST7735_OutString("Client: Connected"); }
  else { ST7735_OutString("Client: None"); }

  ST7735_SetCursor(0,8);
  ST7735_OutString("GW: ");
  if(ESP32AT_IsIPAcquired()){ ST7735_OutString((char*)ESP32AT_GetGW()); }
  else { ST7735_OutString("-"); }

  if(!ESP32AT_IsConnected()||!ESP32AT_IsIPAcquired()){
    ST7735_SetCursor(0,10);
    ST7735_OutString("Retry in: ");
    ST7735_OutUDec(g_reconnect_timer_ms);
    ST7735_OutString(" ms");
    ST7735_SetCursor(0,11);
    ST7735_OutString("Attempts: ");
    ST7735_OutUDec(g_reconnect_attempts);
  }

  ST7735_SetCursor(0,13);
  ST7735_OutString("Last CMD: ");
  if(ESP32AT_ClientConnected()&&g_last_cmd){ ST7735_OutChar(g_last_cmd); }
  else { ST7735_OutString("-"); }

  ST7735_SetCursor(0,14);
  ST7735_OutString("RX: ");
  ST7735_OutUDec(g_rx_count);
}
