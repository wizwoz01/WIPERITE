/*
 * video.c  -  WIPERITE video frame receiver (ESP32-WROOM edition)
 *
 * Listens on TCP port 5001.  The ESP32 bridge relays incoming bytes as
 * VIDEO_DATA:<len>,<bytes> messages which esp32at.c deposits into the
 * video RX ring buffer.  We drain that buffer here.
 *
 * Frame wire format (sent by the PC-side Python script):
 *   Header: 'V','F', w_hi, w_lo, h_hi, h_lo   (6 bytes)
 *   Body:   width * height * 2 bytes of RGB565 row-major data
 */

#include <stdint.h>
#include <string.h>
#include "ST7735.h"
#include "video.h"
#include "UART0.h"
#include "LED.h"
#include "esp32at.h"

/* Protocol constants */
#define VIDEO_HDR0  'V'
#define VIDEO_HDR1  'F'

/* Frame parsing state */
static uint8_t  hdr[6];
static int      hdr_idx           = 0;
static uint16_t frame_w           = 0;
static uint16_t frame_h           = 0;
static uint32_t pixels_remaining  = 0;
static uint16_t row_y             = 0;
static uint16_t row_bytes_expected= 0;
static uint16_t row_bytes_read    = 0;
static uint8_t  rowbuf[ST7735_TFTWIDTH * 2];

static void video_reset_frame(void){
  hdr_idx=0; frame_w=0; frame_h=0; pixels_remaining=0; row_y=0;
  row_bytes_expected=0; row_bytes_read=0;
}

/* Called from ESP32AT_OnIPAcquired via main.c */
void Video_Init(uint16_t vport){
  ESP32AT_VideoOpen(vport ? vport : 5001);
  UART_OutString((uint8_t*)"Video: server requested on port ");
  UART_OutUDec(vport);
  UART_OutString((uint8_t*)"\r\n");
  video_reset_frame();
}

/* Called from main loop - non-blocking */
void Video_Poll(void){
  /* Nothing to do if no video client */
  if(!ESP32AT_VideoClientConnected()) return;

  /* Drain bytes from video RX ring buffer */
  while(ESP32AT_VideoRecvAvail() > 0){
    int b = ESP32AT_VideoRecvByte();
    if(b < 0) break;
    uint8_t byte = (uint8_t)b;

    /* --- Header accumulation --- */
    if(hdr_idx < 6){
      hdr[hdr_idx++] = byte;
      if(hdr_idx == 6){
        if(hdr[0]!=VIDEO_HDR0||hdr[1]!=VIDEO_HDR1){
          UART_OutString((uint8_t*)"Video: bad header magic\r\n");
          video_reset_frame();
          return;
        }
        frame_w = ((uint16_t)hdr[2]<<8)|hdr[3];
        frame_h = ((uint16_t)hdr[4]<<8)|hdr[5];
        if(frame_w==0||frame_h==0||frame_w>ST7735_TFTWIDTH||frame_h>ST7735_TFTHEIGHT){
          UART_OutString((uint8_t*)"Video: invalid WxH\r\n");
          video_reset_frame();
          return;
        }
        pixels_remaining  = (uint32_t)frame_w*(uint32_t)frame_h*2u;
        row_y             = 0;
        row_bytes_expected= frame_w*2u;
        row_bytes_read    = 0;
      }
      continue;
    }

    /* --- Pixel data accumulation --- */
    if(pixels_remaining == 0){
      /* Stale byte after frame complete - reset for next frame */
      video_reset_frame();
      hdr[0] = byte; hdr_idx = 1;
      continue;
    }

    rowbuf[row_bytes_read++] = byte;
    pixels_remaining--;

    /* Row complete? */
    if(row_bytes_read == row_bytes_expected){
      ST7735_BlitRGB565(0, row_y, frame_w, 1, rowbuf);
      row_y++;
      row_bytes_read = 0;
      if(row_y >= frame_h){
        /* Full frame rendered */
        video_reset_frame();
      }
    }
  }
}
