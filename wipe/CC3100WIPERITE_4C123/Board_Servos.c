#include "Board_Servos.h"
#include "writing_arm.h"
#include "PCA9685.h"
#include "UART0.h"

static int s_enabled = 0;
static uint8_t s_addr = PCA9685_I2C_ADDR_DEFAULT;

int Board_Servos_Init(void){
    // Initialize writing arm subsystem which handles I2C and PCA9685 init
    WritingArm_Init(s_addr);
    // Put PCA9685 to sleep so outputs are inert until explicitly enabled
    PCA9685_sleep(s_addr);
    s_enabled = 0;
    UART_OutString((uint8_t*)"Board_Servos: initialized (sleeping)\r\n");
    return 0;
}

void Board_Servos_Enable(void){
    if(s_enabled) return;
    PCA9685_wakeup(s_addr);
    // Give oscillator time, then home
    WritingArm_Home();
    s_enabled = 1;
    UART_OutString((uint8_t*)"Board_Servos: enabled\r\n");
}

void Board_Servos_Disable(void){
    if(!s_enabled) {
        // Still ensure sleep
        PCA9685_sleep(s_addr);
        return;
    }
    // Stop and sleep the PCA9685 to disable outputs
    PCA9685_sleep(s_addr);
    s_enabled = 0;
    UART_OutString((uint8_t*)"Board_Servos: disabled\r\n");
}

int Board_Servos_IsEnabled(void){ return s_enabled; }
