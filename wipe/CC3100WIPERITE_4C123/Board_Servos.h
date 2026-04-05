#ifndef BOARD_SERVOS_H_
#define BOARD_SERVOS_H_

#include <stdint.h>

// Initialize servo subsystem (I2C + PCA9685). Leaves servos disabled (sleep).
// Returns 0 on success, negative on error.
int Board_Servos_Init(void);

// Enable or disable servo outputs. When enabling, the driver wakes the PCA9685
// and homes the arm. When disabling, PCA9685 is put to sleep to leave outputs off.
void Board_Servos_Enable(void);
void Board_Servos_Disable(void);

// Query state
int Board_Servos_IsEnabled(void);

#endif // BOARD_SERVOS_H_
