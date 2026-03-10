// SysTick.h
// Runs on TM4C123
// By Dr. Min He
// December 10th, 2018
 
#include <stdint.h>

// The MCU core clock is 16 MHz.
// At 16 MHz, 1ms corresponds to 16,000 cycles.
#define T1ms                             16000U   // Systick reload value to generate 1ms delay at 16 MHz
// Keep ONE_SEC expressed in terms of T1ms so timing scales automatically.
#define ONE_SEC                      100*T1ms     //systick reload value for 0.5s

// Time delay using busy wait.
void SysTick_Wait(uint32_t delay);
void SysTick_Init(void);