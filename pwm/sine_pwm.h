#ifndef SINE_PWM_H
#define SINE_PWM_H

#include "main.h"

/* ===== CONFIG ===== */
#define LUT_SIZE        120U                    /* number of points in sine lookup table */
#define OUT_SAMPLES     1200U                    /* number of sample sets written per DMA cycle */
#define PWM_CH          3U                      /* number of PWM channels (LED A, B, C) */
#define DMA_BUF_LEN     (OUT_SAMPLES * PWM_CH) /* total DMA buffer length*/
#define SINE_SPEED      1U                      /* sine wave cycles per buffer (1 = slowest) */

/* hardware handles defined in main.c */
extern TIM_HandleTypeDef  htim3;
extern DMA_HandleTypeDef  hdma_tim3_ch4_up;

void PWM_Buffer_Generate(void);  /* fill DMA buffer with 3-phase sine values */
void PWM_DMA_Start(void);        /* start PWM output via DMA burst mode */

#endif /* SINE_PWM_H */
