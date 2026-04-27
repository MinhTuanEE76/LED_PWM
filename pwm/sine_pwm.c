#include "sine_pwm.h"

/* pre-computed sine values scaled to [83, 917] matching PWM_MAX = 999 */
static const uint16_t sin_table[LUT_SIZE] = {
    500,524,547,571,593,616,638,659,680,700,
    720,738,756,773,789,804,819,832,845,856,
    867,876,885,892,899,904,909,912,915,916,
    917,916,915,912,909,904,899,892,885,876,
    867,856,845,832,819,804,789,773,756,738,
    720,700,680,659,638,616,593,571,547,524,
    500,476,453,429,407,384,362,341,320,300,
    280,262,244,227,211,196,181,168,155,144,
    133,124,115,108,101, 96, 91, 88, 85, 84,
     83, 84, 85, 88, 91, 96,101,108,115,124,
    133,144,155,168,181,196,211,227,244,262,
    280,300,320,341,362,384,407,429,453,476
};

/* output buffer: interleaved {CCR1, CCR2, CCR3} per sample, fed to DMA */
static uint16_t pwm_dma_buf[DMA_BUF_LEN];

/*
 * LUT_Interp — linear interpolation between two adjacent LUT entries.
 * phase: Q16.16 fixed-point, range [0, LUT_SIZE << 16).
 * Returns interpolated PWM compare value.
 */
static uint16_t LUT_Interp(uint32_t phase)
{
    uint16_t idx  =  phase >> 16;               /* integer part: LUT index */
    uint16_t frac = (phase & 0xFFFF) >> 8;      /* 8-bit fraction between two entries */
    uint16_t next = (idx + 1) % LUT_SIZE;       /* wrap index at table boundary */
    int32_t  diff = (int32_t)sin_table[next] - sin_table[idx];
    return (uint16_t)(sin_table[idx] + ((diff * frac) >> 8));
}

/*
 * PWM_Buffer_Generate — fill pwm_dma_buf with OUT_SAMPLES sets of {CCR1, CCR2, CCR3}.
 * Three channels are evenly phase-shifted by 120° (phase120 = PHASE_MAX/3).
 * SINE_SPEED controls how many complete sine cycles fit in one buffer pass.
 */
void PWM_Buffer_Generate(void)
{
    const uint32_t PHASE_MAX  = (uint32_t)LUT_SIZE << 16;          /* full cycle in Q16 = 7 864 320 */
    const uint32_t phase_step = (uint32_t)(
        ((uint64_t)PHASE_MAX * SINE_SPEED) / OUT_SAMPLES );         /* phase advance per sample */
    const uint32_t phase120 = PHASE_MAX / 3;                        /* 120° offset for LED B */
    const uint32_t phase240 = (PHASE_MAX * 2) / 3;                  /* 240° offset for LED C */
    uint32_t phase = 0;

    for (uint16_t i = 0; i < OUT_SAMPLES; i++)
    {
        uint32_t pa = phase;
        uint32_t pb = (phase + phase120) % PHASE_MAX;
        uint32_t pc = (phase + phase240) % PHASE_MAX;

        pwm_dma_buf[3*i + 0] = LUT_Interp(pa);   /* CCR1 - LED A */
        pwm_dma_buf[3*i + 1] = LUT_Interp(pb);   /* CCR2 - LED B, 120° behind A */
        pwm_dma_buf[3*i + 2] = LUT_Interp(pc);   /* CCR3 - LED C, 240° behind A */

        phase += phase_step;
        if (phase >= PHASE_MAX)
            phase -= PHASE_MAX;                   /* wrap without modulo */
    }
}

/*
 * PWM_DMA_Start — generate buffer then launch DMA burst mode.
 * TIM_DMA_UPDATE: DMA transfer triggered on every timer update event.
 * TIM_DMABURSTLENGTH_3TRANSFERS: each trigger writes CCR1, CCR2, CCR3 in one burst.
 * DMA runs in circular mode so the buffer loops automatically without CPU involvement.
 */
void PWM_DMA_Start(void)
{
    PWM_Buffer_Generate();

    /* enable CCR preload to prevent glitches during mid-cycle register updates */
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim3, TIM_CHANNEL_1);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim3, TIM_CHANNEL_2);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim3, TIM_CHANNEL_3);

    /* force an update event to latch preloaded values before DMA starts */
    htim3.Instance->EGR = TIM_EGR_UG;

    HAL_TIM_DMABurst_MultiWriteStart(
        &htim3,
        TIM_DMABASE_CCR1,             /* destination: start from CCR1 register */
        TIM_DMA_UPDATE,               /* trigger: timer update event */
        (uint32_t *)pwm_dma_buf,      /* source: interleaved CCR buffer */
        TIM_DMABURSTLENGTH_3TRANSFERS,/* 3 words per burst (CCR1, CCR2, CCR3) */
        DMA_BUF_LEN                   /* total transfers = OUT_SAMPLES * 3 */
    );

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
}
