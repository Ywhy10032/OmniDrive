#include "ws2812.h"
#include "stm32f1xx_hal.h"
#include "tim.h"

/* ── Timing constants at 8 MHz HSI ─────────────────────────────────────────
 * ARR  = 9  →  period = 10 ticks = 1.25 µs (800 kHz)
 * T0H  = 3 ticks ≈ 375 ns  (WS2812 spec: 350 ns ±150 ns)
 * T1H  = 7 ticks ≈ 875 ns  (WS2812 spec: 900 ns ±150 ns)
 * RST  = 50 zero-duty periods = 62.5 µs  (spec: >50 µs)
 * ───────────────────────────────────────────────────────────────────────── */
#define WS2812_ARR      9U
#define WS2812_T0H      3U
#define WS2812_T1H      7U
#define WS2812_BITS     24U
#define WS2812_RST      50U
#define WS2812_BUF_LEN  (WS2812_BITS + WS2812_RST)

extern TIM_HandleTypeDef htim8;

static DMA_HandleTypeDef hdma_ws2812;
static uint16_t          dma_buf[WS2812_BUF_LEN];

/* ── Initialisation ──────────────────────────────────────────────────────── */

void ws2812_init(void)
{
    /* Reconfigure TIM8 period for WS2812 800 kHz.
     * PC8 (TIM8_CH3) is already set to AF_PP by MX_TIM8_Init. */
    htim8.Init.Prescaler = 0;
    htim8.Init.Period    = WS2812_ARR;
    HAL_TIM_PWM_Init(&htim8);

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode       = TIM_OCMODE_PWM1;
    oc.Pulse        = 0;
    oc.OCPolarity   = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode   = TIM_OCFAST_DISABLE;
    oc.OCIdleState  = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    HAL_TIM_PWM_ConfigChannel(&htim8, &oc, TIM_CHANNEL_3);

    /* DMA2 Channel 1 → TIM8_CH3 request, half-word M→P */
    __HAL_RCC_DMA2_CLK_ENABLE();

    hdma_ws2812.Instance                 = DMA2_Channel1;
    hdma_ws2812.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_ws2812.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_ws2812.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_ws2812.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_ws2812.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_ws2812.Init.Mode                = DMA_NORMAL;
    hdma_ws2812.Init.Priority            = DMA_PRIORITY_HIGH;
    HAL_DMA_Init(&hdma_ws2812);

    __HAL_LINKDMA(&htim8, hdma[TIM_DMA_ID_CC3], hdma_ws2812);
}

/* ── Internal send ───────────────────────────────────────────────────────── */

static void ws2812_send(uint8_t r, uint8_t g, uint8_t b)
{
    /* WS2812 colour order: G → R → B, MSB first */
    uint32_t grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | (uint32_t)b;

    for (uint32_t i = 0; i < WS2812_BITS; i++) {
        dma_buf[i] = (grb & (1u << (23u - i))) ? WS2812_T1H : WS2812_T0H;
    }
    for (uint32_t i = WS2812_BITS; i < WS2812_BUF_LEN; i++) {
        dma_buf[i] = 0;   /* reset: output stays low */
    }

    /* Start DMA (polled, no IRQ required) */
    HAL_DMA_Start(&hdma_ws2812,
                  (uint32_t)dma_buf,
                  (uint32_t)&htim8.Instance->CCR3,
                  WS2812_BUF_LEN);

    /* Enable CC3 DMA request, output channel, MOE, and timer */
    __HAL_TIM_ENABLE_DMA(&htim8, TIM_DMA_CC3);
    htim8.Instance->CCER |= TIM_CCER_CC3E;
    htim8.Instance->BDTR |= TIM_BDTR_MOE;
    htim8.Instance->CR1  |= TIM_CR1_CEN;

    /* Poll DMA2 Channel 1 transfer-complete flag */
    while (!(DMA2->ISR & DMA_ISR_TCIF1));
    DMA2->IFCR = DMA_IFCR_CTCIF1;

    /* Stop: disable timer, output, and DMA request */
    htim8.Instance->CR1  &= ~TIM_CR1_CEN;
    htim8.Instance->BDTR &= ~TIM_BDTR_MOE;
    htim8.Instance->CCER &= ~TIM_CCER_CC3E;
    __HAL_TIM_DISABLE_DMA(&htim8, TIM_DMA_CC3);
    HAL_DMA_Abort(&hdma_ws2812);
}

/* ── Public colour functions ─────────────────────────────────────────────── */

void ws2812_show_red(void)    { ws2812_send(255,   0,   0); }
void ws2812_show_green(void)  { ws2812_send(  0, 255,   0); }
void ws2812_show_yellow(void) { ws2812_send(255, 255,   0); }
void ws2812_show_blue(void)   { ws2812_send(  0,   0, 255); }
