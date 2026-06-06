#ifndef WS2812_H
#define WS2812_H

/* WS2812 single-LED driver
 * Data pin : PC8 (TIM8_CH3, AF_PP)
 * DMA      : DMA2 Channel 1 (TIM8_CH3 request)
 * Clock    : 8 MHz HSI
 *            ARR=9 → 800 kHz PWM (1.25 µs/bit)
 *            T0H=3 ticks ≈ 375 ns, T1H=7 ticks ≈ 875 ns
 *
 * Call ws2812_init() once in main() AFTER MX_TIM8_Init().
 * Note: ws2812_init() reconfigures TIM8 period to 9 (800 kHz).
 *       TIM8_CH3 is reserved for WS2812; other channels are unaffected.
 */

void ws2812_init(void);

void ws2812_show_red(void);
void ws2812_show_green(void);
void ws2812_show_yellow(void);
void ws2812_show_blue(void);

#endif /* WS2812_H */
