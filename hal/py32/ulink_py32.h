/*
 * uLink node port for the PY32F003, straight on the CMSIS registers (no vendor HAL needed).
 *
 * STATUS: compiles for the PY32F003x8, never run on hardware. The first board must check:
 * replies at 400 kHz with clock stretching, the general call, and SYNC while the bus is busy.
 *
 * Uses: I2C1 on PA2 (SDA) / PA3 (SCL), one GPIO + its EXTI line for bus pin 3 (IRQ or SYNC,
 * the brain decides), and SysTick as a free running counter. Nothing else is touched.
 *
 * Build every uLink source with this header, so the critical sections are real:
 *     arm-none-eabi-gcc ... -DPY32F003x8 -include hal/py32/ulink_py32.h -Isrc
 *
 *     static ulink_node_t node;
 *     void I2C1_IRQHandler(void)     { ulink_py32_i2c_isr(); }
 *     void EXTI4_15_IRQHandler(void) { ulink_py32_line_isr(); }   // the vector of your pin
 *
 *     int main(void) {
 *         // system clock (8 MHz or more) and your outputs first, then:
 *         ulink_identity_t id = { .hw_rev = 1, .fw_minor = 1 };
 *         ulink_py32_begin(&node, GPIOB, 6, &id, &LINK_GATE16);   // modules/gate16.h; fills id.uid
 *         ulink_node_set_callbacks(&node, on_write, on_sync, NULL);
 *         for (;;) ulink_py32_poll(&node);                        // plus your own work
 *     }
 */
#ifndef ULINK_PY32_H
#define ULINK_PY32_H

#include "py32f0xx.h"

/* restores the previous state, so it is safe inside ISRs and nested */
#ifndef ULINK_CRITICAL_BEGIN
#define ULINK_CRITICAL_BEGIN() { uint32_t ulink_primask_ = __get_PRIMASK(); __disable_irq()
#define ULINK_CRITICAL_END()   __set_PRIMASK(ulink_primask_); }
#endif

#include "ulink_node.h"

#ifdef __cplusplus
extern "C" {
#endif

/* pins, I2C, SysTick and interrupts, then ulink_node_init(), whose result it returns (false: bad
 * parameter table). Set callbacks right after it. line_port, line_pin: the GPIO on bus pin 3 */
bool ulink_py32_begin(ulink_node_t *n, GPIO_TypeDef *line_port, uint8_t line_pin, ulink_identity_t *id,
                      const ulink_contract_t *contract);

void ulink_py32_i2c_isr(void);
void ulink_py32_line_isr(void);

/* microseconds. Must be called at least every 0.3 s to keep counting: ulink_py32_poll() or
 * any traffic does it */
uint32_t ulink_py32_micros(void);

/* ulink_node_poll() plus the time keeping. Call it from the main loop */
void ulink_py32_poll(ulink_node_t *n);

#ifdef __cplusplus
}
#endif

#endif /* ULINK_PY32_H */
