/* Host model of the PY32F003 registers that hal/py32 uses. The I2C part follows the slave
 * behaviour of the STM32F1 style peripheral as its reference manual describes it: it can find
 * mistakes in the port's logic, not differences between the manual and the silicon. */
#ifndef PY32_MODEL_H
#define PY32_MODEL_H
#include <stdint.h>
#include <stddef.h>

struct Reg {
	uint32_t v = 0;
	void (*wr)(Reg &, uint32_t) = nullptr;
	uint32_t (*rd)(Reg &) = nullptr;
	operator uint32_t() { return rd ? rd(*this) : v; }
	Reg &operator=(uint32_t x) { if (wr) wr(*this, x); else v = x; return *this; }
	Reg &operator|=(uint32_t x) { return *this = (uint32_t)*this | x; }
	Reg &operator&=(uint32_t x) { return *this = (uint32_t)*this & x; }
};
struct GPIO_TypeDef { Reg MODER, OTYPER, OSPEEDR, PUPDR, ODR, BSRR, AFR[2]; };
struct I2C_TypeDef { Reg CR1, CR2, OAR1, DR, SR1, SR2; };
struct EXTI_TypeDef { Reg RTSR, FTSR, PR, EXTICR[3], IMR; };
struct RCC_TypeDef { Reg IOPENR, APBENR1, APBRSTR1; };
struct SysTick_Type { Reg CTRL, LOAD, VAL; };
extern GPIO_TypeDef gpioa, gpiob, gpiof;
extern I2C_TypeDef i2c1;
extern EXTI_TypeDef exti;
extern RCC_TypeDef rcc;
extern SysTick_Type systick;
extern uint8_t chip_uid[16];
extern uint32_t SystemCoreClock;
#define GPIOA (&gpioa)
#define GPIOB (&gpiob)
#define GPIOF (&gpiof)
#define I2C1 (&i2c1)
#define EXTI (&exti)
#define RCC (&rcc)
#define SysTick (&systick)
#define UID_BASE chip_uid

#define I2C_CR1_PE 0x0001u
#define I2C_CR1_ENGC 0x0040u
#define I2C_CR1_ACK 0x0400u
#define I2C_CR2_ITERREN 0x0100u
#define I2C_CR2_ITEVTEN 0x0200u
#define I2C_CR2_ITBUFEN 0x0400u
#define I2C_SR1_ADDR 0x0002u
#define I2C_SR1_BTF 0x0004u
#define I2C_SR1_STOPF 0x0010u
#define I2C_SR1_RXNE 0x0040u
#define I2C_SR1_TXE 0x0080u
#define I2C_SR1_BERR 0x0100u
#define I2C_SR1_ARLO 0x0200u
#define I2C_SR1_AF 0x0400u
#define I2C_SR1_OVR 0x0800u
#define I2C_SR2_TRA 0x0004u
#define I2C_SR2_GENCALL 0x0010u
#define RCC_IOPENR_GPIOAEN 1u
#define RCC_IOPENR_GPIOBEN 2u
#define RCC_IOPENR_GPIOFEN 32u
#define RCC_APBENR1_I2CEN 0x200000u
#define RCC_APBRSTR1_I2CRST 0x200000u
#define SysTick_CTRL_CLKSOURCE_Msk 4u
#define SysTick_CTRL_ENABLE_Msk 1u

enum IRQn_Type { EXTI0_1_IRQn = 5, EXTI2_3_IRQn, EXTI4_15_IRQn, I2C1_IRQn = 23 };
extern int nvic_prio[32];
static inline void NVIC_SetPriority(IRQn_Type i, uint32_t p) { nvic_prio[i] = (int)p; }
static inline void NVIC_EnableIRQ(IRQn_Type) {}
static inline void NVIC_SystemReset() {}
static inline void SystemCoreClockUpdate() {}
static inline uint32_t __get_PRIMASK() { return 0; }
static inline void __set_PRIMASK(uint32_t) {}
static inline void __disable_irq() {}
#endif
