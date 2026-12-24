/* uLink node port for the PY32F003. See ulink_py32.h */
#if !defined(ARDUINO) /* sketches compile every source in the tree */
#include "ulink_py32.h"

#include <string.h>

#define I2C_AF 12u /* PA2 / PA3 */

static struct {
	ulink_node_t *node;
	GPIO_TypeDef *port;
	uint32_t pin;
	uint32_t mhz;

	uint8_t rx[ULINK_MAX_REQ];
	uint8_t rx_len;
	bool rx_over;
	bool rx_gc;
	bool sending;
	const uint8_t *tx;
	uint8_t tx_len;
	uint8_t tx_i;

	uint32_t tick_last;
	uint32_t tick_rest;
	uint32_t us;
} s;

/* ---- time: SysTick runs freely over 24 bits, no interrupt ---- */

uint32_t ulink_py32_micros(void)
{
	uint32_t us;
	ULINK_CRITICAL_BEGIN();
	uint32_t now = SysTick->VAL; /* counts down */
	uint32_t t = s.tick_rest + ((s.tick_last - now) & 0xFFFFFFu);
	s.tick_last = now;
	s.us += t / s.mhz;
	s.tick_rest = t % s.mhz;
	us = s.us;
	ULINK_CRITICAL_END();
	return us;
}

/* ---- target HAL ---- */

static void set_address(void *ctx, uint8_t addr)
{
	(void)ctx;
	I2C1->OAR1 = (uint32_t)addr << 1;
}

/* the pin is an open-drain output while its role is IRQ, so this is one atomic write */
static void irq(void *ctx, bool asserted)
{
	(void)ctx;
	s.port->BSRR = asserted ? 1u << (s.pin + 16) : 1u << s.pin;
}

static uint32_t hal_micros(void *ctx)
{
	(void)ctx;
	return ulink_py32_micros();
}

static void reset(void *ctx, bool to_bootloader)
{
	(void)ctx;
	(void)to_bootloader; /* no bootloader for this part yet */
	NVIC_SystemReset();
}

static void line(void *ctx, uint8_t mode)
{
	(void)ctx;
	uint32_t bit = 1u << s.pin;
	uint32_t moder = s.port->MODER & ~(3u << (s.pin * 2));
	EXTI->IMR &= ~bit;
	s.port->BSRR = bit; /* released */
	s.port->MODER = mode == ULINK_LINE_IRQ ? moder | (1u << (s.pin * 2)) : moder;
	if (mode == ULINK_LINE_SYNC) {
		EXTI->PR = bit;
		EXTI->IMR |= bit;
	}
}

/* persist_address: NULL, the brain assigns the address again after a power cycle */
static const ulink_target_hal_t hal = { set_address, irq, hal_micros, NULL, reset, line };

/* ---- setup ---- */

static void setup_line(void)
{
	uint32_t p2 = s.pin * 2, bit = 1u << s.pin;
	uint32_t port = s.port == GPIOA ? 0 : s.port == GPIOB ? 1 : 2;
	uint32_t sh = (s.pin & 3) * 8;
	IRQn_Type vec = s.pin < 2 ? EXTI0_1_IRQn : s.pin < 4 ? EXTI2_3_IRQn : EXTI4_15_IRQn;

	s.port->BSRR = bit;
	s.port->MODER &= ~(3u << p2); /* input: never driven before the brain says so */
	s.port->PUPDR &= ~(3u << p2); /* the brain has the pull-up */
	s.port->OTYPER |= bit;
	EXTI->IMR &= ~bit;
	EXTI->EXTICR[s.pin >> 2] = (EXTI->EXTICR[s.pin >> 2] & ~(3u << sh)) | (port << sh);
	EXTI->FTSR &= ~bit;
	EXTI->RTSR |= bit;
	NVIC_SetPriority(vec, 0); /* SYNC comes before everything, I2C included */
	NVIC_EnableIRQ(vec);
}

static void setup_i2c(void)
{
	GPIOA->OTYPER |= 3u << 2;
	GPIOA->PUPDR &= ~(0xFu << 4);
	GPIOA->OSPEEDR |= 0xFu << 4;
	GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFFu << 8)) | (I2C_AF << 8) | (I2C_AF << 12);
	GPIOA->MODER = (GPIOA->MODER & ~(0xFu << 4)) | (0xAu << 4);

	RCC->APBRSTR1 |= RCC_APBRSTR1_I2CRST;
	RCC->APBRSTR1 &= ~RCC_APBRSTR1_I2CRST;
	I2C1->CR2 = s.mhz | I2C_CR2_ITERREN | I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN;
}

bool ulink_py32_begin(ulink_node_t *n, GPIO_TypeDef *line_port, uint8_t line_pin, ulink_identity_t *id,
                      const ulink_contract_t *contract)
{
	memset(&s, 0, sizeof(s));
	s.node = n;
	s.port = line_port;
	s.pin = line_pin;
	SystemCoreClockUpdate();
	s.mhz = SystemCoreClock / 1000000u;

	RCC->IOPENR |= RCC_IOPENR_GPIOAEN | (line_port == GPIOA ? 0 : line_port == GPIOB ? RCC_IOPENR_GPIOBEN : RCC_IOPENR_GPIOFEN);
	RCC->APBENR1 |= RCC_APBENR1_I2CEN;
	SysTick->LOAD = 0xFFFFFFu;
	SysTick->VAL = 0;
	SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

	setup_line();
	setup_i2c();
	memcpy(id->uid, (const void *)UID_BASE, sizeof(id->uid));
	if (!ulink_node_init(n, &hal, NULL, id, contract, 0)) /* sets the address */
		return false;

	I2C1->CR1 = I2C_CR1_PE | I2C_CR1_ENGC; /* clock stretching stays on */
	I2C1->CR1 |= I2C_CR1_ACK;              /* only sticks once PE is set */
	NVIC_SetPriority(I2C1_IRQn, 1);
	NVIC_EnableIRQ(I2C1_IRQn);
	return true;
}

void ulink_py32_poll(ulink_node_t *n)
{
	ulink_py32_micros();
	ulink_node_poll(n);
}

/* ---- interrupts ---- */

void ulink_py32_line_isr(void)
{
	uint32_t bit = 1u << s.pin;
	if (!(EXTI->PR & bit))
		return;
	EXTI->PR = bit;
	ulink_node_sync(s.node);
}

static void request_done(void)
{
	if (s.rx_len && !s.rx_over)
		ulink_node_on_receive(s.node, s.rx_gc, s.rx, s.rx_len);
	s.rx_len = 0;
	s.rx_over = false;
}

/* SCL is held low from the address match until this ISR has read SR2, and in a read until the
 * first byte is in DR: the master waits while the request is processed, never the opposite */
void ulink_py32_i2c_isr(void)
{
	uint32_t sr1 = I2C1->SR1;

	if (sr1 & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR)) {
		/* AF is how every read ends: the master NACKs the last byte */
		if (sr1 & ~I2C_SR1_AF & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR))
			s.rx_over = true; /* damaged request: dropped, the host retries */
		I2C1->SR1 = ~(sr1 & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR));
		s.sending = false;
	}

	/* bytes still waiting belong to the request before a STOP or a repeated START */
	while (sr1 & I2C_SR1_RXNE) {
		uint8_t b = (uint8_t)I2C1->DR;
		if (s.rx_len < sizeof(s.rx))
			s.rx[s.rx_len++] = b;
		else
			s.rx_over = true;
		sr1 = I2C1->SR1;
	}

	if (sr1 & I2C_SR1_STOPF) {
		I2C1->CR1 |= I2C_CR1_PE; /* read SR1 + write CR1 clears it */
		request_done();
	}

	if (sr1 & I2C_SR1_ADDR) {
		uint32_t sr2 = I2C1->SR2; /* clears ADDR */
		request_done();
		s.rx_gc = (sr2 & I2C_SR2_GENCALL) != 0;
		s.sending = (sr2 & I2C_SR2_TRA) != 0;
		if (!s.sending)
			return;
		s.tx_len = ulink_node_response(s.node, &s.tx);
		s.tx_i = 0;
		sr1 |= I2C_SR1_TXE;
	}

	/* not SR2 to tell the direction: reading it here could clear an address match unseen */
	if (s.sending && (sr1 & I2C_SR1_TXE))
		I2C1->DR = s.tx_i < s.tx_len ? s.tx[s.tx_i++] : 0xFF;
}

#endif /* !ARDUINO */
