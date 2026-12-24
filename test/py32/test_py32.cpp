/* The real uLink host talking to hal/py32 through a model of the I2C peripheral. The interrupt
 * is delayed at random, as if other interrupts were running, wherever the hardware allows it. */
#if !defined(ARDUINO) /* sketches compile every source in the tree */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ulink_host.h"

GPIO_TypeDef gpioa, gpiob, gpiof;
I2C_TypeDef i2c1;
EXTI_TypeDef exti;
RCC_TypeDef rcc;
SysTick_Type systick;
uint32_t SystemCoreClock = 24000000;
uint8_t chip_uid[16] = { 9, 8, 7, 6, 5, 4, 3, 2, 1, 11, 12, 13 };
int nvic_prio[32];

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("  FAIL line %d: %s\n", __LINE__, #c); } } while (0)

/* ---- the peripheral ---- */
static uint64_t now_us;
static uint32_t sr1, sr2, dr, shift;
static bool shift_full, addr_seen, stop_seen, dr_written, storm;
static const uint32_t ERR = I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR;

static uint32_t rd_sr1(Reg &)
{
	addr_seen = sr1 & I2C_SR1_ADDR;
	stop_seen = sr1 & I2C_SR1_STOPF;
	return sr1;
}
static void wr_sr1(Reg &, uint32_t v) { sr1 &= v | ~ERR; }
static uint32_t rd_sr2(Reg &)
{
	uint32_t v = sr2;
	if (addr_seen) {
		sr1 &= ~I2C_SR1_ADDR;
		addr_seen = false;
		if (sr2 & I2C_SR2_TRA)
			sr1 |= I2C_SR1_TXE;
	}
	return v;
}
static uint32_t rd_dr(Reg &)
{
	uint32_t v = dr;
	sr1 &= ~(I2C_SR1_RXNE | I2C_SR1_BTF);
	if (shift_full) {
		dr = shift;
		shift_full = false;
		sr1 |= I2C_SR1_RXNE;
	}
	return v;
}
static void wr_dr(Reg &, uint32_t v)
{
	dr = v;
	dr_written = true;
	sr1 &= ~I2C_SR1_TXE;
}
static void wr_cr1(Reg &r, uint32_t v)
{
	if (!((r.v & v) & I2C_CR1_PE))
		v &= ~I2C_CR1_ACK; /* ACK doesn't stick in the write that sets PE */
	r.v = v;
	if (stop_seen)
		sr1 &= ~I2C_SR1_STOPF;
	stop_seen = false;
}
static void wr_bsrr(Reg &r, uint32_t v)
{
	GPIO_TypeDef *g = &r == &gpioa.BSRR ? &gpioa : &r == &gpiob.BSRR ? &gpiob : &gpiof;
	g->ODR.v = (g->ODR.v | (v & 0xFFFF)) & ~(v >> 16);
}
static uint32_t rd_val(Reg &) { return (uint32_t)(0u - now_us * 24u) & 0xFFFFFFu; }
static void wr_pr(Reg &r, uint32_t v) { r.v &= ~v; }

static void isr()
{
	for (int i = 0; sr1 & (I2C_SR1_ADDR | I2C_SR1_STOPF | I2C_SR1_RXNE | I2C_SR1_TXE | ERR); i++) {
		if (i == 8) {
			storm = true; /* a flag nobody clears: the real chip would hang here */
			return;
		}
		ulink_py32_i2c_isr();
	}
}
static void maybe_isr() { if (rand() % 3 == 0) isr(); }

static bool address(uint8_t a, bool read)
{
	uint32_t cr1 = I2C1->CR1.v;
	if (!(cr1 & I2C_CR1_PE) || !(cr1 & I2C_CR1_ACK))
		return false;
	bool gc = a == 0 && (cr1 & I2C_CR1_ENGC);
	if (!gc && a != I2C1->OAR1.v >> 1)
		return false;
	/* a new match is held until the previous one was cleared; old data and STOPF may still wait */
	sr1 |= I2C_SR1_ADDR;
	sr2 = (read ? I2C_SR2_TRA : 0) | (gc ? I2C_SR2_GENCALL : 0);
	dr_written = false;
	isr(); /* SCL is stretched */
	return true;
}
static int xfer(void *, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
	now_us += (wn + rn + 2) * 23;
	if (wn || !rn) {
		if (!address(addr, false)) {
			isr();
			return ULINK_E_BUS;
		}
		for (size_t i = 0; i < wn; i++) {
			if (shift_full)
				isr(); /* both registers full: stretched */
			if (sr1 & I2C_SR1_RXNE) {
				shift = w[i];
				shift_full = true;
				sr1 |= I2C_SR1_BTF;
			} else {
				dr = w[i];
				sr1 |= I2C_SR1_RXNE;
			}
			maybe_isr();
		}
	}
	if (rn) {
		if (!address(addr, true))
			return ULINK_E_BUS;
		for (size_t i = 0; i < rn; i++) {
			if (!dr_written)
				isr();
			CHECK(dr_written);
			r[i] = (uint8_t)dr;
			dr_written = false;
			sr1 |= I2C_SR1_TXE;
			maybe_isr();
		}
		sr1 = (sr1 & ~I2C_SR1_TXE) | I2C_SR1_AF; /* NACK, then STOP */
	} else {
		sr1 |= I2C_SR1_STOPF;
	}
	maybe_isr();
	return 0;
}

/* ---- the module ---- */
enum { CV = 0, MODE = 16, BTN = 20 };
static const ulink_desc_t groups[] = {
	{ CV, 16, ULINK_T_S16, ULINK_P_R | ULINK_P_W | ULINK_P_SYNC, (uint16_t)-32768, 32767, "cv" },
	{ MODE, 1, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 9, "mode" },
	{ BTN, 8, ULINK_T_BOOL, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1, "btn" },
};
static ulink_node_t node;
static const uint32_t PIN = 6;
static uint32_t mode_of_pin() { return (gpiob.MODER.v >> (PIN * 2)) & 3; }
static bool pin_low() { return mode_of_pin() == 1 && !((gpiob.ODR.v >> PIN) & 1); }
static bool irq_asserted(void *) { isr(); return pin_low(); }
static uint32_t host_micros(void *) { return (uint32_t)now_us; }
static void host_delay(void *, uint32_t ms) { isr(); ulink_py32_poll(&node); now_us += ms * 1000; }
static void edge()
{
	if ((exti.IMR.v & exti.RTSR.v) >> PIN & 1) {
		exti.PR.v |= 1u << PIN;
		ulink_py32_line_isr();
	}
}

static int events;
static uint8_t last_id;
static uint32_t last_t;
static void on_event(void *, uint8_t, uint8_t id, uint16_t, uint32_t t) { events++; last_id = id; last_t = t; }

static ulink_host_node_t nodes[4];
static ulink_host_t host;

static void boot(uint8_t role)
{
	GPIO_TypeDef clear;
	gpioa = gpiob = gpiof = clear;
	gpioa.BSRR.wr = gpiob.BSRR.wr = gpiof.BSRR.wr = wr_bsrr;
	gpiob.MODER.v = 0xFFFFFFFF; /* reset state */
	i2c1 = I2C_TypeDef();
	i2c1.SR1.rd = rd_sr1;
	i2c1.SR1.wr = wr_sr1;
	i2c1.SR2.rd = rd_sr2;
	i2c1.DR.rd = rd_dr;
	i2c1.DR.wr = wr_dr;
	i2c1.CR1.wr = wr_cr1;
	exti = EXTI_TypeDef();
	exti.PR.wr = wr_pr;
	systick.VAL.rd = rd_val;
	systick.VAL.wr = [](Reg &, uint32_t) {};
	sr1 = sr2 = 0;
	shift_full = false;

	ulink_identity_t id;
	memset(&id, 0, sizeof(id));
	static const ulink_contract_t contract = { 1, 0x20, groups, 3, 0, 0, 0 };
	CHECK(ulink_py32_begin(&node, GPIOB, PIN, &id, &contract));
	CHECK(mode_of_pin() == 0); /* not driven */
	CHECK(nvic_prio[EXTI4_15_IRQn] < nvic_prio[I2C1_IRQn]);

	static ulink_host_hal_t hal;
	hal.xfer = xfer;
	hal.delay_ms = host_delay;
	hal.micros = host_micros;
	hal.irq_asserted = role == ULINK_LINE_IRQ ? irq_asserted : nullptr;
	ulink_host_init(&host, &hal, nullptr, nodes, 4);
	host.line = role;
	ulink_host_on_event(&host, on_event, nullptr);
	CHECK(ulink_host_enumerate(&host) == 1);
	CHECK(memcmp(nodes[0].id.uid, chip_uid, sizeof(nodes[0].id.uid)) == 0);
	CHECK(nodes[0].line == role);
}

int main()
{
	for (int run = 0; run < 300; run++) {
		srand((unsigned)run);

		/* SYNC port: 16 CVs change on the edge, live ones at once */
		boot(ULINK_LINE_SYNC);
		CHECK(mode_of_pin() == 0);
		CHECK(ulink_host_clock(&host, true, 96, 500) == 0);
		for (int k = 0; k < 20; k++) {
			uint16_t v[16], old = ulink_node_value(&node, 7), m = (uint16_t)rand(), back[16];
			for (int i = 0; i < 16; i++)
				v[i] = (uint16_t)rand();
			CHECK(ulink_host_stage(&host, 0, CV, 0xFFFF, v) == 0);
			isr();
			CHECK(ulink_node_value(&node, 7) == old);
			edge();
			CHECK(ulink_host_get(&host, 0, CV, back, 16) == 0);
			CHECK(memcmp(back, v, sizeof(v)) == 0);
			m = (uint16_t)(m % 10);
			CHECK(ulink_host_set(&host, 0, MODE, &m, 1) == 0);
			CHECK(ulink_host_get(&host, 0, MODE, back, 1) == 0 && back[0] == m);
		}
		CHECK(node.next_tick == 520);
		CHECK(!pin_low());

		/* another chip's address: the general call reaches the node and it moves */
		uint8_t taken[1] = { (uint8_t)(i2c1.OAR1.v >> 1) };
		ulink_host_skip(&host, taken, 1);
		CHECK(ulink_host_enumerate(&host) == 1);
		CHECK(nodes[0].addr != taken[0]);

		/* IRQ port: low while events wait, right time stamps */
		boot(ULINK_LINE_IRQ);
		CHECK(!pin_low());
		edge(); /* not a tick here */
		CHECK(node.next_tick == 0);
		for (int k = 0; k < 20; k++) {
			uint8_t id = (uint8_t)(BTN + k % 8);
			uint32_t t = (uint32_t)now_us;
			events = 0;
			ulink_node_post(&node, id, ulink_node_value(&node, id) ^ 1);
			CHECK(pin_low());
			now_us += (uint32_t)(rand() % 5000);
			CHECK(ulink_host_service(&host) == 1);
			CHECK(events == 1 && last_id == id && last_t - t + 400 < 800);
			isr();
			CHECK(!pin_low());
			ulink_py32_poll(&node);
		}
	}
	CHECK(!storm);
	printf("py32 port on a model: %d checks, %d failures\n", checks, failures);
	return failures != 0;
}

#endif /* !ARDUINO */
