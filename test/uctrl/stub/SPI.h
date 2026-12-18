#ifndef SPI_STUB_H
#define SPI_STUB_H
#include "Arduino.h"
struct SPISettings { SPISettings(uint32_t, uint8_t, uint8_t) {} };
class SPIClass {
public:
	void begin() {}
	void beginTransaction(SPISettings) {}
	uint8_t transfer(uint8_t) { return 0xFF; }
	void endTransaction() {}
};
#endif
