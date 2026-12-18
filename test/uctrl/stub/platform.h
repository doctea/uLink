/* forced-included before uCtrl.cpp: the host has no timer, run() is driven by the test */
#ifndef UCTRL_TEST_PLATFORM_H
#define UCTRL_TEST_PLATFORM_H
#include <stdint.h>
#ifdef __cplusplus
#define ATOMIC(X) { X; }
void uCtrlHandler();
namespace uctrl { inline void initTimer(uint32_t) {} }
#endif
#endif
