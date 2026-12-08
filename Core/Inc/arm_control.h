#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include <stdint.h>

void Arm_Init(void);

/* Poll without blocking radio reception. Returns nonzero while the chassis must brake. */
int Arm_Poll(uint32_t now, int enabled, int shoulder, uint8_t keys);

#endif
