#pragma once
void fake_wfi(void);
void fake_irq(int on);
#define __disable_irq() fake_irq(0)
#define __enable_irq()  fake_irq(1)
#define __DSB() ((void)0)
#define __ISB() ((void)0)
#define __WFI() fake_wfi()
