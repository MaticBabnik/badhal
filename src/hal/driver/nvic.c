#include "nvic.h"
#include "../badhal.h"

void nvic_priority_grouping(u32 priority) {
    u32 reg = SCB->AIRCR;

    reg &= ~(SCB_AIRCR_VECTKEY_Msk | SCB_AIRCR_PRIGROUP_Msk); // clear bits
    reg |= (0x5FA) << SCB_AIRCR_VECTKEY_Pos;                  // set key
    reg |= (priority) << SCB_AIRCR_PRIGROUP_Pos;              // set priority

    SCB->AIRCR = reg; // write back
}

void nvic_enable_irq(NVIC_IRQ_t irq) {
    u32 nvic_reg = irq >> 5U;           // divide by 32
    u32 nvic_bit = 1U << (irq & 0x1FU); // modulo 32

    NVIC->ISER[nvic_reg] = nvic_bit;
}

void nvic_disable_irq(NVIC_IRQ_t irq) {
    u32 nvic_reg = irq >> 5U;           // divide by 32
    u32 nvic_bit = 1U << (irq & 0x1FU); // modulo 32

    NVIC->ICER[nvic_reg] = nvic_bit;
}

void nvic_set_priority(NVIC_IRQ_t irq, u32 prio) {
    NVIC->IP[irq] = prio;
}

void nvic_clear_pending(NVIC_IRQ_t irq) {
    u32 nvic_reg = irq >> 5U;           // divide by 32
    u32 nvic_bit = 1U << (irq & 0x1FU); // modulo 32

    NVIC->ICPR[nvic_reg] = nvic_bit;
}

#if BAD_RELOCATE_ISR
void nvic_set_handler(NVIC_IRQ_t irq, isr_t handler) {
    volatile isr_t *table = (volatile isr_t *) SCB->VTOR;

#if BAD_NULL_PAGE
    // the table is in the null page, unlock it for the write
    u32 primask = a_irq_save();
    MPU->RNR = BAD_NULL_PAGE_REGION;
    u32 rasr = MPU->RASR;
    MPU->RASR = 0;
    a_dsb();
    a_isb();
#endif

    table[irq + 16] = handler; // first 16 entries are system exceptions
    a_dsb();

#if BAD_NULL_PAGE
    MPU->RASR = rasr;
    a_dsb();
    a_irq_restore(primask);
#endif
    a_isb();
}
#endif
