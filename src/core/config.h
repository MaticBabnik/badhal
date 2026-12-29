/*
    BadHAL build configuration defaults

    Override any of these per executable from CMake, e.g.
        target_compile_definitions(my_app PRIVATE BAD_RELOCATE_ISR=1)
*/

#pragma once

// Copy the vector table to the null page (start of ITCM) at startup and point
// VTOR at it. Enables nvic_set_handler() for swapping interrupt handlers at
// runtime.
#ifndef BAD_RELOCATE_ISR
#define BAD_RELOCATE_ISR 1
#endif

// Make the first KiB of memory inaccessible, so null pointer dereferences
// fault. Vector fetches ignore the MPU, so the vector table can live there.
// Turns on the MPU and claims region BAD_NULL_PAGE_REGION.
#ifndef BAD_NULL_PAGE
#define BAD_NULL_PAGE 1
#endif

// Highest numbered region wins on overlap, so nothing can poke a hole in it
#define BAD_NULL_PAGE_REGION 7
