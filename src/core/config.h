/*
    BadHAL build configuration defaults

    Override any of these per executable from CMake, e.g.
        target_compile_definitions(my_app PRIVATE BAD_RELOCATE_ISR=1)
*/

#pragma once

// Copy the vector table to RAM at startup and point VTOR at it. Enables
// nvic_set_handler() for swapping interrupt handlers at runtime.
#ifndef BAD_RELOCATE_ISR
#define BAD_RELOCATE_ISR 0
#endif
