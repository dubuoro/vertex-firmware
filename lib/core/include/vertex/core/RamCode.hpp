#pragma once

// Places interrupt-reachable code in internal RAM (conventions §6); ESP_PLATFORM is defined by
// ESP-IDF, whose linker script collects the .iram1 sections. Elsewhere the code stays where it
// is: the toolhead gets its placement with its flash gate (#118).
#if defined(ESP_PLATFORM)
#    define VERTEX_RAM_CODE __attribute__((section(".iram1.vertex")))
#else
#    define VERTEX_RAM_CODE
#endif
