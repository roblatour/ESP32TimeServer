// C-mode host header for the C firmware sources; the layout matches include/lwip/sockets.h.
#pragma once
#include <stdint.h>
struct in6_addr
{
    union
    {
        uint32_t u32_addr[4];
        uint8_t u8_addr[16];
    } un;
};