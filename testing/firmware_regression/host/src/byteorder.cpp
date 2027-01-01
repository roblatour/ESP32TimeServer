// Host implementations of pure platform utilities. They are linked from a library, so a test may still define its
// own version of any of them.
#include "lwip/sockets.h"

uint16_t htons(uint16_t n) { return static_cast<uint16_t>((n << 8) | (n >> 8)); }
uint16_t ntohs(uint16_t n) { return htons(n); }
uint32_t htonl(uint32_t n)
{
    return (n << 24) | ((n << 8) & 0x00ff0000U) | ((n >> 8) & 0x0000ff00U) | (n >> 24);
}
uint32_t ntohl(uint32_t n) { return htonl(n); }
