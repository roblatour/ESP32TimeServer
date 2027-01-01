#pragma once
#include "sdkconfig.h"
#define LWIP_IPV6 CONFIG_LWIP_IPV6
#define LWIP_IPV6_NUM_ADDRESSES CONFIG_LWIP_IPV6_NUM_ADDRESSES
#ifndef LWIP_IGMP
#define LWIP_IGMP 1
#endif
#ifndef LWIP_IPV6_MLD
#define LWIP_IPV6_MLD 1
#endif
