/*
  multicast groups for one simulation among several on a host
 */
#include "MCastGroup.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void HALSITL::mcast_group(const char *base, char *out, uint8_t out_len)
{
    const char *env = getenv("SIM_MCAST_OFFSET");
    const unsigned offset = env != nullptr ? unsigned(strtoul(env, nullptr, 10)) : 0;
    unsigned a, b, c, d;
    if (offset == 0 ||
        sscanf(base, "%u.%u.%u.%u", &a, &b, &c, &d) != 4 ||
        c + offset > 255) {
        if (offset != 0) {
            ::fprintf(stderr, "SIM_MCAST_OFFSET=%u cannot offset %s\n", offset, base);
        }
        strncpy(out, base, out_len);
        out[out_len-1] = 0;
        return;
    }
    snprintf(out, out_len, "%u.%u.%u.%u", a, b, c + offset, d);
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_SITL
