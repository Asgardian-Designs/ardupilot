/*
  multicast groups for one simulation among several on a host
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <stdint.h>

namespace HALSITL {

/*
  write to out the multicast group a simulation uses in place of base:
  base with its third octet raised by the SIM_MCAST_OFFSET environment
  variable. Simulations run side by side (each run sets its
  own offset, its vehicle and peripherals the same one) then do not hear
  each other's CAN buses, mcast: serial ports or simulator state. With
  SIM_MCAST_OFFSET unset or 0 the group is base.
 */
void mcast_group(const char *base, char *out, uint8_t out_len);

}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_SITL
