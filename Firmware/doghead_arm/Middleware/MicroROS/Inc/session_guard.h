#ifndef DOGHEAD_MICROROS_SESSION_GUARD_H
#define DOGHEAD_MICROROS_SESSION_GUARD_H

#include <stdbool.h>
#include <stdint.h>

/* Check an explicit Arm without permitting an old disarmed epoch to rebind. */
static inline bool Doghead_IsValidArmEpoch(uint32_t boot_id, uint16_t protocol,
                                          uint16_t expected_protocol, uint32_t incoming,
                                          uint32_t last_bound, uint32_t active) {
    const uint32_t epoch = incoming & 0xffffU;
    if (boot_id == 0U || protocol != expected_protocol || epoch == 0U ||
        (incoming & 0xffff0000U) != ((boot_id & 0xffffU) << 16U)) return false;
    if (last_bound == 0U) return true;
    if (incoming == last_bound) return active == incoming;
    const uint32_t delta = (epoch - (last_bound & 0xffffU)) & 0xffffU;
    return delta != 0U && delta < 0x8000U;
}

#endif
