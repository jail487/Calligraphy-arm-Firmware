#include "session_guard.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    const uint32_t a = (7U << 16) | 1U, b = (7U << 16) | 2U;
    assert(Doghead_IsValidArmEpoch(7, 1, 1, a, 0, 0));
    assert(Doghead_IsValidArmEpoch(7, 1, 1, a, a, a));
    assert(!Doghead_IsValidArmEpoch(7, 1, 1, a, a, 0));
    assert(Doghead_IsValidArmEpoch(7, 1, 1, b, a, 0));
    assert(!Doghead_IsValidArmEpoch(7, 1, 1, a, b, 0));
    assert(!Doghead_IsValidArmEpoch(8, 1, 1, a, 0, 0));
    assert(!Doghead_IsValidArmEpoch(7, 2, 1, a, 0, 0));
    assert(!Doghead_IsValidArmEpoch(7, 1, 1, 7U << 16, 0, 0));
    assert(Doghead_IsValidArmEpoch(7, 1, 1, (7U << 16) | 1U, (7U << 16) | 65535U, 0));
    puts("PASS: explicit arm epoch validation");
    return 0;
}
