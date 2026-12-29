// SPDX-License-Identifier: GPL-3.0-or-later

#include "dect2/source/iq_push.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>

using namespace dect2;

static bool near(float a, float b) { return std::fabs(a - b) < 1.0e-6f; }

int main() {
    iqPushConfigure(48000, 1.0);
    iqPushReset();

    const std::array<uint8_t, 6> wire = {0, 128, 1, 127, 129, 255};
    std::array<int8_t, 6> samples{};
    std::copy(wire.begin(), wire.end(), samples.begin());
    assert(iqPushWrite(samples.data(), 3) == 3);

    float out[6] = {};
    assert(iqPushRead(out, 3) == 3);
    assert(near(out[0], -1.0f));
    assert(near(out[1], 0.0f));
    assert(near(out[2], -127.0f / 128.0f));
    assert(near(out[3], -1.0f / 128.0f));
    assert(near(out[4], 1.0f / 128.0f));
    assert(near(out[5], 127.0f / 128.0f));
    return 0;
}
