// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE frame of levels to an RGBA picture.
#pragma once
#include "dect2/muse/muse_proto.h"
#include <cstdint>
#include <vector>

namespace dect2::muse {

struct FrameCheck { bool levelsOk = false, pulseOk = false; };

// Clamp and gain from the three reference levels (the frame is scaled in place), then the frame pulse test
FrameCheck restoreLevels(float* frame);

class PictureDecoder {
public:
    PictureDecoder();
    void reset();   // forgets the earlier fields (after a gap in the signal)
    // frame after restoreLevels(); control[f] is the control signal of field f; rgba is kPicW x kPicH x 4 bytes
    void decode(const float* frame, const Control control[2], uint8_t* rgba);

private:
    void allocate();
    struct Stored { std::vector<float> samples; int phase = 0; bool valid = false; };
    Stored past_[2][3];   // per field parity: one, two and three frames ago
    std::vector<float> luma_, chroma_, grid_, pad_, motion_;
    std::vector<float> planeY_, planeR_, planeB_;
};

} // namespace dect2::muse
