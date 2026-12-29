#pragma once

#include <cmath>

namespace slink
{

/** Output protection: keeps a sample within [-1, 1] (0 dBFS).

    Leaves anything up to `knee` exactly as it is, then bends smoothly (tanh,
    matching slope at the knee) towards full scale. Normal notes at the default
    gain peak around 0.4, so they pass through untouched. */
inline float softClip (float x) noexcept
{
    constexpr float knee = 0.7f, room = 1.0f - knee;
    const float a = std::abs (x);
    if (a <= knee)
        return x;
    return std::copysign (knee + room * std::tanh ((a - knee) / room), x);
}

} // namespace slink
