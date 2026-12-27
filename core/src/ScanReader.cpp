#include "slink/ScanReader.h"

#include <algorithm>
#include <cmath>

namespace slink
{

namespace
{
    // Level matching against displacement mode (measured; see ToDo.md stage 1c).
    constexpr float speedScale       = 0.25f;
    constexpr float springForceScale = 0.42f;
    constexpr float yPositionScale   = 0.47f;
}

void ScanReader::prepare (const Topology& topology)
{
    const auto n = std::max<std::size_t> (topology.scanPath.size(), 1);
    oldTable.assign (n, 0.0f);
    newTable.assign (n, 0.0f);

    const auto& path = topology.scanPath;
    restLength.assign (n, 0.0f);
    restDelta.assign (n, {});
    for (std::size_t i = 0; i < path.size(); ++i)
    {
        const auto a = path[i], b = path[(i + 1) % path.size()];
        restDelta[i] = topology.rest[b] - topology.rest[a];
        restLength[i] = std::hypot (restDelta[i].x, restDelta[i].y);
    }

    reset();
}

void ScanReader::reset() noexcept
{
    std::fill (oldTable.begin(), oldTable.end(), 0.0f);
    std::fill (newTable.begin(), newTable.end(), 0.0f);
    crossfade = 0.0f;
}

void ScanReader::capture (const Topology& topology, const State& s) noexcept
{
    std::swap (oldTable, newTable);   // swaps pointers only: no allocation

    const auto& path = topology.scanPath;
    const auto n = path.size();

    // Per-mode scaling brings each mode to roughly the displacement mode's level.
    switch (mode)
    {
        case ScanMode::displacement:
            for (std::size_t i = 0; i < n; ++i)
            {
                const auto l = path[i];
                const Vec2 d = s.disp[l] - s.homeDisp[l];
                newTable[i] = std::sqrt (dot (d, d)) * (1.0f / 1.5f);   // scaling as in the reference model
            }
            break;

        case ScanMode::speed:
            for (std::size_t i = 0; i < n; ++i)
            {
                const auto l = path[i];
                newTable[i] = std::sqrt (dot (s.vel[l], s.vel[l])) * speedScale;
            }
            break;

        case ScanMode::springForce:
            for (std::size_t i = 0; i < n; ++i)
            {
                const auto a = path[i], b = path[i + 1 < n ? i + 1 : 0];
                const Vec2 d = restDelta[i] + (s.disp[b] - s.disp[a]);
                const float len = std::sqrt (dot (d, d));
                newTable[i] = std::abs (len - restLength[i]) * springForceScale;
            }
            break;

        case ScanMode::yPosition:
            for (std::size_t i = 0; i < n; ++i)
            {
                const auto l = path[i];
                newTable[i] = (s.disp[l].y - s.homeDisp[l].y) * yPositionScale;
            }
            break;
    }

    crossfade = 0.0f;
}

float ScanReader::read (double phase) noexcept
{
    const auto n = (int) newTable.size();
    const double along = phase * n;
    int i0 = (int) along;
    const float frac = (float) (along - i0);
    i0 = std::clamp (i0, 0, n - 1);
    const int i1 = i0 + 1 < n ? i0 + 1 : 0;

    const float oldSample = oldTable[(size_t) i0] + frac * (oldTable[(size_t) i1] - oldTable[(size_t) i0]);
    const float newSample = newTable[(size_t) i0] + frac * (newTable[(size_t) i1] - newTable[(size_t) i0]);

    crossfade = std::min (crossfade + crossfadeIncrement, 1.0f);
    const float sample = oldSample + crossfade * (newSample - oldSample);

    return std::clamp (sample, -0.99f, 0.99f);
}

} // namespace slink
