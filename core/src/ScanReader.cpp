#include "slink/ScanReader.h"

#include <algorithm>
#include <cmath>
#include <numbers>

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
    decimator.reset();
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

namespace
{
    /** Reads a periodic table between entries i0 and i1, with their outer neighbours im and i2. */
    template <bool cubic>
    float interpolate (const std::vector<float>& table, int im, int i0, int i1, int i2, float f) noexcept
    {
        const float b = table[(size_t) i0], c = table[(size_t) i1];
        if constexpr (! cubic)
            return b + f * (c - b);

        // Catmull-Rom
        const float a = table[(size_t) im], d = table[(size_t) i2];
        return b + 0.5f * f * ((c - a) + f * ((2.0f * a - 5.0f * b + 4.0f * c - d) + f * (3.0f * (b - c) + d - a)));
    }
}

template <bool cubic>
float ScanReader::readTables (double phase, float crossfadeStep) noexcept
{
    const auto n = (int) newTable.size();
    const double along = phase * n;
    const int i0 = std::clamp ((int) along, 0, n - 1);
    const float frac = (float) (along - i0);
    const int im = i0 > 0 ? i0 - 1 : n - 1;
    const int i1 = i0 + 1 < n ? i0 + 1 : 0;
    const int i2 = i1 + 1 < n ? i1 + 1 : 0;

    const float oldSample = interpolate<cubic> (oldTable, im, i0, i1, i2, frac);
    const float newSample = interpolate<cubic> (newTable, im, i0, i1, i2, frac);

    crossfade = std::min (crossfade + crossfadeStep, 1.0f);
    return std::clamp (oldSample + crossfade * (newSample - oldSample), -0.99f, 0.99f);
}

float ScanReader::read (double phase, double phaseIncrement) noexcept
{
    if (! antiAliased)
        return readTables<false> (phase, crossfadeIncrement);

    // The last of the reads is at `phase`, the others lead up to it.
    constexpr int factor = Decimator::factor;
    const double subIncrement = phaseIncrement / factor;
    const float crossfadeStep = crossfadeIncrement / (float) factor;
    for (int j = factor - 1; j >= 0; --j)
    {
        double p = phase - j * subIncrement;
        if (p < 0.0)
            p += 1.0;
        decimator.push (readTables<true> (p, crossfadeStep));
    }
    return decimator.output();
}

ScanReader::Decimator::Decimator()
{
    const auto bessel0 = [] (double x)
    {
        double sum = 1.0, term = 1.0;
        for (int k = 1; k < 40; ++k)
        {
            term *= (x / (2 * k)) * (x / (2 * k));
            sum += term;
        }
        return sum;
    };

    constexpr double pi = std::numbers::pi, beta = 7.8;
    constexpr int centre = factor * delay;
    std::array<double, length> h {};
    double sum = 0.0;
    for (int i = 0; i < length; ++i)
    {
        const double x = i - centre;
        const double sinc = i == centre ? 1.0 : std::sin (pi * x / factor) / (pi * x / factor);
        const double r = x / centre;
        h[(size_t) i] = sinc * bessel0 (beta * std::sqrt (std::max (0.0, 1.0 - r * r)));
        sum += h[(size_t) i];
    }
    for (int i = 0; i < length; ++i)
        coeffs[(size_t) i] = (float) (h[(size_t) i] / sum);   // unity gain at DC
}

void ScanReader::Decimator::push (float x) noexcept
{
    history[(size_t) writeIndex] = history[(size_t) (writeIndex + length)] = x;
    if (++writeIndex == length)
        writeIndex = 0;
}

float ScanReader::Decimator::output() const noexcept
{
    // Eight independent sums, so the compiler can vectorise without -ffast-math.
    constexpr int lanes = 8, whole = length - length % lanes;
    const float* x = history.data() + writeIndex;
    std::array<float, lanes> acc {};
    for (int i = 0; i < whole; i += lanes)
        for (int l = 0; l < lanes; ++l)
            acc[(size_t) l] += coeffs[(size_t) (i + l)] * x[i + l];

    float sum = 0.0f;
    for (int i = whole; i < length; ++i)
        sum += coeffs[(size_t) i] * x[i];
    for (float a : acc)
        sum += a;
    return sum;
}

} // namespace slink
