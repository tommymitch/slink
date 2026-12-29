#pragma once

#include "State.h"

#include <array>

namespace slink
{

/** What the scan path reads from each lump (or ring spring) into the wavetable. */
enum class ScanMode
{
    displacement,   // distance from home (unsigned): the reference model's default
    speed,          // lump speed (unsigned)
    springForce,    // stretch of the spring to the next lump on the path (unsigned)
    yPosition       // y offset from home (signed)
};

/** Turns the shape of the scan path into a wavetable and reads it as audio.

    After each physics step, capture() measures every scan-path lump's
    displacement from home into a new table. read() plays the table at the
    oscillator phase, crossfading from the previous table to the new one so
    sub-audio physics rates don't click.

    The table is read at 4x the sample rate with cubic interpolation, then
    filtered and decimated, which removes nearly all audible aliasing and delays
    the output by latencySamples() samples. */
class ScanReader
{
public:
    /** Allocates the tables. */
    void prepare (const Topology& topology);

    /** How far the old -> new crossfade moves per output sample (1 = instant).
        Normally physicsRate / sampleRate, so a crossfade lasts one physics frame. */
    void setCrossfadeIncrement (float increment) noexcept { crossfadeIncrement = increment; }

    void reset() noexcept;

    void setMode (ScanMode m) noexcept { mode = m; }
    ScanMode getMode() const noexcept { return mode; }

    /** false = one linearly interpolated read per sample, as in the reference
        model: it aliases, but has no latency. For comparisons and tests. */
    void setAntiAliased (bool b) noexcept { antiAliased = b; }
    int latencySamples() const noexcept { return antiAliased ? Decimator::delay : 0; }

    /** Captures the current mesh shape as the new table. Allocation-free. */
    void capture (const Topology& topology, const State& state) noexcept;

    /** One output sample at oscillator phase [0, 1), where the phase moves by
        phaseIncrement (< 1) per output sample. */
    float read (double phase, double phaseIncrement) noexcept;

private:
    /** Linear-phase low-pass at the output's Nyquist frequency (Kaiser window,
        ~80 dB), evaluated only at the output rate. The coefficients are relative
        to the sample rate, so they are the same at every rate. */
    struct Decimator
    {
        static constexpr int factor = 4;    // oversampling
        static constexpr int delay = 16;    // output samples
        static constexpr int length = 2 * factor * delay + 1;

        Decimator();
        void reset() noexcept { history.fill (0.0f); writeIndex = 0; }
        void push (float x) noexcept;
        float output() const noexcept;

        std::array<float, length> coeffs {};
        std::array<float, 2 * length> history {};   // written twice, so the last `length` inputs are contiguous
        int writeIndex = 0;
    };

    template <bool cubic>
    float readTables (double phase, float crossfadeStep) noexcept;

    Decimator decimator;
    bool antiAliased = true;
    std::vector<float> oldTable, newTable;
    std::vector<float> restLength;   // rest distance from each path lump to the next
    std::vector<Vec2> restDelta;     // rest offset from each path lump to the next
    ScanMode mode = ScanMode::displacement;
    float crossfade = 0.0f;
    float crossfadeIncrement = 1.0f;
};

} // namespace slink
