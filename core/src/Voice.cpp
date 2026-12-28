#include "slink/Voice.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace slink
{

namespace
{
    // Excitation levels relative to the noise hit (measured; see ToDo.md stage 1c).
    constexpr float sineScale   = 0.8f;
    constexpr float strikeScale = 2.0f;

    // Real-time smoothing of the grab position (seconds).
    constexpr double grabSmoothingTime = 0.005;

    float grabCoefficient (double physicsRate)
    {
        return (float) (1.0 - std::exp (-1.0 / (std::max (physicsRate, 1.0) * grabSmoothingTime)));
    }
}

Voice::Voice (Topology t) : topology (std::move (t))
{
    grabLump.assign (topology.numLumps, 0);
    grabWeight.assign (topology.numLumps, 0.0f);
    grabStart.assign (topology.numLumps, {});

    initState (topology, state);
    scan.prepare (topology);
    stepParams = resolve (params, physicsRate);
}

void Voice::prepare (double newSampleRate, double physicsRateHz)
{
    sampleRate = newSampleRate;
    physicsRate = std::clamp (physicsRateHz, 1.0, sampleRate);

    initState (topology, state);
    scan.prepare (topology);
    scan.setCrossfadeIncrement ((float) (physicsRate / sampleRate));
    highPass.setup (sampleRate, 20.0);
    stepParams = resolve (params, physicsRate);
    grabSmoothing = grabCoefficient (physicsRate);

    reset();
    phaseIncrement = 261.63 / sampleRate;
}

void Voice::setParams (const Params& p)
{
    params = p;
    stepParams = resolve (params, physicsRate);
}

void Voice::setPhysicsRate (double physicsRateHz) noexcept
{
    physicsRate = std::clamp (physicsRateHz, 1.0, sampleRate);
    scan.setCrossfadeIncrement ((float) (physicsRate / sampleRate));
    stepParams = resolve (params, physicsRate);
    grabSmoothing = grabCoefficient (physicsRate);
    stepPhase = std::min (stepPhase, sampleRate - physicsRate);   // keep the accumulator in range
}

void Voice::setPitch (int noteNumber) noexcept
{
    phaseIncrement = 440.0 * std::pow (2.0, (noteNumber - 69) / 12.0) / sampleRate;
}

void Voice::reset() noexcept
{
    numGrabbed = 0;                 // resetState() rebuilds the masks the grab changed
    fieldActive = false;
    resetState (topology, state);
    applyEdgeMode();
    scan.reset();
    highPass.reset();
    stepPhase = 0.0;
    phase = 0.0;
}

void Voice::noteOn (int noteNumber, float velocity) noexcept
{
    setPitch (noteNumber);

    // Same scaling as the reference model: 0.002 per MIDI velocity unit.
    const float amplitude = 0.002f * (velocity * 127.0f) * velocitySensitivity;

    switch (excitation)
    {
        case Excitation::noise:
            hitNoise (state, topology.scanPath, amplitude, random);
            break;

        case Excitation::sine:
        {
            // Odd harmonics of the unit square, so the displacement vanishes at its edges.
            const float a = amplitude * sineScale;
            const float wx = std::numbers::pi_v<float> * (float) (2 * std::max (harmonicX, 1) - 1);
            const float wy = std::numbers::pi_v<float> * (float) (2 * std::max (harmonicY, 1) - 1);
            const float ax = harmonicY > 0 ? a : 0.0f;
            for (std::uint32_t i = 0; i < topology.numLumps; ++i)
            {
                const float m = state.filterMask[i];   // free lumps only
                state.disp[i].y += m * a  * std::sin (wx * topology.rest[i].x);
                state.disp[i].x += m * ax * std::sin (wy * topology.rest[i].y);
            }
            break;
        }

        case Excitation::strike:
        {
            const float a = amplitude * strikeScale;
            const float r = std::max (strikeRadius, 1.0e-3f);
            for (std::uint32_t i = 0; i < topology.numLumps; ++i)
            {
                const Vec2 p = position (topology, state, i);
                const float d = std::hypot (p.x - strikeX, p.y - strikeY);
                if (d < r)
                    state.disp[i].y += state.filterMask[i] * a * 0.5f * (1.0f + std::cos (std::numbers::pi_v<float> * d / r));
            }
            break;
        }
    }
}

void Voice::setEdgeMode (EdgeMode mode) noexcept
{
    if (mode == edgeMode)
        return;

    release();   // the grabbed set may include edge lumps whose constraint is about to change
    edgeMode = mode;

    if (edgeMode == EdgeMode::pinned)
    {
        // Put the edge lumps back where they belong before pinning them there.
        for (std::uint32_t i = 0; i < topology.numLumps; ++i)
            if (topology.defaultConstraints[i] != Constraint::free)
            {
                state.disp[i] = {};
                state.vel[i] = {};
            }
    }

    applyEdgeMode();
}

void Voice::applyEdgeMode() noexcept
{
    state.holdTension = edgeMode == EdgeMode::floating;
    for (std::uint32_t i = 0; i < topology.numLumps; ++i)
    {
        if (topology.defaultConstraints[i] == Constraint::free)
            continue;
        if (edgeMode != EdgeMode::pinned)
        {
            setConstraint (state, i, Constraint::free);
            state.homeDisp[i] = {};   // displacement still measured from rest
        }
        else
        {
            setConstraint (state, i, topology.defaultConstraints[i]);
        }
    }
}

void Voice::grab (std::uint32_t centre, float radius) noexcept
{
    release();
    if (centre >= topology.numLumps)
        return;

    const Vec2 c = position (topology, state, centre);
    const float r = std::max (radius, 1.0e-6f);
    std::uint32_t count = 0;

    for (std::uint32_t i = 0; i < topology.numLumps; ++i)
    {
        if (state.constraint[i] != Constraint::free)
            continue;
        const Vec2 p = position (topology, state, i);
        const float d = std::hypot (p.x - c.x, p.y - c.y);
        if (d >= r)
            continue;
        const float w = 0.5f * (1.0f + std::cos (std::numbers::pi_v<float> * d / r));
        if (w < 0.02f)
            continue;

        grabLump[count] = i;
        grabWeight[count] = w;
        grabStart[count] = state.disp[i];
        ++count;

        // Held by applyGrab(), not integrated; skipped by homing and smoothing.
        // (Only the masks change: the constraint stays free and home stays put.)
        state.moveMask[i] = 0.0f;
        state.filterMask[i] = 0.0f;
        state.vel[i] = {};
    }

    numGrabbed = count;
    grabTargetX = grabTargetY = grabOffsetX = grabOffsetY = grabPrevX = grabPrevY = 0.0f;
}

void Voice::dragTo (float dx, float dy) noexcept
{
    grabTargetX = dx;
    grabTargetY = dy;
}

void Voice::release() noexcept
{
    if (numGrabbed == 0)
        return;

    // Velocity units are such that x' = x + velDt * v.
    const float invVelDt = 1.0f / std::max (stepParams.velDt, 1.0e-9f);
    const float vx = (grabOffsetX - grabPrevX) * invVelDt;
    const float vy = (grabOffsetY - grabPrevY) * invVelDt;

    for (std::uint32_t k = 0; k < numGrabbed; ++k)
    {
        const auto i = grabLump[k];
        setConstraint (state, i, state.constraint[i]);   // restores the masks (free: home unchanged)
        state.vel[i] = grabWeight[k] * Vec2 { vx, vy };
    }

    numGrabbed = 0;
}

void Voice::applyGrab() noexcept
{
    grabPrevX = grabOffsetX;
    grabPrevY = grabOffsetY;
    grabOffsetX += grabSmoothing * (grabTargetX - grabOffsetX);
    grabOffsetY += grabSmoothing * (grabTargetY - grabOffsetY);

    for (std::uint32_t k = 0; k < numGrabbed; ++k)
    {
        const auto i = grabLump[k];
        const float w = grabWeight[k];
        // Inside the walls, or step()'s wall reflection would fight the hold.
        const Vec2 rest = topology.rest[i];
        const Vec2 target = rest + grabStart[k] + w * Vec2 { grabOffsetX, grabOffsetY };
        state.disp[i] = Vec2 { std::clamp (target.x, 0.0f, 1.0f), std::clamp (target.y, 0.0f, 1.0f) } - rest;
    }
}

void Voice::setForceField (float x, float y, float radius, float acceleration) noexcept
{
    fieldX = x;
    fieldY = y;
    fieldRadius = std::max (radius, 1.0e-3f);
    fieldAccel = acceleration;
    fieldActive = true;
}

void Voice::applyForceField() noexcept
{
    // Applied as a velocity kick of accelDt * a before the step: the same as an
    // extra force in the integrator, so it scales with the time mode like gravity.
    const float r = fieldRadius;
    const float accel = fieldAccel / std::max (params.mass, 1.0e-6f);

    // The field is a * w * d / sqrt(d^2 + soft^2), so its stiffness near the centre
    // is |a| / soft. Soft is at least r / 4 (smooth direction through the centre),
    // and large enough that stiffness * dt^2 <= 0.25, like the springs' stability
    // guard. That only bites at low physics rates (and in legacy mode), where a
    // strong pull would otherwise make the lumps it gathers explode.
    const float dt2 = stepParams.accelDt * stepParams.velDt;
    const float soft = std::max (0.25f * r, std::abs (accel) * dt2 / 0.25f);
    const float soft2 = soft * soft;
    const float kick = stepParams.accelDt * accel;

    for (std::uint32_t i = 0; i < topology.numLumps; ++i)
    {
        const Vec2 d = position (topology, state, i) - Vec2 { fieldX, fieldY };
        const float d2 = dot (d, d);
        if (d2 >= r * r)
            continue;
        const float w = 0.5f * (1.0f + std::cos (std::numbers::pi_v<float> * std::sqrt (d2) / r));
        const float g = kick * w * state.filterMask[i] / std::sqrt (d2 + soft2);   // free lumps only
        state.vel[i] += g * d * state.accelMask[i];
    }
}

void Voice::render (float* output, int numSamples) noexcept
{
    for (int i = 0; i < numSamples; ++i)
    {
        // Integer-valued accumulator: exact step timing for integer rates.
        stepPhase += physicsRate;
        if (stepPhase >= sampleRate)
        {
            stepPhase -= sampleRate;
            if (numGrabbed > 0)
                applyGrab();
            if (fieldActive)
                applyForceField();
            step (topology, state, stepParams);
            scan.capture (topology, state);
        }

        output[i] = highPass.process (scan.read (phase, phaseIncrement)) * volume;

        phase += phaseIncrement;
        if (phase >= 1.0)
            phase -= 1.0;
    }

    // A NaN never leaves the mesh or the filter by itself: start again from rest.
    if (! isFinite())
    {
        reset();
        std::fill (output, output + std::max (numSamples, 0), 0.0f);
    }
}

bool Voice::isFinite() const noexcept
{
    // x * 0 is 0 for any finite x, and NaN for infinities and NaNs.
    Vec2 sum {};
    for (std::uint32_t i = 0; i < topology.numLumps; ++i)
        sum += 0.0f * state.disp[i] + 0.0f * state.vel[i];
    return sum.x + sum.y == 0.0f && std::isfinite (highPass.y1) && std::isfinite (highPass.y2);
}

void Voice::HighPass::setup (double sr, double cutoffHz) noexcept
{
    const double w = std::tan (std::numbers::pi * cutoffHz / sr);
    const double norm = 1.0 / (1.0 + std::numbers::sqrt2 * w + w * w);
    b0 = norm;
    b1 = -2.0 * norm;
    b2 = norm;
    a1 = 2.0 * (w * w - 1.0) * norm;
    a2 = (1.0 - std::numbers::sqrt2 * w + w * w) * norm;
    reset();
}

float Voice::HighPass::process (float in) noexcept
{
    const double x0 = in;
    const double y0 = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1; x1 = x0;
    y2 = y1; y1 = y0;
    return (float) y0;
}

} // namespace slink
