// SlinkCore unit tests. No framework: each test is a function; CHECK records failures.

#include "slink/MeshBuilders.h"
#include "slink/Physics.h"
#include "slink/Voice.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

namespace
{

int failures = 0;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (! (cond)) { std::printf ("  FAILED: %s  (%s:%d)\n", #cond, __FILE__, __LINE__); ++failures; } \
    } while (false)

bool allFinite (const std::vector<float>& v)
{
    for (auto f : v)
        if (! std::isfinite (f))
            return false;
    return true;
}

void spiderCrossLayout()
{
    const auto t = slink::makeSpiderCross (50, 15);

    CHECK (t.numLumps == 750);
    CHECK (t.numSprings() == 2850);
    CHECK (t.linA.size() == 2100);   // spokes + both diagonals
    CHECK (t.nlA.size() == 750);     // rings
    CHECK (t.scanPath.size() == 50);
    CHECK (t.scanPath.front() == 350 && t.scanPath.back() == 399);   // ring 7

    int pinned = 0;
    for (auto c : t.defaultConstraints)
        pinned += c == slink::Constraint::fixXY ? 1 : 0;
    CHECK (pinned == 100);           // inner and outer rings

    CHECK (t.nbrIndex.size() == 2 * t.numSprings());
    auto degree = [&] (std::uint32_t i) { return t.nbrStart[i + 1] - t.nbrStart[i]; };
    CHECK (degree (0) == 5);         // inner ring: 2 ring + 1 spoke + 2 diagonals
    CHECK (degree (360) == 8);       // middle: 2 ring + 2 spokes + 4 diagonals
    CHECK (degree (749) == 5);       // outer ring

    // Ring springs keep their natural length: chord of the ring.
    const double expected = 2.0 * (1.0 / 30.0) * std::sin (3.14159265358979 / 50.0);
    CHECK (std::abs (t.nlRest[0] - expected) < 1.0e-6);
}

void settledShapeIsInBalance()
{
    const auto t = slink::makeSpiderCross();
    slink::State s;
    slink::initState (t, s);

    slink::Params params;
    params.smoothing = 0.0f;
    slink::step (t, s, slink::resolve (params, 60.0));

    float maxForce = 0.0f;
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        if (t.defaultConstraints[i] == slink::Constraint::free)
            maxForce = std::max ({ maxForce, std::abs (s.fx[i]), std::abs (s.fy[i]) });
    CHECK (maxForce < 1.0e-5f);

    // The free rings settle ~20% inwards, evenly.
    const auto r = std::hypot (t.restX[375] - 0.5f, t.restY[375] - 0.5f);
    CHECK (std::abs (r - 0.21465f) < 1.0e-4f);
}

void startsAtStandstill()
{
    for (auto shape : { slink::RestShape::settled, slink::RestShape::built })
    {
        slink::Voice v (slink::makeSpiderCross (50, 15, shape));
        v.prepare (48000.0, 1000.0);

        std::vector<float> out (480);
        float peak = 0.0f;
        for (int b = 0; b < 1000; ++b)   // 10 s, no notes
        {
            v.render (out.data(), (int) out.size());
            for (auto x : out)
                peak = std::max (peak, std::abs (x));
        }

        float drift = 0.0f;
        const auto& t = v.getTopology();
        const auto& s = v.getState();
        for (std::uint32_t i = 0; i < t.numLumps; ++i)
            drift = std::max (drift, std::hypot (s.x[i] - t.restX[i], s.y[i] - t.restY[i]));

        if (shape == slink::RestShape::settled)
        {
            CHECK (drift < 1.0e-5f);   // perfectly still
            CHECK (peak < 1.0e-5f);    // silent
        }
        else
        {
            CHECK (drift > 1.0e-2f);   // the built shape visibly settles (reference-model behaviour)
        }
    }
}

void pinnedLumpsStayPut()
{
    slink::Voice v (slink::makeSpiderCross());
    v.prepare (48000.0, 1000.0);

    std::vector<float> out (512);
    for (int b = 0; b < 200; ++b)
    {
        if (b % 20 == 0)
            v.noteOn (60, 1.0f);
        v.render (out.data(), (int) out.size());
    }

    const auto& t = v.getTopology();
    const auto& s = v.getState();
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        if (t.defaultConstraints[i] == slink::Constraint::fixXY)
        {
            CHECK (s.x[i] == t.restX[i]);
            CHECK (s.y[i] == t.restY[i]);
        }
}

void stableAtAudioRate (slink::Integrator integrator)
{
    slink::Voice v (slink::makeSpiderCross());
    v.prepare (48000.0, 48000.0);
    auto p = v.getParams();
    p.integrator = integrator;
    v.setParams (p);

    std::vector<float> out (480);
    bool finite = true;
    float peak = 0.0f;
    for (int b = 0; b < 100; ++b)   // 1 s of audio, 48000 physics steps
    {
        if (b % 25 == 0)
            v.noteOn (48 + b / 25, 1.0f);
        v.render (out.data(), (int) out.size());
        finite = finite && allFinite (out);
        for (auto s : out)
            peak = std::max (peak, std::abs (s));
    }

    const auto& s = v.getState();
    CHECK (finite);
    CHECK (allFinite (s.x) && allFinite (s.y) && allFinite (s.vx) && allFinite (s.vy));
    CHECK (peak > 1.0e-4f);   // it actually made a sound
    CHECK (peak <= 1.0f);
}

// The stability guard: with extreme settings (k far above the limit, light mass,
// no smoothing) and maximum-velocity hits, heavy damping must still bring the
// mesh to rest. An unstable integrator keeps pumping energy in.
void stabilityGuardHolds (slink::Integrator integrator, double physicsRate)
{
    const auto t = slink::makeSpiderCross();
    slink::Voice v (t);
    v.prepare (48000.0, physicsRate);
    slink::Params p;
    p.integrator = integrator;
    p.springConstant = 1.0e7f;   // always clamped
    p.mass = 0.1f;
    p.smoothing = 0.0f;
    p.friction = 0.95f;
    v.setParams (p);
    v.velocitySensitivity = 1.0f;

    auto energy = [&]
    {
        const auto& s = v.getState();
        double e = 0;
        for (size_t i = 0; i < s.x.size(); ++i)
            e += (double) s.vx[i] * s.vx[i] + (double) s.vy[i] * s.vy[i];
        return std::isfinite (e) ? e : 1e30;
    };

    std::vector<float> out (480);
    const int hitBlocks = std::max (25, (int) std::ceil (15.0 / physicsRate * 48000 / 480));
    for (int h = 0; h < 8; ++h)
    {
        v.noteOn (48 + h, 1.0f);
        for (int b = 0; b < hitBlocks; ++b)
            v.render (out.data(), 480);
    }
    const double after = energy();

    const double seconds = std::max (5.0, 3000.0 / physicsRate);   // >= 300 reference steps of damping in time-scaled mode
    for (int b = 0; b < (int) (seconds * 100); ++b)
        v.render (out.data(), 480);

    CHECK (v.getStepParams().springConstant < p.springConstant);   // the guard clamped it
    CHECK (energy() < std::max (0.01 * after, 1.0e-9));
}

// Homing is a damped spring to home: after a hit, the mesh returns to rest with
// zero velocity (the reference model's position blend left a residual velocity).
void homingComesToRest()
{
    slink::Voice v (slink::makeSpiderCross());
    v.prepare (48000.0, 1000.0);
    auto p = v.getParams();
    p.integrator = slink::Integrator::timeScaled;
    p.homing = 0.2f;
    p.gravityY = -0.01f;   // a constant force homing has to hold against
    p.smoothing = 0.0f;    // smoothing is still a position blend: it leaves ~3e-5 here (ToDo.md)
    v.setParams (p);
    v.noteOn (60, 1.0f);

    std::vector<float> out (480);
    for (int b = 0; b < 1000; ++b)
        v.render (out.data(), 480);

    float maxSpeed = 0.0f;
    const auto& s = v.getState();
    for (size_t i = 0; i < s.x.size(); ++i)
        maxSpeed = std::max (maxSpeed, std::hypot (s.vx[i], s.vy[i]));
    CHECK (maxSpeed < 1.0e-5f);
}

// Every excitation and scan mode makes a sound and stays finite.
void excitationsAndScanModes()
{
    for (auto e : { slink::Excitation::noise, slink::Excitation::sine, slink::Excitation::strike })
        for (auto m : { slink::ScanMode::displacement, slink::ScanMode::speed, slink::ScanMode::springForce, slink::ScanMode::yPosition })
        {
            slink::Voice v (slink::makeSpiderCross());
            v.prepare (48000.0, 1000.0);
            v.excitation = e;
            v.harmonicX = 2;
            v.harmonicY = 1;
            v.setScanMode (m);

            std::vector<float> out (48000);
            v.noteOn (60, 1.0f);
            v.render (out.data(), (int) out.size());

            float peak = 0.0f;
            for (auto x : out)
                peak = std::max (peak, std::abs (x));
            CHECK (allFinite (out));
            CHECK (peak > 1.0e-4f);
        }
}

// Freeing the edges releases the pins; re-pinning puts them back exactly at rest.
void freeEdgesRoundTrip()
{
    slink::Voice v (slink::makeSpiderCross());
    v.prepare (48000.0, 1000.0);
    v.setFreeEdges (true);
    v.noteOn (60, 1.0f);

    std::vector<float> out (480);
    for (int b = 0; b < 100; ++b)
        v.render (out.data(), 480);

    const auto& t = v.getTopology();
    const auto& s = v.getState();
    float moved = 0.0f;
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        if (t.defaultConstraints[i] != slink::Constraint::free)
            moved = std::max (moved, std::hypot (s.x[i] - t.restX[i], s.y[i] - t.restY[i]));
    CHECK (moved > 1.0e-3f);   // the edges really were free

    v.setFreeEdges (false);
    for (int b = 0; b < 100; ++b)
        v.render (out.data(), 480);
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        if (t.defaultConstraints[i] == slink::Constraint::fixXY)
        {
            CHECK (s.x[i] == t.restX[i]);
            CHECK (s.y[i] == t.restY[i]);
        }

    // reset() keeps the free-edges setting.
    v.setFreeEdges (true);
    v.reset();
    CHECK (v.getFreeEdges());
    CHECK (s.moveMask[0] == 1.0f);
}

// Touch: a grabbed patch follows the drag, pulls its neighbours through the
// springs, and plucks the mesh on release without disturbing homes or masks.
void grabDragRelease (slink::Integrator integrator, double physicsRate)
{
    slink::Voice v (slink::makeSpiderCross());
    v.prepare (48000.0, physicsRate);
    auto p = v.getParams();
    p.integrator = integrator;
    v.setParams (p);

    const auto& t = v.getTopology();
    const auto& s = v.getState();
    const std::uint32_t centre = 360;   // on the scan ring
    const float x0 = s.x[centre], y0 = s.y[centre];

    std::vector<float> out (480);
    auto run = [&] (int blocks, float* peak = nullptr)
    {
        for (int b = 0; b < blocks; ++b)
        {
            v.render (out.data(), (int) out.size());
            if (peak != nullptr)
                for (auto x : out)
                    *peak = std::max (*peak, std::abs (x));
        }
    };

    v.grab (centre, 0.05f);
    CHECK (v.isGrabbing());
    v.dragTo (0.02f, 0.03f);
    run (20);   // 0.2 s: the 5 ms drag smoothing has converged

    CHECK (std::abs (s.x[centre] - (x0 + 0.02f)) < 1.0e-5f);
    CHECK (std::abs (s.y[centre] - (y0 + 0.03f)) < 1.0e-5f);
    CHECK (s.moveMask[centre] == 0.0f);
    CHECK (std::hypot (s.x[362] - t.restX[362], s.y[362] - t.restY[362]) > 1.0e-4f);   // just outside the patch

    v.release();
    CHECK (! v.isGrabbing());
    CHECK (s.moveMask[centre] == 1.0f && s.filterMask[centre] == 1.0f);
    CHECK (s.homeX[centre] == t.restX[centre] && s.homeY[centre] == t.restY[centre]);

    float peak = 0.0f;
    run (50, &peak);
    CHECK (allFinite (out) && allFinite (s.x) && allFinite (s.y));
    CHECK (peak > 1.0e-3f);   // released stretch = pluck

    // A pinned lump can't be grabbed (its neighbours within a tiny radius neither).
    v.grab (0, 1.0e-4f);
    CHECK (! v.isGrabbing());

    // Fling: a fast drag released mid-flight stays finite and inside the walls.
    v.grab (centre, 0.08f);
    for (int b = 0; b < 10; ++b)
    {
        v.dragTo (0.04f * (float) b, -0.03f * (float) b);
        run (1);
    }
    v.release();
    run (100);
    CHECK (allFinite (s.x) && allFinite (s.y));
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        CHECK (s.x[i] >= 0.0f && s.x[i] <= 1.0f && s.y[i] >= 0.0f && s.y[i] <= 1.0f);

    // reset() drops a grab in progress.
    v.grab (centre, 0.05f);
    v.reset();
    CHECK (! v.isGrabbing());
    CHECK (s.moveMask[centre] == 1.0f);
}

// Touch: a push field moves nearby lumps away from its centre, a pull field
// towards it; both leave the mesh ringing when released, and reset() clears them.
void forceFieldPushesAndPulls (slink::Integrator integrator, double physicsRate)
{
    for (float accel : { 0.1f, -0.1f })
    {
        slink::Voice v (slink::makeSpiderCross());
        v.prepare (48000.0, physicsRate);
        auto p = v.getParams();
        p.integrator = integrator;
        v.setParams (p);

        const auto& t = v.getTopology();
        const auto& s = v.getState();
        const float cx = 0.767f, cy = 0.5f, r = 0.08f;   // on the scan ring

        // Mean radial displacement of the free lumps inside the field.
        auto radial = [&]
        {
            double sum = 0.0;
            int count = 0;
            for (std::uint32_t i = 0; i < t.numLumps; ++i)
            {
                const float rx = t.restX[i] - cx, ry = t.restY[i] - cy;
                const float d = std::hypot (rx, ry);
                if (d < 0.02f || d > r || t.defaultConstraints[i] != slink::Constraint::free)
                    continue;
                sum += ((s.x[i] - t.restX[i]) * rx + (s.y[i] - t.restY[i]) * ry) / d;
                ++count;
            }
            return count > 0 ? sum / count : 0.0;
        };

        v.setForceField (cx, cy, r, accel);
        CHECK (v.hasForceField());
        std::vector<float> out (480);
        for (int b = 0; b < 30; ++b)
            v.render (out.data(), (int) out.size());
        CHECK (accel > 0 ? radial() > 1.0e-4 : radial() < -1.0e-4);

        v.clearForceField();
        float peak = 0.0f;
        for (int b = 0; b < 50; ++b)
        {
            v.render (out.data(), (int) out.size());
            for (auto x : out)
                peak = std::max (peak, std::abs (x));
        }
        CHECK (allFinite (s.x) && allFinite (s.y));
        CHECK (peak > 1.0e-4f);

        v.setForceField (cx, cy, r, accel);
        v.reset();
        CHECK (! v.hasForceField());
    }
}

void timeScaledMatchesLegacyAtReferenceRate()
{
    auto run = [] (slink::Integrator integrator)
    {
        slink::Voice v (slink::makeSpiderCross());
        v.prepare (48000.0, slink::referencePhysicsRateHz);
        auto p = v.getParams();
        p.integrator = integrator;
        v.setParams (p);

        std::vector<float> all, out (256);
        for (int b = 0; b < 400; ++b)
        {
            if (b % 50 == 0)
                v.noteOn (60, 0.8f);
            v.render (out.data(), (int) out.size());
            all.insert (all.end(), out.begin(), out.end());
        }
        return all;
    };

    const auto a = run (slink::Integrator::legacy);
    const auto b = run (slink::Integrator::timeScaled);
    float maxDiff = 0.0f;
    for (size_t i = 0; i < a.size(); ++i)
        maxDiff = std::max (maxDiff, std::abs (a[i] - b[i]));
    CHECK (maxDiff < 1.0e-6f);
}

void deterministic()
{
    auto run = []
    {
        slink::Voice v (slink::makeSpiderCross());
        v.prepare (44100.0, 4000.0);
        std::vector<float> all, out (128);
        for (int b = 0; b < 300; ++b)
        {
            if (b % 40 == 0)
                v.noteOn (55 + b / 40, 0.7f);
            v.render (out.data(), (int) out.size());
            all.insert (all.end(), out.begin(), out.end());
        }
        return all;
    };

    CHECK (run() == run());
}

void coincidentLumpsStayFinite()
{
    const auto t = slink::makeSpiderCross (8, 4);
    slink::State s;
    slink::initState (t, s);
    slink::releaseAllConstraints (s);

    // Put every lump in the same place: every spring has zero length.
    std::fill (s.x.begin(), s.x.end(), 0.5f);
    std::fill (s.y.begin(), s.y.end(), 0.5f);

    const auto p = slink::resolve (slink::Params {}, 60.0);
    for (int i = 0; i < 100; ++i)
        slink::step (t, s, p);

    CHECK (allFinite (s.x) && allFinite (s.y) && allFinite (s.vx) && allFinite (s.vy));
}

void driftModeHasNoSpringForce()
{
    const auto t = slink::makeSpiderCross();
    slink::State s;
    slink::initState (t, s);

    slink::Params params;
    params.springsOn = false;
    params.smoothing = 0.0f;
    const auto p = slink::resolve (params, 60.0);

    for (int i = 0; i < 100; ++i)
        slink::step (t, s, p);

    for (std::uint32_t i = 0; i < t.numLumps; ++i)
    {
        CHECK (s.x[i] == t.restX[i]);
        CHECK (s.y[i] == t.restY[i]);
    }
}

} // namespace

int main()
{
    const std::vector<std::pair<const char*, std::function<void()>>> tests {
        { "spider-cross layout",                       spiderCrossLayout },
        { "settled shape is in force balance",         settledShapeIsInBalance },
        { "starts at standstill (settled)",            startsAtStandstill },
        { "pinned lumps stay put",                     pinnedLumpsStayPut },
        { "stable at audio rate (legacy)",             [] { stableAtAudioRate (slink::Integrator::legacy); } },
        { "stable at audio rate (time-scaled)",        [] { stableAtAudioRate (slink::Integrator::timeScaled); } },
        { "stability guard (legacy, 60 Hz)",           [] { stabilityGuardHolds (slink::Integrator::legacy, 60.0); } },
        { "stability guard (legacy, 48 kHz)",          [] { stabilityGuardHolds (slink::Integrator::legacy, 48000.0); } },
        { "stability guard (time-scaled, 250 Hz)",     [] { stabilityGuardHolds (slink::Integrator::timeScaled, 250.0); } },
        { "stability guard (time-scaled, 48 kHz)",     [] { stabilityGuardHolds (slink::Integrator::timeScaled, 48000.0); } },
        { "homing comes to rest",                      homingComesToRest },
        { "excitations and scan modes",                excitationsAndScanModes },
        { "free edges round trip",                     freeEdgesRoundTrip },
        { "grab, drag, release (time-scaled, 1 kHz)",  [] { grabDragRelease (slink::Integrator::timeScaled, 1000.0); } },
        { "grab, drag, release (time-scaled, 48 kHz)", [] { grabDragRelease (slink::Integrator::timeScaled, 48000.0); } },
        { "grab, drag, release (legacy, 60 Hz)",       [] { grabDragRelease (slink::Integrator::legacy, 60.0); } },
        { "force field (time-scaled, 1 kHz)",          [] { forceFieldPushesAndPulls (slink::Integrator::timeScaled, 1000.0); } },
        { "force field (time-scaled, 48 kHz)",         [] { forceFieldPushesAndPulls (slink::Integrator::timeScaled, 48000.0); } },
        { "force field (legacy, 60 Hz)",               [] { forceFieldPushesAndPulls (slink::Integrator::legacy, 60.0); } },
        { "time-scaled == legacy at reference rate",   timeScaledMatchesLegacyAtReferenceRate },
        { "deterministic",                             deterministic },
        { "coincident lumps stay finite",              coincidentLumpsStayFinite },
        { "drift mode has no spring force",            driftModeHasNoSpringForce },
    };

    for (auto& [name, fn] : tests)
    {
        const int before = failures;
        fn();
        std::printf ("%s %s\n", failures == before ? "PASS" : "FAIL", name);
    }

    std::printf ("\n%s (%d failure%s)\n", failures == 0 ? "ALL PASSED" : "FAILURES", failures, failures == 1 ? "" : "s");
    return failures == 0 ? 0 : 1;
}
