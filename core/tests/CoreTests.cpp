// SlinkCore unit tests. No framework: each test is a function; CHECK records failures.

#include "slink/MeshBuilders.h"
#include "slink/Physics.h"
#include "slink/SoftClip.h"
#include "slink/Voice.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <numbers>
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

bool allFinite (const std::vector<slink::Vec2>& v)
{
    for (auto f : v)
        if (! std::isfinite (f.x) || ! std::isfinite (f.y))
            return false;
    return true;
}

float length (slink::Vec2 v) { return std::hypot (v.x, v.y); }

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
            maxForce = std::max ({ maxForce, std::abs (s.force[i].x), std::abs (s.force[i].y) });
    CHECK (maxForce < 1.0e-5f);

    // The free rings settle ~20% inwards, evenly.
    const auto r = std::hypot (t.rest[375].x - 0.5f, t.rest[375].y - 0.5f);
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
            drift = std::max (drift, length (s.disp[i]));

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
            CHECK (s.disp[i] == slink::Vec2 {});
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
    CHECK (allFinite (s.disp) && allFinite (s.vel));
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
        for (auto vel : s.vel)
            e += (double) vel.x * vel.x + (double) vel.y * vel.y;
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

// With no smoothing, a hard-hit mesh at the k limit must still die away in every
// edge mode. (Without neighbour damping its energy grows instead.)
void settlesWithoutSmoothing (slink::EdgeMode edges)
{
    slink::Voice v (slink::makeSpiderCross());
    v.prepare (48000.0, 1000.0);
    CHECK (v.getStepParams().neighbourDamping == 0.0f);   // none at the default settings
    slink::Params p;
    p.smoothing = 0.0f;
    v.setParams (p);
    v.velocitySensitivity = 1.0f;
    v.setEdgeMode (edges);
    CHECK (v.getStepParams().neighbourDamping > 0.0f);

    std::vector<float> out (480);
    const auto energyAfter = [&] (int blocks)
    {
        for (int b = 0; b < blocks; ++b)
            v.render (out.data(), 480);
        double e = 0.0;
        for (auto w : v.getState().vel)
            e += (double) dot (w, w);
        return e;
    };

    for (int hit = 0; hit < 6; ++hit)   // each is different noise: too little damping fails only some
    {
        v.reset();
        v.noteOn (60, 1.0f);
        const double early = energyAfter (100);   // 1 s
        const double late = energyAfter (2000);   // + 20 s
        CHECK (allFinite (v.getState().disp));
        CHECK (late < 1.0e-2 * early);
    }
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
    for (auto vel : s.vel)
        maxSpeed = std::max (maxSpeed, length (vel));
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
    v.setEdgeMode (slink::EdgeMode::free);
    v.noteOn (60, 1.0f);

    std::vector<float> out (480);
    for (int b = 0; b < 100; ++b)
        v.render (out.data(), 480);

    const auto& t = v.getTopology();
    const auto& s = v.getState();
    float moved = 0.0f;
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        if (t.defaultConstraints[i] != slink::Constraint::free)
            moved = std::max (moved, length (s.disp[i]));
    CHECK (moved > 1.0e-3f);   // the edges really were free

    v.setEdgeMode (slink::EdgeMode::pinned);
    for (int b = 0; b < 100; ++b)
        v.render (out.data(), 480);
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        if (t.defaultConstraints[i] == slink::Constraint::fixXY)
        {
            CHECK (s.disp[i] == slink::Vec2 {});
        }

    // reset() keeps the free-edges setting.
    v.setEdgeMode (slink::EdgeMode::free);
    v.reset();
    CHECK (v.getEdgeMode() == slink::EdgeMode::free);
    CHECK (s.moveMask[0] == 1.0f);
}

// Freed edges are pulled in by the zero-length springs the pins held against,
// with no note played: the settled rest shape balances only its free lumps.
void freedEdgesCollapse()
{
    slink::Voice v (slink::makeSpiderCross());
    v.prepare (48000.0, 1000.0);
    const auto& t = v.getTopology();
    const auto& s = v.getState();
    const auto radius = [&] (std::uint32_t i)
    {
        const auto p = slink::position (t, s, i);
        return std::hypot (p.x - 0.5f, p.y - 0.5f);
    };
    const std::uint32_t rim = t.numLumps - 1;
    const float rimAtRest = radius (rim);

    std::vector<float> out (480);
    for (int b = 0; b < 100; ++b)   // pinned: nothing moves
        v.render (out.data(), 480);
    CHECK (radius (rim) == rimAtRest);

    v.setEdgeMode (slink::EdgeMode::free);
    for (int b = 0; b < 500; ++b)   // 5 s, no notes
        v.render (out.data(), 480);
    CHECK (allFinite (s.disp));
    CHECK (radius (rim) < 0.5f * rimAtRest);
}

// Floating edges: no pins, but their pull stays. Silent and exactly still until
// played; then the edges move, the mesh keeps its shape and dies away.
void floatingEdges()
{
    slink::Voice v (slink::makeSpiderCross());
    v.prepare (48000.0, 1000.0);
    slink::Params p;
    p.integrator = slink::Integrator::timeScaled;
    p.friction = 0.98f;   // enough damping to settle within the test
    v.setParams (p);
    const auto& t = v.getTopology();
    const auto& s = v.getState();
    std::vector<float> out (480);
    const auto run = [&] (int blocks)
    {
        for (int b = 0; b < blocks; ++b)
            v.render (out.data(), 480);
    };
    const auto isEdge = [&] (std::uint32_t i) { return t.defaultConstraints[i] != slink::Constraint::free; };
    const auto largestEdgeMove = [&]
    {
        float d = 0.0f;
        for (std::uint32_t i = 0; i < t.numLumps; ++i)
            if (isEdge (i))
                d = std::max (d, length (s.disp[i]));
        return d;
    };
    const auto rimRadius = [&]   // mean, about the rim's own centre (the mesh can drift)
    {
        slink::Vec2 centre {};
        for (std::uint32_t i = t.numLumps - 50; i < t.numLumps; ++i)
            centre += (1.0f / 50.0f) * slink::position (t, s, i);
        float r = 0.0f;
        for (std::uint32_t i = t.numLumps - 50; i < t.numLumps; ++i)
            r += length (slink::position (t, s, i) - centre) / 50.0f;
        return r;
    };
    const auto energy = [&]
    {
        double e = 0.0;
        for (auto w : s.vel)
            e += (double) dot (w, w);
        return e;
    };

    v.setEdgeMode (slink::EdgeMode::floating);
    run (100);
    CHECK (std::all_of (s.disp.begin(), s.disp.end(), [] (slink::Vec2 d) { return d == slink::Vec2 {}; }));

    v.noteOn (60, 1.0f);
    run (100);
    const double early = energy();
    CHECK (largestEdgeMove() > 1.0e-3f);
    run (1000);   // 10 s
    CHECK (allFinite (s.disp));
    CHECK (energy() < 1.0e-3 * early);
    CHECK (rimRadius() > 0.45f);

    // Kept across reset(), and pinning puts the edges back exactly.
    v.reset();
    CHECK (v.getEdgeMode() == slink::EdgeMode::floating && s.holdTension);
    v.noteOn (60, 1.0f);
    run (100);
    v.setEdgeMode (slink::EdgeMode::pinned);
    run (100);
    CHECK (! s.holdTension && largestEdgeMove() == 0.0f);

    // A collapsed mesh is pushed open again.
    v.reset();
    v.setEdgeMode (slink::EdgeMode::free);
    run (300);
    CHECK (rimRadius() < 0.25f);
    v.setEdgeMode (slink::EdgeMode::floating);
    run (1000);
    std::printf ("     free -> floating: rim radius after 10 s %.3f (0.5 at rest)\n", rimRadius());
    CHECK (allFinite (s.disp));
    CHECK (rimRadius() > 0.4f);
}

// A NaN or infinity in the mesh gives one silent block, then the voice plays on.
void recoversFromNonFinite()
{
    for (const float bad : { std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity() })
        for (const bool inVelocity : { false, true })
        {
            slink::Voice v (slink::makeSpiderCross());
            v.prepare (48000.0, 1000.0);
            std::vector<float> out (480);
            v.noteOn (60, 1.0f);
            v.render (out.data(), 480);

            auto& s = v.getState();
            (inVelocity ? s.vel : s.disp)[300].x = bad;
            v.render (out.data(), 480);
            CHECK (std::all_of (out.begin(), out.end(), [] (float x) { return x == 0.0f; }));
            CHECK (std::all_of (s.disp.begin(), s.disp.end(), [] (slink::Vec2 d) { return d == slink::Vec2 {}; }));

            v.noteOn (60, 1.0f);
            v.render (out.data(), 480);
            CHECK (allFinite (out) && allFinite (s.disp) && allFinite (s.vel));
            CHECK (std::any_of (out.begin(), out.end(), [] (float x) { return std::abs (x) > 1.0e-3f; }));
        }
}

// A high note on a still mesh: energy below 20 kHz (at 48 kHz) that isn't at a
// harmonic of the note is aliasing. The note fits the analysis length exactly,
// so harmonic h lands in one bin, folded back if it is above Nyquist.
double scanAliasingDb (bool antiAliased)
{
    const auto t = slink::makeSpiderCross();
    slink::State s;
    slink::initState (t, s);
    slink::Random random;
    slink::hitNoise (s, t.scanPath, 0.1f, random);

    slink::ScanReader scan;
    scan.setAntiAliased (antiAliased);
    scan.prepare (t);
    scan.capture (t, s);
    scan.capture (t, s);

    constexpr int size = 16384, cycles = 713, audible = size * 20 / 48;   // 713 cycles = 2089 Hz, about C7
    std::vector<double> x;
    for (int i = -100; i < size; ++i)
    {
        const double phase = (double) (((i + size) * (long long) cycles) % size) / size;
        const float y = scan.read (phase, (double) cycles / size);
        if (i >= 0)   // the filter has filled up
            x.push_back (y);
    }

    double harmonic = 0.0, alias = 0.0;
    for (int h = 1; h <= 150; ++h)
    {
        int bin = (h * cycles) % size;
        bin = std::min (bin, size - bin);
        if (bin >= audible)
            continue;
        double re = 0.0, im = 0.0;
        for (int i = 0; i < size; ++i)
        {
            const double a = 2.0 * std::numbers::pi * (double) (((long long) i * bin) % size) / size;
            re += x[(size_t) i] * std::cos (a);
            im += x[(size_t) i] * std::sin (a);
        }
        (h * cycles < audible ? harmonic : alias) += re * re + im * im;
    }
    return 10.0 * std::log10 (alias / harmonic);
}

void scanAntiAliasing()
{
    const double raw = scanAliasingDb (false), clean = scanAliasingDb (true);
    std::printf ("     aliasing at 2.1 kHz: raw %.1f dB, anti-aliased %.1f dB\n", raw, clean);
    CHECK (raw > -15.0);     // the test can hear it
    CHECK (clean < -40.0);
}

// Apart from aliasing, anti-aliased reading is the raw one, latencySamples() later.
void scanLatency()
{
    const auto t = slink::makeSpiderCross();
    slink::State s;
    slink::initState (t, s);
    const auto n = t.scanPath.size();
    for (std::size_t i = 0; i < n; ++i)
        s.disp[t.scanPath[i]].y = 0.5f * (float) std::sin (2.0 * std::numbers::pi * (double) i / (double) n);

    slink::ScanReader raw, clean;
    raw.setAntiAliased (false);
    std::vector<float> a, b;
    for (auto* scan : { &raw, &clean })
    {
        scan->setMode (slink::ScanMode::yPosition);
        scan->prepare (t);
        scan->capture (t, s);
        scan->capture (t, s);
        for (int i = 0; i < 1000; ++i)
            (scan == &raw ? a : b).push_back (scan->read (std::fmod (i * 0.013, 1.0), 0.013));
    }

    const auto latency = (std::size_t) clean.latencySamples();
    CHECK (raw.latencySamples() == 0 && latency == 16);
    float worst = 0.0f, peak = 0.0f;
    for (std::size_t i = 100; i < b.size(); ++i)
    {
        worst = std::max (worst, std::abs (b[i] - a[i - latency]));
        peak = std::max (peak, std::abs (b[i]));
    }
    CHECK (peak > 0.1f);
    CHECK (worst < 0.01f * peak);
}

// Output protection: transparent at normal levels, never past full scale,
// smooth and symmetric in between.
void softClipper()
{
    float previous = -1.0f;
    for (int i = -7000; i <= 7000; ++i)   // +-70: past the largest gain (+36 dB)
    {
        const float x = 0.01f * (float) i;
        const float y = slink::softClip (x);
        CHECK (std::abs (y) <= 1.0f);
        CHECK (y >= previous);                       // never folds back
        CHECK (y - previous <= 0.0101f);             // no jumps: slope at most 1
        CHECK (y == -slink::softClip (-x));
        if (std::abs (x) < 0.7f)
            CHECK (y == x);
        previous = y;
    }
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
    const slink::Vec2 start = slink::position (t, s, centre);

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

    CHECK (std::abs (slink::position (t, s, centre).x - (start.x + 0.02f)) < 1.0e-5f);
    CHECK (std::abs (slink::position (t, s, centre).y - (start.y + 0.03f)) < 1.0e-5f);
    CHECK (s.moveMask[centre] == 0.0f);
    CHECK (length (s.disp[362]) > 1.0e-4f);   // just outside the patch

    v.release();
    CHECK (! v.isGrabbing());
    CHECK (s.moveMask[centre] == 1.0f && s.filterMask[centre] == 1.0f);
    CHECK (s.homeDisp[centre] == slink::Vec2 {});

    float peak = 0.0f;
    run (50, &peak);
    CHECK (allFinite (out) && allFinite (s.disp));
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
    CHECK (allFinite (s.disp));
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
    {
        const auto pos = slink::position (t, s, i);
        CHECK (pos.x >= 0.0f && pos.x <= 1.0f && pos.y >= 0.0f && pos.y <= 1.0f);
    }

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
                const float rx = t.rest[i].x - cx, ry = t.rest[i].y - cy;
                const float d = std::hypot (rx, ry);
                if (d < 0.02f || d > r || t.defaultConstraints[i] != slink::Constraint::free)
                    continue;
                sum += (s.disp[i].x * rx + s.disp[i].y * ry) / d;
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
        CHECK (allFinite (s.disp));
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
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        s.disp[i] = slink::Vec2 { 0.5f, 0.5f } - t.rest[i];

    const auto p = slink::resolve (slink::Params {}, 60.0);
    for (int i = 0; i < 100; ++i)
        slink::step (t, s, p);

    CHECK (allFinite (s.disp) && allFinite (s.vel));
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
        CHECK (s.disp[i] == slink::Vec2 {});
    }
}

// A straightforward double-precision version of step() on absolute positions,
// with springs scattered one at a time (the stage 1 algorithm).
struct ReferenceMesh
{
    std::vector<double> x, y, vx, vy, hx, hy;

    ReferenceMesh (const slink::Topology& t, const slink::State& s)
    {
        for (std::uint32_t i = 0; i < t.numLumps; ++i)
        {
            const auto p = slink::position (t, s, i);
            x.push_back (p.x);  y.push_back (p.y);
            vx.push_back (s.vel[i].x);  vy.push_back (s.vel[i].y);
            hx.push_back ((double) t.rest[i].x + s.homeDisp[i].x);
            hy.push_back ((double) t.rest[i].y + s.homeDisp[i].y);
        }
    }

    void step (const slink::Topology& t, const slink::State& s, const slink::StepParams& p)
    {
        const auto n = t.numLumps;
        std::vector<double> fx (n, 0.0), fy (n, 0.0);
        for (std::size_t i = 0; i < t.linA.size(); ++i)
        {
            const auto a = t.linA[i], b = t.linB[i];
            fx[a] += x[b] - x[a];  fy[a] += y[b] - y[a];
            fx[b] -= x[b] - x[a];  fy[b] -= y[b] - y[a];
        }
        for (std::size_t i = 0; i < t.nlA.size(); ++i)
        {
            const auto a = t.nlA[i], b = t.nlB[i];
            const double dx = x[b] - x[a], dy = y[b] - y[a];
            const double ff = t.nlRest[i] / std::max (std::hypot (dx, dy), 1.0e-12) - 1.0;
            fx[b] += ff * dx;  fy[b] += ff * dy;
            fx[a] -= ff * dx;  fy[a] -= ff * dy;
        }
        for (std::uint32_t i = 0; i < n; ++i)
        {
            const double free = s.filterMask[i];
            const double ax = (fx[i] * p.accelScale + p.gravAccelX + p.homingK * free * (hx[i] - x[i]) - p.homingC * free * vx[i]) * s.accelMask[i].x;
            const double ay = (fy[i] * p.accelScale + p.gravAccelY + p.homingK * free * (hy[i] - y[i]) - p.homingC * free * vy[i]) * s.accelMask[i].y;
            const double m = s.moveMask[i];
            const double nvx = p.damp * vx[i] + p.accelDt * ax, nvy = p.damp * vy[i] + p.accelDt * ay;
            x[i] += m * p.velDt * nvx;  vx[i] += m * (nvx - vx[i]);
            y[i] += m * p.velDt * nvy;  vy[i] += m * (nvy - vy[i]);
        }
        std::vector<double> avgX (n, 0.0), avgY (n, 0.0);
        for (std::uint32_t i = 0; i < n; ++i)
        {
            for (auto j = t.nbrStart[i]; j < t.nbrStart[i + 1]; ++j)
            {
                avgX[i] += x[t.nbrIndex[j]];
                avgY[i] += y[t.nbrIndex[j]];
            }
            avgX[i] *= t.nbrInvCount[i];
            avgY[i] *= t.nbrInvCount[i];
        }
        for (std::uint32_t i = 0; i < n; ++i)
        {
            if (t.nbrInvCount[i] == 0.0f)
                continue;
            // smoothBias in absolute terms: pull towards avg + bias - (avgRest - rest)
            double rax = 0.0, ray = 0.0;
            for (auto j = t.nbrStart[i]; j < t.nbrStart[i + 1]; ++j)
            {
                rax += t.rest[t.nbrIndex[j]].x;
                ray += t.rest[t.nbrIndex[j]].y;
            }
            const double offX = rax * t.nbrInvCount[i] - t.rest[i].x - t.smoothBias[i].x;
            const double offY = ray * t.nbrInvCount[i] - t.rest[i].y - t.smoothBias[i].y;
            const double amt = p.smoothing * s.filterMask[i];
            x[i] += amt * (avgX[i] - x[i] - offX);
            y[i] += amt * (avgY[i] - y[i] - offY);
        }
    }

    double maxError (const slink::Topology& t, const slink::State& s) const
    {
        double e = 0.0;
        for (std::uint32_t i = 0; i < t.numLumps; ++i)
        {
            const auto p = slink::position (t, s, i);
            e = std::max ({ e, std::abs (p.x - x[i]), std::abs (p.y - y[i]) });
        }
        return e;
    }
};

// A small square grid with natural-length springs along rows and columns and
// zero-length diagonals: row widths differ from the spider-cross's, so step()
// takes its generic (not unrolled) path.
slink::Topology makeTestGrid (int size)
{
    slink::TopologyBuilder b;
    const auto lump = [size] (int r, int c) { return (std::uint32_t) (r * size + c); };
    for (int r = 0; r < size; ++r)
        for (int c = 0; c < size; ++c)
        {
            const bool edge = r == 0 || c == 0 || r == size - 1 || c == size - 1;
            b.addLump (0.2 + 0.6 * c / (size - 1), 0.2 + 0.6 * r / (size - 1), edge ? slink::Constraint::fixXY : slink::Constraint::free);
        }
    for (int r = 0; r < size; ++r)
        for (int c = 0; c < size; ++c)
        {
            if (c + 1 < size) b.addSpring (lump (r, c), lump (r, c + 1));
            if (r + 1 < size) b.addSpring (lump (r, c), lump (r + 1, c));
            if (r + 1 < size && c + 1 < size) b.addZeroLengthSpring (lump (r, c), lump (r + 1, c + 1));
        }
    b.setConstraint (lump (1, 1), slink::Constraint::fixX);   // exercise the per-axis masks
    b.setConstraint (lump (1, 2), slink::Constraint::fixY);
    for (int c = 0; c < size; ++c)
        b.addToScanPath (lump (size / 2, c));
    return b.finalise();
}

// The gathered, displacement-based step() matches the scatter reference, on the
// unrolled spider-cross path and the generic path, with every force term on.
void gatherMatchesScatterReference()
{
    struct Case { const char* name; slink::Topology topology; };
    Case cases[] = { { "spider-cross settled", slink::makeSpiderCross() },
                     { "spider-cross built", slink::makeSpiderCross (50, 15, slink::RestShape::built) },
                     { "grid", makeTestGrid (9) } };

    CHECK (cases[0].topology.nlWidth == 2 && cases[0].topology.linWidth == 6);
    CHECK (cases[2].topology.nlWidth == 4 && cases[2].topology.linWidth == 2);

    for (auto& c : cases)
    {
        const auto& t = c.topology;
        slink::State s;
        slink::initState (t, s);
        slink::Random random;
        std::vector<std::uint32_t> all (t.numLumps);
        for (std::uint32_t i = 0; i < t.numLumps; ++i)
            all[i] = i;
        slink::hitNoise (s, all, 0.002f, random);

        slink::Params params;
        params.homing = 0.1f;
        params.gravityY = -0.001f;
        params.smoothing = 0.05f;
        const auto p = slink::resolve (params, 60.0);

        ReferenceMesh ref (t, s);
        for (int i = 0; i < 20; ++i)
        {
            slink::step (t, s, p);
            ref.step (t, s, p);
        }
        const double err = ref.maxError (t, s);
        if (err >= 2.0e-6)
            std::printf ("  %s: max error %g\n", c.name, err);
        CHECK (err < 2.0e-6);   // float rounding over 20 steps; the hit is 0.002
    }
}

// Displacement storage: at audio rate a time-scaled mesh comes properly to rest,
// decaying exponentially without a floor. (With absolute positions, each step's
// motion fell below float resolution near 0.5 and left a limit cycle with a
// residual speed of ~6.5e-5.)
void settlesBelowFloatFloor()
{
    slink::Voice v (slink::makeSpiderCross());
    v.prepare (48000.0, 48000.0);
    auto p = v.getParams();
    p.integrator = slink::Integrator::timeScaled;
    p.friction = 0.8f;
    v.setParams (p);

    v.noteOn (60, 1.0f);
    std::vector<float> out (480);
    for (int b = 0; b < 1000; ++b)   // 10 s
        v.render (out.data(), 480);

    float maxSpeed = 0.0f, maxDisp = 0.0f;
    for (auto vel : v.getState().vel)
        maxSpeed = std::max (maxSpeed, length (vel));
    for (auto d : v.getState().disp)
        maxDisp = std::max (maxDisp, length (d));
    if (maxSpeed >= 1.0e-9f)
        std::printf ("  residual speed %g, displacement %g\n", maxSpeed, maxDisp);
    CHECK (maxSpeed < 1.0e-9f);
    CHECK (maxDisp < 1.0e-9f);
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
        { "settles without smoothing (pinned)",        [] { settlesWithoutSmoothing (slink::EdgeMode::pinned); } },
        { "settles without smoothing (free)",          [] { settlesWithoutSmoothing (slink::EdgeMode::free); } },
        { "settles without smoothing (floating)",      [] { settlesWithoutSmoothing (slink::EdgeMode::floating); } },
        { "homing comes to rest",                      homingComesToRest },
        { "excitations and scan modes",                excitationsAndScanModes },
        { "free edges round trip",                     freeEdgesRoundTrip },
        { "freed edges collapse with no note",         freedEdgesCollapse },
        { "floating edges",                            floatingEdges },
        { "recovers from NaN and infinity",            recoversFromNonFinite },
        { "scan reading is anti-aliased",              scanAntiAliasing },
        { "scan latency",                              scanLatency },
        { "soft clipper",                              softClipper },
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
        { "gather step matches scatter reference",     gatherMatchesScatterReference },
        { "settles below the float floor (48 kHz)",    settlesBelowFloatFloor },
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
