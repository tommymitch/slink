#include "slink/Physics.h"

#include <algorithm>
#include <cmath>
#include <type_traits>

namespace slink
{

namespace
{
    double stepDt (const Params& p, double physicsRateHz)
    {
        if (p.integrator == Integrator::legacy)
            return 0.5;
        return 0.5 * referencePhysicsRateHz / std::max (physicsRateHz, 1.0);
    }

    // How the time-scaled stability limit (and the damping that goes with it)
    // falls as the rate rises.
    double rateFactor (const Params& p, double physicsRateHz)
    {
        if (p.integrator == Integrator::legacy)
            return 1.0;
        return std::min (1.0, std::pow (referencePhysicsRateHz / std::max (physicsRateHz, 1.0), 0.4));
    }
}

float maxStableSpringConstant (const Params& p, double physicsRateHz) noexcept
{
    // Empirical limit on (k / m) * dt^2, measured by bisection on the 50x15
    // spider-cross with repeated maximum-velocity hits (see ToDo.md, stage 1b):
    //   legacy: ~0.3 with strong damping, lower with light damping; less
    //   smoothing lowers it (energy creeps up with no smoothing above ~0.1).
    //   time-scaled: falls as the rate rises (0.32 at 60 Hz, 0.16 at 1 kHz,
    //   0.044 at 48 kHz), because per-step damping and smoothing shrink.
    // These constants were validated over 720 cases (both modes, 30 Hz to
    // 48 kHz, k up to 1e7, m 0.1-10, smoothing 0-0.1, light and heavy damping).
    const double smoothingFactor = std::clamp ((double) p.smoothing / 0.01, 0.0, 1.0);
    const double c = (0.1 + 0.1 * smoothingFactor) * rateFactor (p, physicsRateHz);   // 0.2 at smoothing >= 0.01: exactly the k = 0.8 default

    const double dt = stepDt (p, physicsRateHz);
    return (float) (std::max ((double) p.mass, 1.0e-6) * c / (dt * dt));
}

StepParams resolve (const Params& p, double physicsRateHz)
{
    const double legacyDamp = (1.0 + 3.0 * (double) p.friction) / 4.0;
    const double invMass = 1.0 / std::max ((double) p.mass, 1.0e-6);

    StepParams s {};
    s.springConstant = p.stabilityGuard ? std::min (p.springConstant, maxStableSpringConstant (p, physicsRateHz))
                                        : p.springConstant;
    s.accelScale = (float) ((double) s.springConstant * invMass);
    s.gravAccelX = (float) ((double) p.gravityX * invMass);
    s.gravAccelY = (float) ((double) p.gravityY * invMass);
    s.wallBounce = p.wallBounce;
    s.minCompression = p.minCompression;
    s.springsOn  = p.springsOn;

    // Homing is a force, so it is the same in both time modes and at every rate.
    // K <= 0.5 and C <= 1.42 stay well inside the stable range at dt = 0.5.
    s.homingK = 0.5f * std::clamp (p.homing, 0.0f, 1.0f);
    s.homingC = 2.0f * std::sqrt (s.homingK);

    if (p.stabilityGuard && p.springsOn)
    {
        // Measured with maximum-velocity hits at the k limit and no smoothing:
        // free edges need the most. 0.003 per step still left 2 hits in 8 ringing
        // for ever, 0.004 settled them all; 0.005 leaves some margin.
        const double lackOfSmoothing = 1.0 - (double) std::clamp (p.smoothing / 0.01f, 0.0f, 1.0f);   // in float: exactly 0 at the default
        const double nearLimit = std::clamp ((double) s.springConstant / (double) maxStableSpringConstant (p, physicsRateHz), 0.0, 1.0);
        s.neighbourDamping = (float) (0.005 * lackOfSmoothing * nearLimit * rateFactor (p, physicsRateHz));
    }

    if (p.integrator == Integrator::legacy)
    {
        s.damp      = (float) legacyDamp;
        s.accelDt   = 0.5f;
        s.velDt     = 0.5f;
        s.smoothing = p.smoothing;
    }
    else
    {
        // r steps of the reference model happen per step at this rate.
        const double r = referencePhysicsRateHz / std::max (physicsRateHz, 1.0);
        s.damp      = (float) std::pow (legacyDamp, r);
        s.accelDt   = (float) (0.5 * r);
        s.velDt     = (float) (0.5 * r);
        s.smoothing = (float) (1.0 - std::pow (1.0 - (double) p.smoothing, r));
    }

    return s;
}

namespace
{
    // Row widths, either fixed at compile time (fully unrolled loops) or not.
    template <std::uint32_t N>
    struct Fixed { constexpr operator std::uint32_t() const noexcept { return N; } };

    struct Dynamic
    {
        std::uint32_t n;
        constexpr operator std::uint32_t() const noexcept { return n; }
    };

    /** Sum of the displacements in row slots [first, first + count), in two
        interleaved accumulators (independent adds run in parallel). */
    template <typename Count>
    inline Vec2 sumSlots (const Vec2* __restrict u, const std::uint16_t* r, std::uint32_t first, Count count) noexcept
    {
        Vec2 a0 {}, a1 {};
        std::uint32_t s = 0;
        for (; s + 1 < (std::uint32_t) count; s += 2)
        {
            a0 += u[r[first + s]];
            a1 += u[r[first + s + 1]];
        }
        if (s < (std::uint32_t) count)
            a0 += u[r[first + s]];
        return a0 + a1;
    }

    /** 1. Spring forces (without k), gathered per lump from its row: no two lumps
        write the same force, so there are no scatter conflicts. */
    template <typename NlWidth, typename LinWidth>
    void gatherSpringForces (const Topology& t, State& s, float minCompression, NlWidth nlWidth, LinWidth linWidth) noexcept
    {
        const auto n = t.numLumps;
        const std::uint32_t rowWidth = (std::uint32_t) nlWidth + (std::uint32_t) linWidth;
        const Vec2* __restrict u = s.disp.data();
        Vec2* __restrict f = s.force.data();
        const std::uint16_t* rows = t.row.data();
        const Vec2* __restrict restForce = (s.holdTension ? t.heldRestForce : t.restForce).data();
        const Vec2* __restrict nlDelta = t.nlSlotDelta.data();
        const float* __restrict nlRest = t.nlSlotRest.data();

        for (std::uint32_t i = 0; i < n; ++i)
        {
            const std::uint16_t* r = rows + (std::size_t) i * rowWidth;
            const Vec2 ui = u[i];

            // Non-linear springs: the force on i is (1 - rest / len) * d, d = x_j - x_i.
            // Unused slots have d = 0, so they add nothing.
            Vec2 fi {};
            for (std::uint32_t q = 0; q < (std::uint32_t) nlWidth; ++q)
            {
                const auto slot = (std::size_t) i * (std::uint32_t) nlWidth + q;
                const Vec2 d = (u[r[q]] - ui) + nlDelta[slot];
                const float len = std::sqrt (dot (d, d));
                // Optionally capped below minCompression * rest (stiffness grows
                // without bound as a spring collapses).
                const float ff = 1.0f - nlRest[slot] / std::max (len, minCompression * nlRest[slot] + 1.0e-12f);
                fi += ff * d;
            }

            // Linear springs: sum of x_j - x_i = sum of u_j - u_i (+ the rest term in
            // restForce). Unused slots point at i, so they add u_i - u_i = 0.
            fi += sumSlots (u, r, nlWidth, linWidth) - (float) (std::uint32_t) linWidth * ui;

            // Added last: at rest the sum so far is exactly the non-linear force, and
            // a settled mesh's restForce is exactly its negative, so the net is 0.
            fi += restForce[i];

            f[i] = fi;
        }
    }

    /** 2. Symplectic Euler from disp into next, bouncing off the walls of the unit
        square. No gathers, so it vectorises. Compiled with and without homing,
        so homing costs nothing when it is off. */
    template <bool withHoming>
    void integrate (const Topology& t, State& s, const StepParams& p) noexcept
    {
        const auto n = t.numLumps;
        const Vec2* __restrict u = s.disp.data();
        const Vec2* __restrict f = s.force.data();
        const Vec2* __restrict rest = t.rest.data();
        const Vec2* __restrict home = s.homeDisp.data();
        const Vec2* __restrict accelMask = s.accelMask.data();
        const float* __restrict moveMask = s.moveMask.data();
        const float* __restrict freeMask = s.filterMask.data();
        Vec2* __restrict v = s.vel.data();
        Vec2* __restrict out = s.next.data();

        const float k = p.accelScale, damp = p.damp, aDt = p.accelDt, vDt = p.velDt, bounce = p.wallBounce;
        const Vec2 gravity { p.gravAccelX, p.gravAccelY };

        auto wall = [bounce] (float pos, float restPos, float& disp, float& vel) noexcept
        {
            const bool lo = pos < 0.0f, hi = pos > 1.0f;
            const float reflected = lo ? -pos : (hi ? 2.0f - pos : pos);
            disp = (lo || hi) ? reflected - restPos : disp;
            vel  = (lo || hi) ? -vel * bounce : vel;
        };

        for (std::uint32_t i = 0; i < n; ++i)
        {
            Vec2 a = k * f[i] + gravity;
            if constexpr (withHoming)
            {
                // A critically damped spring to home, on free lumps only. (The
                // reference model blended position towards home instead; where
                // springs or gravity hold a lump away from home that leaves a
                // constant velocity that never decays.)
                a += (p.homingK * freeMask[i]) * (home[i] - u[i]) - (p.homingC * freeMask[i]) * v[i];
            }
            a = a * accelMask[i];

            const float m = moveMask[i];
            const Vec2 v0 = v[i];
            const Vec2 nv = damp * v0 + aDt * a;
            Vec2 du = u[i] + (m * vDt) * nv;
            Vec2 dv = v0 + m * (nv - v0);

            const Vec2 pos = rest[i] + du;
            wall (pos.x, rest[i].x, du.x, dv.x);
            wall (pos.y, rest[i].y, du.y, dv.y);

            out[i] = du;
            v[i] = dv;
        }
    }

    /** 3. Smoothing: mixes each free lump of next towards the average of its
        neighbours (all computed from next, then applied: Jacobi, as in the
        reference model), writing the result back to disp. */
    template <typename RowWidth>
    void smooth (const Topology& t, State& s, float amount, RowWidth rowWidth) noexcept
    {
        const auto n = t.numLumps;
        const Vec2* __restrict b = s.next.data();
        Vec2* __restrict u = s.disp.data();
        const std::uint16_t* rows = t.row.data();
        const float* __restrict padding = t.rowPadding.data();
        const float* __restrict invCount = t.nbrInvCount.data();
        const float* __restrict filterMask = s.filterMask.data();
        const Vec2* __restrict bias = t.smoothBias.data();

        for (std::uint32_t i = 0; i < n; ++i)
        {
            const std::uint16_t* r = rows + (std::size_t) i * (std::uint32_t) rowWidth;
            const Vec2 bi = b[i];
            // Unused slots point at i: take their copies of b_i back out.
            const Vec2 average = invCount[i] * (sumSlots (b, r, 0, rowWidth) - padding[i] * bi);
            const float amt = amount * filterMask[i] * (invCount[i] > 0.0f ? 1.0f : 0.0f);
            u[i] = bi + amt * (average - bi + bias[i]);
        }
    }

    /** 4. Neighbour damping: a friction force between connected lumps. Unlike
        smoothing it acts on velocity only, so it can't hold a mesh out of balance,
        and it doesn't slow a mesh that moves as a whole. */
    template <typename RowWidth>
    void dampNeighbours (const Topology& t, State& s, float amount, RowWidth rowWidth) noexcept
    {
        const auto n = t.numLumps;
        const Vec2* __restrict v = s.vel.data();
        Vec2* __restrict out = s.next.data();   // free to use once disp is written
        const std::uint16_t* rows = t.row.data();
        const Vec2* __restrict accelMask = s.accelMask.data();
        const float* __restrict moveMask = s.moveMask.data();
        const auto width = (float) (std::uint32_t) rowWidth;
        const float perSpring = amount / width;

        for (std::uint32_t i = 0; i < n; ++i)
        {
            const std::uint16_t* r = rows + (std::size_t) i * (std::uint32_t) rowWidth;
            // The same weight for every spring, so momentum is conserved. Unused
            // slots point at i, so they add v_i - v_i = 0.
            const Vec2 pull = sumSlots (v, r, 0, rowWidth) - width * v[i];
            out[i] = v[i] + (perSpring * moveMask[i]) * (pull * accelMask[i]);
        }
        std::swap (s.vel, s.next);   // swaps buffers only: no allocation
    }

    template <typename NlWidth, typename LinWidth>
    void stepWith (const Topology& t, State& s, const StepParams& p, NlWidth nlWidth, LinWidth linWidth) noexcept
    {
        if (p.springsOn)
            gatherSpringForces (t, s, p.minCompression, nlWidth, linWidth);
        else
            std::fill (s.force.begin(), s.force.end(), Vec2 {});

        if (p.homingK > 0.0f)
            integrate<true> (t, s, p);
        else
            integrate<false> (t, s, p);

        if (p.smoothing > 0.0f)
        {
            if constexpr (std::is_same_v<NlWidth, Dynamic>)
                smooth (t, s, p.smoothing, Dynamic { t.rowWidth });
            else
                smooth (t, s, p.smoothing, Fixed<(std::uint32_t) NlWidth {} + (std::uint32_t) LinWidth {}> {});
        }
        else
        {
            std::swap (s.disp, s.next);   // swaps buffers only: no allocation
        }

        if (p.neighbourDamping > 0.0f)
        {
            if constexpr (std::is_same_v<NlWidth, Dynamic>)
                dampNeighbours (t, s, p.neighbourDamping, Dynamic { t.rowWidth });
            else
                dampNeighbours (t, s, p.neighbourDamping, Fixed<(std::uint32_t) NlWidth {} + (std::uint32_t) LinWidth {}> {});
        }
    }
}

void balanceRestShape (Topology& t)
{
    State s;
    initState (t, s);
    const auto linearRestForce = t.restForce;   // from updateRestTables()
    std::fill (t.restForce.begin(), t.restForce.end(), Vec2 {});

    // The same spring pass step() runs, at zero displacement (same instantiation,
    // so the same float operations): what it returns is the rest shape's force.
    if (t.nlWidth == 2 && t.linWidth == 6)
        gatherSpringForces (t, s, 0.0f, Fixed<2> {}, Fixed<6> {});
    else
        gatherSpringForces (t, s, 0.0f, Dynamic { t.nlWidth }, Dynamic { t.linWidth });

    // Only free lumps are in balance. Constrained ones (the spider-cross's rim
    // and hub) are held against a real net force, which must stay: it is what
    // pulls them in when they are freed. They keep the true linear rest term.
    // heldRestForce balances those too, standing in for the pins.
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
    {
        t.heldRestForce[i] = -s.force[i];
        t.restForce[i] = t.defaultConstraints[i] == Constraint::free ? -s.force[i] : linearRestForce[i];
    }
}

void step (const Topology& t, State& s, const StepParams& p) noexcept
{
    // The spider-cross: 2 ring springs and up to 6 spokes/diagonals per lump.
    if (t.nlWidth == 2 && t.linWidth == 6)
        stepWith (t, s, p, Fixed<2> {}, Fixed<6> {});
    else
        stepWith (t, s, p, Dynamic { t.nlWidth }, Dynamic { t.linWidth });
}

void hitNoise (State& s, const std::vector<std::uint32_t>& lumps, float amplitude, Random& random) noexcept
{
    for (auto i : lumps)
    {
        const float m = s.moveMask[i];
        s.disp[i].x += m * amplitude * random.bipolar();
        s.disp[i].y += m * amplitude * random.bipolar();
    }
}

} // namespace slink
