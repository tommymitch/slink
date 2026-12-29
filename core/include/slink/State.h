#pragma once

#include "Topology.h"

namespace slink
{

/** Everything about a mesh that changes as it moves. One State per voice;
    it shares its Topology with any other voices on the same mesh.

    Positions are stored as displacement from the Topology's rest position, not
    as absolute coordinates. A vibration is tiny compared with the mesh (often
    1e-6 of it), and floats near 0 resolve far finer than floats near 0.5, so
    small motion keeps its precision and settles cleanly back to rest.

    All arrays have one entry per lump. They are allocated by initState() and
    never resized afterwards, so stepping is allocation-free. */
struct State
{
    std::vector<Vec2> disp;        // displacement from rest: position = topology.rest[i] + disp[i]
    std::vector<Vec2> vel;         // velocity

    // "Home" each lump is measured from (scan) and pulled towards (homing), as a
    // displacement from rest. Starts at rest (0); set to the current position
    // when a lump is constrained.
    std::vector<Vec2> homeDisp;

    std::vector<Constraint> constraint;

    // Per-lump multipliers derived from `constraint`, so step() can multiply
    // instead of branching:
    std::vector<float> moveMask;    // 0 = pinned (fixXY), 1 = integrates
    std::vector<Vec2>  accelMask;   // x: 0 = fixX; y: 0 = fixY
    std::vector<float> filterMask;  // 0 = any constraint (homing/smoothing skip it)

    // Replaces the pins' pull on constrained lumps that have been freed
    // (Topology::heldRestForce). No effect on lumps that are still pinned.
    bool holdTension = false;

    // Scratch for step().
    std::vector<Vec2> force, next;
};

/** A lump's absolute position. */
inline Vec2 position (const Topology& topology, const State& state, std::uint32_t lump) noexcept
{
    return topology.rest[lump] + state.disp[lump];
}

/** Allocates the State for a Topology and resets it. */
void initState (const Topology& topology, State& state);

/** Puts every lump back at rest with zero velocity and the default
    constraints. Does not allocate. */
void resetState (const Topology& topology, State& state);

/** Changes one lump's constraint. As in the reference model, constraining a
    lump makes its current position its new home. */
void setConstraint (State& state, std::uint32_t lump, Constraint c);

/** Frees every lump. */
void releaseAllConstraints (State& state);

} // namespace slink
