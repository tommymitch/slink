#pragma once

#include "Vec2.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace slink
{

/** How a lump is held in place. */
enum class Constraint : std::uint8_t
{
    free,    // moves freely
    fixX,    // no acceleration in x
    fixY,    // no acceleration in y
    fixXY    // pinned: does not move at all
};

/** The fixed structure of a mesh: which lumps exist, how springs connect them
    and where the scan path runs. Built once by a mesh builder, then read-only,
    so several States (voices) can share one Topology.

    Everything is stored as flat arrays indexed by lump or spring number. */
struct Topology
{
    std::uint32_t numLumps = 0;

    /** Rest position of every lump. State stores displacement from this. */
    std::vector<Vec2> rest;

    // ---- Spring lists (one entry per spring). Used to build the mesh, settle it
    //      and draw it; step() uses the per-lump rows below instead.

    // Zero-rest-length springs: the force is linear, F = k * (b - a), so no sqrt.
    std::vector<std::uint32_t> linA, linB;

    // Springs with a natural rest length: F = k * (rest / length - 1) * (b - a).
    std::vector<std::uint32_t> nlA, nlB;
    std::vector<float> nlRest;

    // Neighbours of each lump in CSR form: lump i's neighbours are
    // nbrIndex[nbrStart[i] .. nbrStart[i + 1]). One entry per attached spring.
    std::vector<std::uint32_t> nbrStart, nbrIndex;
    std::vector<float> nbrInvCount;   // 1 / number of neighbours (0 if none)

    // ---- Per-lump neighbour rows for step(). Every lump has the same number of
    //      slots, so step() gathers each lump's forces with fixed-length loops and
    //      no write conflicts. Slot s of lump i is row[i * rowWidth + s]: the
    //      nlWidth non-linear spring neighbours first, then the linear ones.
    //      Unused slots point at the lump itself, where they add no force.
    std::uint32_t nlWidth = 0, linWidth = 0, rowWidth = 0;
    std::vector<std::uint16_t> row;
    std::vector<float> rowPadding;    // per lump: unused slots (subtracted from the smoothing sum)

    // Rest-shape terms (rebuilt by updateRestTables() whenever `rest` changes).
    // step() measures from rest: a linear spring's x_j - x_i is u_j - u_i plus
    // the rest-shape term below, and a non-linear spring's d is u_j - u_i + nlSlotDelta.
    std::vector<float> nlSlotRest;    // per non-linear slot: spring rest length (0 if unused)
    std::vector<Vec2>  nlSlotDelta;   // per non-linear slot: rest[neighbour] - rest[i]

    /** Per lump: a constant added to the spring force sum (without k). For a
        built mesh, and for constrained lumps, the linear springs' force in the
        rest shape. For the free lumps of a settled mesh, exactly minus step()'s
        own non-linear force at rest, so they are in exact equilibrium in float
        arithmetic (see balanceRestShape()). */
    std::vector<Vec2> restForce;

    /** Used instead of restForce when State::holdTension is set: constrained lumps
        also get the pull their pins provided, so a settled mesh keeps its shape
        with the pins gone. The same as restForce for a mesh that isn't settled. */
    std::vector<Vec2> heldRestForce;

    /** Smoothing pulls each lump towards its neighbours' average displacement,
        plus this. Zero for a settled mesh (smoothing acts on vibration only); for
        a built mesh it is the rest shape's own offset from the neighbour average,
        which reproduces the reference model's absolute-position smoothing. */
    std::vector<Vec2> smoothBias;

    // Constraints applied when a State is initialised or reset.
    std::vector<Constraint> defaultConstraints;

    // Lumps read by the scan path, in order around the path.
    std::vector<std::uint32_t> scanPath;

    std::size_t numSprings() const noexcept { return linA.size() + nlA.size(); }
};

/** The most lumps a Topology can have (neighbour rows hold 16-bit indices). */
inline constexpr std::uint32_t maxLumps = 65535;

/** Recomputes the rest-shape terms of the neighbour rows from topology.rest.
    finalise() calls it; call it again after moving rest positions.
    smoothBias is reset to absolute-position smoothing (see Topology). */
void updateRestTables (Topology& topology);

/** Assembles a Topology. Mesh builders add lumps and springs in any order;
    finalise() sorts springs into the linear / non-linear arrays and builds the
    neighbour lists and rows. */
class TopologyBuilder
{
public:
    /** Positions are taken in double so rest lengths are computed precisely. */
    std::uint32_t addLump (double x, double y, Constraint c = Constraint::free);

    /** A spring whose rest length is the current distance between a and b. */
    void addSpring (std::uint32_t a, std::uint32_t b);

    /** A spring with zero rest length (always in tension). */
    void addZeroLengthSpring (std::uint32_t a, std::uint32_t b);

    void setConstraint (std::uint32_t lump, Constraint c);
    void addToScanPath (std::uint32_t lump);

    Topology finalise();

private:
    struct SpringDef { std::uint32_t a, b; bool zeroLength; };

    Topology topology;
    std::vector<double> posX, posY;
    std::vector<SpringDef> springs;
};

} // namespace slink
