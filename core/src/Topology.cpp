#include "slink/Topology.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <stdexcept>

namespace slink
{

std::uint32_t TopologyBuilder::addLump (double x, double y, Constraint c)
{
    if (topology.numLumps >= maxLumps)
        throw std::length_error ("slink::TopologyBuilder: too many lumps");
    posX.push_back (x);
    posY.push_back (y);
    topology.rest.push_back ({ (float) x, (float) y });
    topology.defaultConstraints.push_back (c);
    return topology.numLumps++;
}

void TopologyBuilder::addSpring (std::uint32_t a, std::uint32_t b)
{
    assert (a < topology.numLumps && b < topology.numLumps && a != b);
    springs.push_back ({ a, b, false });
}

void TopologyBuilder::addZeroLengthSpring (std::uint32_t a, std::uint32_t b)
{
    assert (a < topology.numLumps && b < topology.numLumps && a != b);
    springs.push_back ({ a, b, true });
}

void TopologyBuilder::setConstraint (std::uint32_t lump, Constraint c)
{
    assert (lump < topology.numLumps);
    topology.defaultConstraints[lump] = c;
}

void TopologyBuilder::addToScanPath (std::uint32_t lump)
{
    assert (lump < topology.numLumps);
    topology.scanPath.push_back (lump);
}

Topology TopologyBuilder::finalise()
{
    auto& t = topology;

    for (const auto& s : springs)
    {
        if (s.zeroLength)
        {
            t.linA.push_back (s.a);
            t.linB.push_back (s.b);
        }
        else
        {
            t.nlA.push_back (s.a);
            t.nlB.push_back (s.b);
            t.nlRest.push_back ((float) std::hypot (posX[s.b] - posX[s.a], posY[s.b] - posY[s.a]));
        }
    }

    // Neighbour lists (CSR), one entry per attached spring, in spring order.
    std::vector<std::uint32_t> counts (t.numLumps, 0);
    for (const auto& s : springs)
    {
        ++counts[s.a];
        ++counts[s.b];
    }

    t.nbrStart.assign (t.numLumps + 1, 0);
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        t.nbrStart[i + 1] = t.nbrStart[i] + counts[i];

    t.nbrIndex.assign (t.nbrStart.back(), 0);
    std::vector<std::uint32_t> fill (t.nbrStart.begin(), t.nbrStart.end() - 1);
    for (const auto& s : springs)
    {
        t.nbrIndex[fill[s.a]++] = s.b;
        t.nbrIndex[fill[s.b]++] = s.a;
    }

    t.nbrInvCount.resize (t.numLumps);
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
        t.nbrInvCount[i] = counts[i] > 0 ? 1.0f / (float) counts[i] : 0.0f;

    // Per-lump rows for step(): non-linear neighbours first, then linear; unused
    // slots point at the lump itself.
    std::vector<std::vector<std::uint32_t>> nlNbr (t.numLumps), linNbr (t.numLumps);
    std::vector<std::vector<float>> nlNbrRest (t.numLumps);
    for (std::size_t i = 0; i < t.nlA.size(); ++i)
    {
        const auto a = t.nlA[i], b = t.nlB[i];
        nlNbr[a].push_back (b);  nlNbrRest[a].push_back (t.nlRest[i]);
        nlNbr[b].push_back (a);  nlNbrRest[b].push_back (t.nlRest[i]);
    }
    for (std::size_t i = 0; i < t.linA.size(); ++i)
    {
        linNbr[t.linA[i]].push_back (t.linB[i]);
        linNbr[t.linB[i]].push_back (t.linA[i]);
    }

    t.nlWidth = t.linWidth = 0;
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
    {
        t.nlWidth  = std::max (t.nlWidth,  (std::uint32_t) nlNbr[i].size());
        t.linWidth = std::max (t.linWidth, (std::uint32_t) linNbr[i].size());
    }
    t.rowWidth = t.nlWidth + t.linWidth;

    t.row.assign ((std::size_t) t.numLumps * t.rowWidth, 0);
    t.rowPadding.assign (t.numLumps, 0.0f);
    t.nlSlotRest.assign ((std::size_t) t.numLumps * t.nlWidth, 0.0f);
    for (std::uint32_t i = 0; i < t.numLumps; ++i)
    {
        auto* r = t.row.data() + (std::size_t) i * t.rowWidth;
        for (std::uint32_t s = 0; s < t.nlWidth; ++s)
        {
            const bool used = s < nlNbr[i].size();
            r[s] = (std::uint16_t) (used ? nlNbr[i][s] : i);
            t.nlSlotRest[(std::size_t) i * t.nlWidth + s] = used ? nlNbrRest[i][s] : 0.0f;
        }
        for (std::uint32_t s = 0; s < t.linWidth; ++s)
            r[t.nlWidth + s] = (std::uint16_t) (s < linNbr[i].size() ? linNbr[i][s] : i);
        t.rowPadding[i] = (float) (t.rowWidth - nlNbr[i].size() - linNbr[i].size());
    }

    updateRestTables (t);

    Topology result = std::move (t);
    *this = TopologyBuilder();
    return result;
}

void updateRestTables (Topology& t)
{
    const auto n = t.numLumps;
    const auto rest = [&t] (std::uint32_t i, int axis) { return (double) (axis == 0 ? t.rest[i].x : t.rest[i].y); };
    const auto delta = [&] (std::uint32_t from, std::uint32_t to)
    {
        return Vec2 { (float) (rest (to, 0) - rest (from, 0)), (float) (rest (to, 1) - rest (from, 1)) };
    };

    t.nlSlotDelta.assign ((std::size_t) n * t.nlWidth, {});
    t.restForce.assign (n, {});
    t.smoothBias.assign (n, {});

    for (std::uint32_t i = 0; i < n; ++i)
    {
        const auto* r = t.row.data() + (std::size_t) i * t.rowWidth;
        for (std::uint32_t s = 0; s < t.nlWidth; ++s)
            t.nlSlotDelta[(std::size_t) i * t.nlWidth + s] = delta (i, r[s]);

        double fx = 0.0, fy = 0.0;
        for (std::uint32_t s = t.nlWidth; s < t.rowWidth; ++s)
        {
            fx += rest (r[s], 0) - rest (i, 0);
            fy += rest (r[s], 1) - rest (i, 1);
        }
        t.restForce[i] = { (float) fx, (float) fy };

        // Absolute-position smoothing: the rest shape's offset from its neighbour average.
        if (t.nbrInvCount[i] > 0.0f)
        {
            double ax = 0.0, ay = 0.0;
            for (auto j = t.nbrStart[i]; j < t.nbrStart[i + 1]; ++j)
            {
                ax += rest (t.nbrIndex[j], 0);
                ay += rest (t.nbrIndex[j], 1);
            }
            const double inv = 1.0 / (double) (t.nbrStart[i + 1] - t.nbrStart[i]);
            t.smoothBias[i] = { (float) (ax * inv - rest (i, 0)), (float) (ay * inv - rest (i, 1)) };
        }
    }

    t.heldRestForce = t.restForce;
}

} // namespace slink
