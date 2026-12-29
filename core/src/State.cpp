#include "slink/State.h"

#include <algorithm>
#include <cassert>

namespace slink
{

void initState (const Topology& topology, State& s)
{
    const auto n = (std::size_t) topology.numLumps;

    for (auto* v : { &s.disp, &s.vel, &s.homeDisp, &s.accelMask, &s.force, &s.next })
        v->assign (n, {});
    for (auto* v : { &s.moveMask, &s.filterMask })
        v->assign (n, 0.0f);

    s.constraint.assign (n, Constraint::free);

    resetState (topology, s);
}

void resetState (const Topology& topology, State& s)
{
    assert (s.disp.size() == topology.numLumps);

    std::fill (s.disp.begin(), s.disp.end(), Vec2 {});
    std::fill (s.vel.begin(), s.vel.end(), Vec2 {});
    std::fill (s.homeDisp.begin(), s.homeDisp.end(), Vec2 {});

    s.holdTension = false;
    for (std::uint32_t i = 0; i < topology.numLumps; ++i)
        setConstraint (s, i, topology.defaultConstraints[i]);
}

void setConstraint (State& s, std::uint32_t i, Constraint c)
{
    s.constraint[i] = c;
    s.moveMask[i]   = c == Constraint::fixXY ? 0.0f : 1.0f;
    s.accelMask[i]  = { c == Constraint::fixX ? 0.0f : 1.0f, c == Constraint::fixY ? 0.0f : 1.0f };
    s.filterMask[i] = c == Constraint::free  ? 1.0f : 0.0f;

    if (c != Constraint::free)
        s.homeDisp[i] = s.disp[i];
}

void releaseAllConstraints (State& s)
{
    for (std::uint32_t i = 0; i < (std::uint32_t) s.disp.size(); ++i)
        setConstraint (s, i, Constraint::free);
}

} // namespace slink
