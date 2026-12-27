#pragma once

namespace slink
{

/** A 2D vector: a lump's displacement, velocity or force.

    State and Topology store these interleaved (x, y, x, y, ...), so the physics
    step fetches a neighbour with one 8-byte load. Plain struct and operators:
    compilers turn the hot loops into 2-lane SIMD on their own. (A 3D mesh would
    use a padded {x, y, z, w} the same way.) */
struct Vec2
{
    float x = 0.0f, y = 0.0f;

    constexpr Vec2& operator+= (Vec2 b) noexcept { x += b.x; y += b.y; return *this; }
    constexpr Vec2& operator-= (Vec2 b) noexcept { x -= b.x; y -= b.y; return *this; }
    constexpr bool operator== (const Vec2&) const noexcept = default;
};

constexpr Vec2 operator+ (Vec2 a, Vec2 b) noexcept { return { a.x + b.x, a.y + b.y }; }
constexpr Vec2 operator- (Vec2 a, Vec2 b) noexcept { return { a.x - b.x, a.y - b.y }; }
constexpr Vec2 operator- (Vec2 a) noexcept         { return { -a.x, -a.y }; }
constexpr Vec2 operator* (Vec2 a, Vec2 b) noexcept { return { a.x * b.x, a.y * b.y }; }
constexpr Vec2 operator* (float s, Vec2 a) noexcept { return { s * a.x, s * a.y }; }
constexpr Vec2 operator* (Vec2 a, float s) noexcept { return { s * a.x, s * a.y }; }

constexpr float dot (Vec2 a, Vec2 b) noexcept { return a.x * b.x + a.y * b.y; }

} // namespace slink
