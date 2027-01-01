#pragma once

/// The two primitives every collision query in this client is built from, and
/// the focus that decides which instances a query looks at.
///
/// The doodad renderer and the building renderer each had their own copy of
/// all three. They agreed, which is the point: a difference here does not
/// crash or log, it moves where the world is solid. A ray test that starts
/// rejecting backfaces makes floors one-sided; a distance test that is off by
/// its own radius drops the instance a character is standing on out of the
/// query, and the character falls through it.
///
/// The focus is the one with the most copies: two setters and four tests, the
/// tests written inline three times in the doodad renderer and once as a
/// method in the building one.

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <utility>

#include <glm/glm.hpp>

namespace wowee::rendering {

/// Squared distance from `p` to the nearest point of the box.
///
/// Zero inside the box, which is what the callers rely on: an instance the
/// query point is inside is never further away than one it is outside.
inline float pointAABBDistanceSq(const glm::vec3& p, const glm::vec3& bmin,
                                 const glm::vec3& bmax) {
    const glm::vec3 nearest = glm::clamp(p, bmin, bmax);
    const glm::vec3 d = p - nearest;
    return glm::dot(d, d);
}

/// Moller-Trumbore. Distance along `dir` to the triangle, or negative for a
/// miss.
///
/// Two-sided on purpose. A floor is a triangle whose winding says which way
/// is up, and a character standing on the underside of a bridge or inside a
/// building still needs it to be solid, so a version that culled backfaces
/// would make half the world's surfaces one-way.
inline float rayTriangleIntersect(const glm::vec3& origin, const glm::vec3& dir,
                                  const glm::vec3& v0, const glm::vec3& v1,
                                  const glm::vec3& v2) {
    constexpr float EPSILON = 1e-6f;
    const glm::vec3 e1 = v1 - v0;
    const glm::vec3 e2 = v2 - v0;
    const glm::vec3 h = glm::cross(dir, e2);
    const float a = glm::dot(e1, h);
    if (a > -EPSILON && a < EPSILON) return -1.0f;  // ray parallel to the plane

    const float f = 1.0f / a;
    const glm::vec3 s = origin - v0;
    const float u = f * glm::dot(s, h);
    if (u < 0.0f || u > 1.0f) return -1.0f;

    const glm::vec3 q = glm::cross(s, e1);
    const float v = f * glm::dot(dir, q);
    if (v < 0.0f || u + v > 1.0f) return -1.0f;

    const float t = f * glm::dot(e2, q);
    return t > EPSILON ? t : -1.0f;  // behind the origin counts as a miss
}

/// How much of its radius a body too near a solid face is eased out per step.
inline constexpr float EASE_OUT = 0.02f;

/// Keeps a body, an upright cylinder of `radius`, outside a solid thing's face,
/// which looks outward: moves `to` out along its normal, so the body slides along
/// it. True when it had to.
///
/// Only the face between heights `bandMin` and `bandMax` counts, where the body
/// can neither step over it nor pass under.
///
/// One-way, unlike the ray test above: a body behind the face had a door shut on
/// it and must be able to walk out. One in front but nearer than `radius` comes
/// no nearer and is eased out. That also outweighs the rounding of the caller's
/// matrices, by which a body leaning on a door sank through it within seconds.
inline bool blockStepAtSolidFace(const glm::vec3& from, glm::vec3& to,
                                 const glm::vec3& v0, const glm::vec3& v1,
                                 const glm::vec3& v2, float radius,
                                 float bandMin, float bandMax) {
    const glm::vec3 cross = glm::cross(v1 - v0, v2 - v0);
    const glm::vec2 flat(cross.x, cross.y);
    const float flatLen = glm::length(flat);
    if (flatLen < 1e-6f) return false;  // a floor or a ceiling
    const glm::vec2 normal = flat / flatLen;
    const glm::vec2 along(-normal.y, normal.x);

    // How far out and sideways the face reaches within the band.
    constexpr float INF = std::numeric_limits<float>::infinity();
    float face = -INF, sideMin = INF, sideMax = -INF;
    const auto addPoint = [&](const glm::vec3& p) {
        const glm::vec2 xy(p.x, p.y);
        const float side = glm::dot(xy, along);
        face = std::max(face, glm::dot(xy, normal));
        sideMin = std::min(sideMin, side);
        sideMax = std::max(sideMax, side);
    };
    const auto addEdge = [&](const glm::vec3& a, const glm::vec3& b) {
        if (a.z >= bandMin && a.z <= bandMax) addPoint(a);
        for (const float z : {bandMin, bandMax}) {
            if ((a.z < z) != (b.z < z)) addPoint(glm::mix(a, b, (z - a.z) / (b.z - a.z)));
        }
    };
    addEdge(v0, v1);
    addEdge(v1, v2);
    addEdge(v2, v0);
    if (sideMin > sideMax) return false;  // wholly above or below the band

    const glm::vec2 fromXY(from.x, from.y);
    const glm::vec2 toXY(to.x, to.y);
    const float before = glm::dot(fromXY, normal) - face;
    const float after = glm::dot(toXY, normal) - face;
    const float keep = std::min(before + EASE_OUT * radius, radius);
    if (before < 0.0f || after >= keep) return false;

    // Where the step meets the face: one going past its end is let by.
    const float t = before > keep ? (before - keep) / (before - after) : 0.0f;
    const float side = glm::dot(glm::mix(fromXY, toXY, t), along);
    if (side <= sideMin - radius || side >= sideMax + radius) return false;

    to.x += normal.x * (keep - after);
    to.y += normal.y * (keep - after);
    return true;
}

/// blockStepAtSolidFace for `count` faces; `faceAt(i)` answers face i's corners.
///
/// `bothSides` is for a mesh that is one sheet and not a body with an outside: a
/// face then looks at whichever side the body comes from. Without it a sheet
/// would stop a body on the side it looks to and let it through on the other.
template <typename FaceAt>
bool blockStepAtSolidMesh(const glm::vec3& from, glm::vec3& to, std::size_t count,
                          const FaceAt& faceAt, float radius,
                          float bandMin, float bandMax, bool bothSides = false) {
    bool blocked = false;
    const glm::vec3 body(from.x, from.y, (bandMin + bandMax) * 0.5f);
    // Twice: sliding off one face can lead into another already checked.
    for (int pass = 0; pass < 2; ++pass) {
        for (std::size_t i = 0; i < count; ++i) {
            std::array<glm::vec3, 3> face = faceAt(i);
            if (bothSides) {
                const glm::vec3 normal = glm::cross(face[1] - face[0], face[2] - face[0]);
                if (glm::dot(body - face[0], normal) < 0.0f) std::swap(face[1], face[2]);
            }
            blocked |= blockStepAtSolidFace(from, to, face[0], face[1], face[2],
                                            radius, bandMin, bandMax);
        }
    }
    return blocked;
}

/// The sphere a collision query is restricted to, so that a query near the
/// player does not walk every instance in the world.
///
/// Radius zero means no restriction rather than an empty one: that is what
/// both renderers meant by an unset focus, and reading it the other way would
/// make the world non-solid rather than merely slow.
struct CollisionFocus {
    bool enabled = false;
    glm::vec3 position{0.0f};
    float radius = 0.0f;
    float radiusSq = 0.0f;

    void set(const glm::vec3& worldPos, float newRadius) {
        enabled = (newRadius > 0.0f);
        position = worldPos;
        radius = std::max(0.0f, newRadius);
        radiusSq = radius * radius;
    }

    /// Whether an instance with these world bounds is outside the focus and
    /// can be skipped. Always false while unset.
    ///
    /// The box is tested rather than its centre, so a long building whose
    /// origin is far away is still collided while the player stands on one
    /// end of it.
    [[nodiscard]] bool excludes(const glm::vec3& boundsMin, const glm::vec3& boundsMax) const {
        return enabled &&
               pointAABBDistanceSq(position, boundsMin, boundsMax) > radiusSq;
    }
};

}  // namespace wowee::rendering
