// The primitives every collision query is built from.
//
// The doodad and building renderers each carried their own copy. A difference
// between them does not crash or log: it moves where the world is solid, and
// the report reads as "I fell through the floor in one building".
//
// The expectations below are computed independently - a brute-force scan of
// the box surface for the distance test, and a plane-intersection solved by
// hand for the ray test - rather than by calling the functions a second way.
#include <catch_amalgamated.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include <glm/glm.hpp>

#include "rendering/collision_geometry.hpp"
#include "rendering/placement_transform.hpp"

using wowee::rendering::blockStepAtSolidFace;
using wowee::rendering::blockStepAtSolidMesh;
using wowee::rendering::CollisionFocus;
using wowee::rendering::pointAABBDistanceSq;
using wowee::rendering::rayTriangleIntersect;

namespace {

/// Nearest distance from a point to a box, found by sampling the box surface.
/// Slow and obviously correct, which is what an oracle has to be.
///
/// Each face is swept with two independent parameters. A first version of this
/// drove two of the three coordinates from the same one, so it only ever
/// sampled a diagonal of each face and reported a point 36.99 away from a box
/// whose nearest surface is exactly 36. The function under test was right and
/// the oracle was not, which is the failure an oracle is supposed to make
/// visible rather than the one it is supposed to cause.
float bruteForceDistanceSq(const glm::vec3& p, const glm::vec3& bmin,
                           const glm::vec3& bmax) {
    float best = std::numeric_limits<float>::max();
    const int steps = 60;
    const glm::vec3 span = bmax - bmin;
    for (int i = 0; i <= steps; ++i) {
        for (int j = 0; j <= steps; ++j) {
            const float u = static_cast<float>(i) / steps;
            const float v = static_cast<float>(j) / steps;
            const glm::vec3 faces[6] = {
                {bmin.x, bmin.y + span.y * u, bmin.z + span.z * v},
                {bmax.x, bmin.y + span.y * u, bmin.z + span.z * v},
                {bmin.x + span.x * u, bmin.y, bmin.z + span.z * v},
                {bmin.x + span.x * u, bmax.y, bmin.z + span.z * v},
                {bmin.x + span.x * u, bmin.y + span.y * v, bmin.z},
                {bmin.x + span.x * u, bmin.y + span.y * v, bmax.z},
            };
            for (const glm::vec3& q : faces) {
                const glm::vec3 d = p - q;
                best = std::min(best, glm::dot(d, d));
            }
        }
    }
    return best;
}

}  // namespace

TEST_CASE("distance to a box is zero inside it", "[collision]") {
    // Every caller relies on this: an instance the query point is inside must
    // never sort further away than one it is outside.
    const glm::vec3 bmin(-5.0f, -5.0f, -5.0f), bmax(5.0f, 5.0f, 5.0f);
    CHECK(pointAABBDistanceSq({0, 0, 0}, bmin, bmax) == Catch::Approx(0.0f));
    CHECK(pointAABBDistanceSq({4.9f, -4.9f, 0}, bmin, bmax) == Catch::Approx(0.0f));
    CHECK(pointAABBDistanceSq(bmax, bmin, bmax) == Catch::Approx(0.0f));
}

TEST_CASE("distance to a box matches a brute-force search", "[collision]") {
    const glm::vec3 bmin(-3.0f, 1.0f, -2.0f), bmax(4.0f, 6.0f, 9.0f);
    const glm::vec3 outside[] = {
        {10.0f, 3.0f, 0.0f},     // past one face
        {-8.0f, -4.0f, 0.0f},    // past an edge
        {12.0f, 20.0f, 30.0f},   // past a corner
        {0.0f, 0.0f, -6.0f},
    };
    for (const glm::vec3& p : outside) {
        INFO("point " << p.x << "," << p.y << "," << p.z);
        // The sampled surface is a lower bound on accuracy, so allow the grid.
        CHECK(pointAABBDistanceSq(p, bmin, bmax) ==
              Catch::Approx(bruteForceDistanceSq(p, bmin, bmax)).epsilon(0.02));
    }
}

TEST_CASE("a ray hits a triangle at the distance the plane says", "[collision]") {
    // Triangle in the z = 4 plane; a ray straight down the +z axis from the
    // origin must therefore report exactly 4.
    const glm::vec3 v0(-1.0f, -1.0f, 4.0f), v1(3.0f, -1.0f, 4.0f), v2(-1.0f, 3.0f, 4.0f);
    const float t = rayTriangleIntersect({0, 0, 0}, {0, 0, 1}, v0, v1, v2);
    CHECK(t == Catch::Approx(4.0f));
}

TEST_CASE("a floor is solid from underneath", "[collision]") {
    // Two-sided on purpose. A version that culled backfaces would make every
    // floor one-way, and a character under a bridge or inside a building
    // would fall through the surface holding them up.
    const glm::vec3 v0(-1.0f, -1.0f, 4.0f), v1(3.0f, -1.0f, 4.0f), v2(-1.0f, 3.0f, 4.0f);
    const float front = rayTriangleIntersect({0, 0, 0}, {0, 0, 1}, v0, v1, v2);
    // Same triangle, opposite winding: the same ray must still hit it.
    const float back = rayTriangleIntersect({0, 0, 0}, {0, 0, 1}, v0, v2, v1);
    CHECK(front == Catch::Approx(back));
    CHECK(back > 0.0f);
}

TEST_CASE("winding never changes the answer", "[collision]") {
    // Five call sites tested each triangle twice, the second time with the
    // vertices reversed, in case the first order missed. It cannot: the
    // barycentric bounds are symmetric in u and v, so reversing the winding
    // flips the sign of the determinant and swaps the two coordinates, and
    // both the hit test and the distance come out the same.
    //
    // Swept rather than argued: a deterministic spread of triangles and rays,
    // hits and misses alike.
    uint32_t seed = 12345;
    const auto next = [&seed]() {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<float>(seed >> 8) / static_cast<float>(1 << 24) * 20.0f - 10.0f;
    };
    int hits = 0;
    for (int i = 0; i < 2000; ++i) {
        const glm::vec3 v0(next(), next(), next());
        const glm::vec3 v1(next(), next(), next());
        const glm::vec3 v2(next(), next(), next());
        const glm::vec3 origin(next(), next(), next());
        const glm::vec3 dir = glm::normalize(glm::vec3(next(), next(), next()) + glm::vec3(1e-3f));

        const float forward = rayTriangleIntersect(origin, dir, v0, v1, v2);
        const float reversed = rayTriangleIntersect(origin, dir, v0, v2, v1);
        if (forward > 0.0f) ++hits;
        // Both miss, or both hit at the same distance.
        REQUIRE((forward > 0.0f) == (reversed > 0.0f));
        if (forward > 0.0f) {
            REQUIRE(forward == Catch::Approx(reversed).epsilon(1e-4));
        }
    }
    // A sweep that never hits anything would prove nothing.
    CHECK(hits > 20);
}

TEST_CASE("a ray misses what it does not point at", "[collision]") {
    const glm::vec3 v0(-1.0f, -1.0f, 4.0f), v1(3.0f, -1.0f, 4.0f), v2(-1.0f, 3.0f, 4.0f);

    SECTION("outside the triangle but on its plane") {
        CHECK(rayTriangleIntersect({10, 10, 0}, {0, 0, 1}, v0, v1, v2) < 0.0f);
    }
    SECTION("parallel to the plane") {
        CHECK(rayTriangleIntersect({0, 0, 0}, {1, 0, 0}, v0, v1, v2) < 0.0f);
    }
    SECTION("pointing away from it") {
        // Behind the origin is a miss, not a negative-distance hit: a floor
        // above your head is not one you are standing on.
        CHECK(rayTriangleIntersect({0, 0, 0}, {0, 0, -1}, v0, v1, v2) < 0.0f);
    }
    SECTION("just past the far edge") {
        // u + v > 1 - the diagonal, which is the edge a barycentric test gets
        // wrong first if its bound is written as u > 1 || v > 1.
        CHECK(rayTriangleIntersect({2.5f, 2.5f, 0}, {0, 0, 1}, v0, v1, v2) < 0.0f);
    }
}

TEST_CASE("an unset focus excludes nothing", "[collision]") {
    // Radius zero means no restriction. Reading it as an empty sphere would
    // make the whole world non-solid rather than merely slow, which is the
    // failure worth being explicit about.
    CollisionFocus focus;
    CHECK_FALSE(focus.excludes({-1, -1, -1}, {1, 1, 1}));
    CHECK_FALSE(focus.excludes({1000, 1000, 1000}, {1001, 1001, 1001}));

    SECTION("and setting it to zero radius clears it again") {
        focus.set({0, 0, 0}, 5.0f);
        CHECK(focus.enabled);
        focus.set({0, 0, 0}, 0.0f);
        CHECK_FALSE(focus.enabled);
        CHECK_FALSE(focus.excludes({1000, 1000, 1000}, {1001, 1001, 1001}));
    }
}

TEST_CASE("a focus measures to the box, not to its centre", "[collision]") {
    // A long building whose origin is far away is still under the player's
    // feet at one end. Measuring to the centre would drop it out of the query.
    CollisionFocus focus;
    focus.set({0, 0, 0}, 10.0f);

    const glm::vec3 longMin(-5.0f, -1.0f, -1.0f), longMax(500.0f, 1.0f, 1.0f);
    CHECK_FALSE(focus.excludes(longMin, longMax));

    SECTION("and something wholly beyond the radius is excluded") {
        CHECK(focus.excludes({100, 100, 100}, {101, 101, 101}));
    }
    SECTION("the boundary is the radius itself, inclusive") {
        // Exactly at the radius is kept: the test is a strict greater-than,
        // and an instance exactly at the edge is one the player can touch.
        CHECK_FALSE(focus.excludes({10.0f, 0.0f, 0.0f}, {10.0f, 0.0f, 0.0f}));
        CHECK(focus.excludes({10.001f, 0.0f, 0.0f}, {10.001f, 0.0f, 0.0f}));
    }
}

namespace {

/// A shut door: 4 wide along x unless told otherwise, 0.4 thick around y = 0,
/// 5 high, its four walls wound to look outward as the models' own meshes are.
struct Door {
    std::vector<std::array<glm::vec3, 3>> faces;

    explicit Door(float halfWidth = 2.0f) {
        const auto wall = [this](glm::vec2 a, glm::vec2 b) {
            const glm::vec3 a0(a, 0.0f), b0(b, 0.0f), a1(a, 5.0f), b1(b, 5.0f);
            faces.push_back({a0, b0, b1});
            faces.push_back({a0, b1, a1});
        };
        wall({-halfWidth, -0.2f}, {halfWidth, -0.2f});
        wall({halfWidth, -0.2f}, {halfWidth, 0.2f});
        wall({halfWidth, 0.2f}, {-halfWidth, 0.2f});
        wall({-halfWidth, 0.2f}, {-halfWidth, -0.2f});
    }

    /// One step of a body with radius 0.5.
    [[nodiscard]] glm::vec3 step(const glm::vec3& from, glm::vec3 to) const {
        blockStepAtSolidMesh(from, to, faces.size(), [this](std::size_t i) { return faces[i]; },
                             0.5f, to.z + 1.0f, to.z + 2.0f);
        return to;
    }

    /// Many steps in one direction, as with a key held down.
    [[nodiscard]] glm::vec3 walk(glm::vec3 at, const glm::vec3& delta, int steps) const {
        for (int i = 0; i < steps; ++i) at = step(at, at + delta);
        return at;
    }
};

}  // namespace

TEST_CASE("a shut door stops a body from either side", "[collision][door]") {
    const Door door;
    // 0.2 of door and 0.5 of body.
    CHECK(door.walk({0, -3, 0}, {0, 0.3f, 0}, 60).y == Catch::Approx(-0.7f));
    CHECK(door.walk({0, 3, 0}, {0, -0.3f, 0}, 60).y == Catch::Approx(0.7f));

    SECTION("however long the step is") {
        CHECK(door.step({0, -3, 0}, {0, 3, 0}).y == Catch::Approx(-0.7f));
    }
    SECTION("and however slow it is") {
        CHECK(door.walk({0, -1, 0}, {0, 0.011f, 0}, 500).y == Catch::Approx(-0.7f));
    }
    SECTION("and a body walking at it aslant slides along it, then past its end") {
        const glm::vec3 along = door.walk({0, -0.7f, 0}, {0.1f, 0.1f, 0}, 10);
        CHECK(along.x == Catch::Approx(1.0f));
        CHECK(along.y == Catch::Approx(-0.7f));
        CHECK(door.walk({0, -0.7f, 0}, {0.1f, 0.1f, 0}, 60).y > 1.0f);
    }
}

TEST_CASE("a shut door leaves everything beside it alone", "[collision][door]") {
    const Door door;
    // Past the end, over the top and under it.
    for (const glm::vec3 from : {glm::vec3(2.6f, -3, 0), glm::vec3(0, -3, 4.5f),
                                 glm::vec3(0, -3, -2.5f)}) {
        const glm::vec3 to = from + glm::vec3(0, 6, 0);
        CHECK(door.step(from, to) == to);
    }
    // Away from it, and along it while touching it.
    CHECK(door.step({0, -0.7f, 0}, {0, -1, 0}) == glm::vec3(0, -1, 0));
    const glm::vec3 slid = door.step({0, -0.7f, 0}, {0.3f, -0.7f, 0});
    CHECK(slid.x == Catch::Approx(0.3f));
    CHECK(slid.y == Catch::Approx(-0.7f));
}

TEST_CASE("a door shut on a body does not hold it", "[collision][door]") {
    const Door door;
    SECTION("inside the leaf it walks out, on either side") {
        CHECK(door.walk({0, 0, 0}, {0, 0.1f, 0}, 20).y == Catch::Approx(2.0f));
        CHECK(door.walk({0, 0, 0}, {0, -0.1f, 0}, 20).y == Catch::Approx(-2.0f));
    }
    SECTION("close to the leaf it is eased out, not thrown back") {
        const glm::vec3 close(0, -0.3f, 0);
        CHECK(door.step(close, close + glm::vec3(0.1f, 0.1f, 0)).y == Catch::Approx(-0.31f));
        CHECK(door.step(close, close + glm::vec3(0, -0.1f, 0)).y == Catch::Approx(-0.4f));
        CHECK(door.walk(close, {0, 0.1f, 0}, 60).y == Catch::Approx(-0.7f));
    }
}

TEST_CASE("leaning on a door far from the origin does not lead through it", "[collision][door]") {
    // The renderer checks in the door's space and moves the body in the world's,
    // whose coordinates reach 17000: every step rounds by up to 0.005. That also
    // lets the body creep along the door, so this one is too wide to get past.
    const Door door(50.0f);
    for (int i = 0; i < 60; ++i) {
        const float a = static_cast<float>(i);
        const glm::vec3 place(17000.0f * std::sin(a), 17000.0f * std::cos(2.0f * a), 100.0f);
        const glm::mat4 toWorld =
            wowee::rendering::placementModelMatrix(place, {0, 0, 0.7f * a}, 1.0f);
        const glm::mat4 toDoor = glm::inverse(toWorld);
        const glm::vec3 push = glm::vec3(toWorld * glm::vec4(0, 1, 0, 0)) * (7.0f / 144.0f);
        INFO("placement " << i);

        // As when the door shut close to the body, which then leans on it for a minute.
        glm::vec3 at(toWorld * glm::vec4(0, -0.3f, 0, 1));
        for (int step = 0; step < 144 * 60; ++step) {
            glm::vec3 to = at + push;
            const glm::vec3 wanted(toDoor * glm::vec4(to, 1));
            const glm::vec3 local = door.step(glm::vec3(toDoor * glm::vec4(at, 1)), wanted);
            if (local != wanted) {
                const glm::vec3 world(toWorld * glm::vec4(local, 1));
                to = {world.x, world.y, to.z};
            }
            if (to == at) break;  // at rest, for good
            at = to;
        }
        CHECK(glm::vec3(toDoor * glm::vec4(at, 1)).y == Catch::Approx(-0.7f).margin(0.02));
    }
}

TEST_CASE("a door of a single sheet stops a body from either side", "[collision][door]") {
    // One wall with no thickness, looking towards -y, as a cell in Dalaran has it.
    const std::array<std::array<glm::vec3, 3>, 2> sheet{{
        {{{-2, 0, 0}, {2, 0, 0}, {2, 0, 5}}},
        {{{-2, 0, 0}, {2, 0, 5}, {-2, 0, 5}}},
    }};
    const auto walk = [&](glm::vec3 at, const glm::vec3& delta, bool bothSides) {
        for (int i = 0; i < 60; ++i) {
            glm::vec3 to = at + delta;
            blockStepAtSolidMesh(at, to, sheet.size(), [&](std::size_t f) { return sheet[f]; },
                                 0.5f, 1.0f, 2.0f, bothSides);
            at = to;
        }
        return at;
    };
    CHECK(walk({0, -3, 0}, {0, 0.1f, 0}, true).y == Catch::Approx(-0.5f));
    CHECK(walk({0, 3, 0}, {0, -0.1f, 0}, true).y == Catch::Approx(0.5f));
    // Shut close to somebody, it lets them leave on their own side.
    CHECK(walk({0, 0.1f, 0}, {0, 0.1f, 0}, true).y > 3.0f);
    CHECK(walk({0, -0.1f, 0}, {0, -0.1f, 0}, true).y < -3.0f);
    // What a solid body needs, and why a sheet cannot be taken for one.
    CHECK(walk({0, 3, 0}, {0, -0.1f, 0}, false).y < -2.0f);
}

TEST_CASE("only the part of a face at the body's height counts", "[collision][door]") {
    // A face leaning away like a ramp, from y = 0 at the feet to y = 5 five up.
    // The body is stopped where the face is one up.
    const glm::vec3 v0(-10, 0, 0), v1(10, 0, 0), v2(0, 5, 5);
    glm::vec3 to(0, 2, 0);
    REQUIRE(blockStepAtSolidFace({0, -3, 0}, to, v0, v1, v2, 0.5f, 1.0f, 2.0f));
    CHECK(to.y == Catch::Approx(0.5f));

    // A floor has no side to stop anything.
    glm::vec3 over(0, 2, 0);
    CHECK_FALSE(blockStepAtSolidFace({0, -3, 0}, over, {-10, 0, 1.5f}, {10, 0, 1.5f},
                                     {0, 5, 1.5f}, 0.5f, 1.0f, 2.0f));
    CHECK(over == glm::vec3(0, 2, 0));
}

TEST_CASE("a table hardly taller than a step stops a body from every side", "[collision]") {
    // Dalaran's round tavern table as it stands there (#257): twelve sides that
    // lean in a little, 1.12 yards to the edge of the top.
    std::vector<std::array<glm::vec3, 3>> faces;
    constexpr int kSides = 12;
    const auto corner = [](int i, float radius, float z) {
        const float turn = 6.2831853f * static_cast<float>(i) / kSides;
        return glm::vec3(std::cos(turn) * radius, std::sin(turn) * radius, z);
    };
    for (int i = 0; i < kSides; ++i) {
        const glm::vec3 a0 = corner(i, 1.95f, -0.03f), b0 = corner(i + 1, 1.95f, -0.03f);
        const glm::vec3 a1 = corner(i, 1.87f, 1.12f), b1 = corner(i + 1, 1.87f, 1.12f);
        faces.push_back({a0, b0, b1});
        faces.push_back({a0, b1, a1});
    }

    for (int deg = 0; deg < 360; deg += 7) {
        INFO("coming from " << deg);
        const float turn = glm::radians(static_cast<float>(deg));
        const glm::vec3 out(std::cos(turn), std::sin(turn), 0.0f);
        glm::vec3 at = out * 5.0f;
        for (int i = 0; i < 200; ++i) {
            const glm::vec3 from = at;
            at -= out * 0.1f;
            blockStepAtSolidMesh(from, at, faces.size(), [&](std::size_t f) { return faces[f]; },
                                 0.5f, 1.0f, 2.0f);
            // Never onto the table, whose sides come as near as 1.8 up there.
            REQUIRE(glm::length(glm::vec2(at)) > 2.2f);
        }
    }
}
