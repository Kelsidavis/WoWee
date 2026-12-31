#include <catch_amalgamated.hpp>
#include "rendering/m2_billboard.hpp"

#include <glm/gtc/matrix_transform.hpp>

using namespace wowee::rendering;

namespace {
const glm::quat kStill(1.0f, 0.0f, 0.0f, 0.0f);
const glm::vec3 kOne(1.0f);

void checkVec(const glm::vec3& got, const glm::vec3& want) {
    CHECK(got.x == Catch::Approx(want.x).margin(1e-4));
    CHECK(got.y == Catch::Approx(want.y).margin(1e-4));
    CHECK(got.z == Catch::Approx(want.z).margin(1e-4));
}

glm::vec3 axis(const glm::mat4& m, int i) { return glm::vec3(m[i]); }
} // namespace

TEST_CASE("a portal turns about its upright axis only", "[m2][billboard]") {
    const glm::vec3 pivot(0.0f, 0.0f, 0.6f);
    // Beside it and well above: it turns to the side and does not lean back.
    const glm::mat4 m = m2BillboardBoneMatrix(kM2BillboardLockZ, glm::mat4(1.0f), pivot,
                                              glm::vec3(0.0f), kStill, kOne, {0.0f, 8.0f, 9.0f});
    checkVec(axis(m, 0), {0.0f, 1.0f, 0.0f});
    checkVec(axis(m, 2), {0.0f, 0.0f, 1.0f});
    CHECK(glm::determinant(glm::mat3(m)) == Catch::Approx(1.0f));
    checkVec(glm::vec3(m * glm::vec4(pivot, 1.0f)), pivot);
}

TEST_CASE("a glow card faces the camera whichever way its parent turns", "[m2][billboard]") {
    const glm::mat4 parent =
        glm::translate(glm::mat4(1.0f), glm::vec3(2.0f, 0.0f, 1.0f)) *
        glm::rotate(glm::mat4(1.0f), 1.1f, glm::normalize(glm::vec3(1.0f, 2.0f, 3.0f))) *
        glm::scale(glm::mat4(1.0f), glm::vec3(2.0f));
    const glm::vec3 pivot(0.5f, 0.0f, 0.0f);
    const glm::vec3 camera(-4.0f, 3.0f, 5.0f);
    const glm::mat4 m = m2BillboardBoneMatrix(kM2BillboardSpherical, parent, pivot, glm::vec3(0.0f),
                                              kStill, kOne, camera);
    const glm::vec3 at(parent * glm::vec4(pivot, 1.0f));
    checkVec(glm::normalize(axis(m, 0)), glm::normalize(camera - at));
    CHECK(axis(m, 1).z == Catch::Approx(0.0f).margin(1e-4));
    CHECK(axis(m, 2).z > 0.0f);
    // Placed and sized by the parent.
    checkVec(glm::vec3(m * glm::vec4(pivot, 1.0f)), at);
    CHECK(glm::length(axis(m, 0)) == Catch::Approx(2.0f));
}

TEST_CASE("a card locked to Y keeps it", "[m2][billboard]") {
    const glm::mat4 m = m2BillboardBoneMatrix(kM2BillboardLockY, glm::mat4(1.0f), glm::vec3(0.0f),
                                              glm::vec3(0.0f), kStill, kOne, {0.0f, 5.0f, 7.0f});
    checkVec(axis(m, 1), {0.0f, 1.0f, 0.0f});
    checkVec(axis(m, 0), {0.0f, 0.0f, 1.0f});
    CHECK(glm::determinant(glm::mat3(m)) == Catch::Approx(1.0f));
}

TEST_CASE("a camera on the card or straight above it gives a usable matrix", "[m2][billboard]") {
    for (uint32_t flag : {kM2BillboardSpherical, kM2BillboardLockY, kM2BillboardLockZ}) {
        for (const glm::vec3 camera : {glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, 9.0f),
                                       glm::vec3(0.0f, 9.0f, 0.0f)}) {
            const glm::mat4 m = m2BillboardBoneMatrix(flag, glm::mat4(1.0f), glm::vec3(0.0f),
                                                      glm::vec3(0.0f), kStill, kOne, camera);
            CHECK(glm::determinant(glm::mat3(m)) == Catch::Approx(1.0f));
        }
    }
}
