#include "catch_amalgamated.hpp"
#include "rendering/wmo_interior_light.hpp"

using wowee::rendering::wmoInteriorLight;

TEST_CASE("a building with the ambient in its colours is lit by them as they are") {
    // Goldshire's inn: no flags.
    const glm::vec3 baked(0.45f, 0.40f, 0.33f);
    const glm::vec3 light = wmoInteriorLight(baked, {0.06f, 0.06f, 0.07f}, 0x0);
    CHECK(light.r == Catch::Approx(baked.r));
    CHECK(light.g == Catch::Approx(baked.g));
    CHECK(light.b == Catch::Approx(baked.b));
}

TEST_CASE("a building that keeps the ambient apart has it added") {
    // Dalaran: flags 0xf, a blue ambient and a lamp's warm pool on the floor.
    const glm::vec3 ambient = glm::vec3(53.0f, 66.0f, 90.0f) / 255.0f;
    const glm::vec3 lamp = glm::vec3(60.0f, 45.0f, 10.0f) / 255.0f;

    const glm::vec3 light = wmoInteriorLight(lamp, ambient, 0xf);
    CHECK(light.r == Catch::Approx(173.0f / 255.0f));
    CHECK(light.g == Catch::Approx(156.0f / 255.0f));
    CHECK(light.b == Catch::Approx(110.0f / 255.0f));

    // Away from any lamp the ambient is what is left.
    CHECK(wmoInteriorLight(glm::vec3(0.0f), ambient, 0xf).b == Catch::Approx(ambient.b));
    // Without the half-strength flag the colour is added once.
    CHECK(wmoInteriorLight(lamp, ambient, 0x7).r == Catch::Approx(113.0f / 255.0f));
}
