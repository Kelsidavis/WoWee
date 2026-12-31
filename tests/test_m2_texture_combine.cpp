#include <catch_amalgamated.hpp>
#include "rendering/m2_texture_combine.hpp"
#include "rendering/m2_track_sampler.hpp"

using namespace wowee;
using rendering::M2TextureCombine;
using rendering::m2TextureCombine;

namespace {
// The tables of creature/celestialhorse/celestialhorse.m2.
pipeline::M2Model steed() {
    pipeline::M2Model m;
    m.globalFlags = 0x1b;
    m.textureCombiners = {1, 3, 0, 4};
    m.textureCoordLookup = {0xFFFF, 0xFFFF, 0, 0xFFFF};
    return m;
}

pipeline::M2Batch batch(uint16_t shader, uint16_t textures, uint16_t coords) {
    pipeline::M2Batch b{};
    b.shader = shader;
    b.textureCount = textures;
    b.textureUnit = coords;
    return b;
}
} // namespace

TEST_CASE("the steed's body adds one reflection to another", "[m2][combine]") {
    const auto c = m2TextureCombine(steed(), batch(0, 2, 0), 2);
    CHECK(c.op == M2TextureCombine::Add);
    CHECK_FALSE(c.firstOpaque);
    CHECK(c.firstEnvironment);
    CHECK(c.secondEnvironment);
}

TEST_CASE("the steed's armour is its skin with a shine over it", "[m2][combine]") {
    const auto c = m2TextureCombine(steed(), batch(2, 2, 2), 0);
    CHECK(c.op == M2TextureCombine::Mod2x);
    CHECK(c.firstOpaque);
    CHECK_FALSE(c.firstEnvironment);
    CHECK(c.secondEnvironment);
}

TEST_CASE("one texture stays one texture", "[m2][combine]") {
    const auto c = m2TextureCombine(steed(), batch(0, 1, 2), 4);
    CHECK(c.op == M2TextureCombine::None);
    CHECK_FALSE(c.firstEnvironment);
}

TEST_CASE("a batch on the second UV set keeps its first texture alone", "[m2][combine]") {
    auto m = steed();
    m.textureCoordLookup = {0, 1};
    CHECK(m2TextureCombine(m, batch(0, 2, 0), 0).op == M2TextureCombine::None);
}

TEST_CASE("a model without the combiner table reflects only when blended", "[m2][combine]") {
    auto m = steed();
    m.globalFlags = 0;
    m.textureCombiners.clear();
    CHECK(m2TextureCombine(m, batch(0, 2, 0), 2).op == M2TextureCombine::None);
    CHECK(m2TextureCombine(m, batch(0, 1, 0), 2).firstEnvironment);
    CHECK_FALSE(m2TextureCombine(m, batch(0, 1, 0), 0).firstEnvironment);
}

TEST_CASE("indices past the tables are not read", "[m2][combine]") {
    const auto c = m2TextureCombine(steed(), batch(3, 2, 40), 2);
    CHECK(c.op == M2TextureCombine::None);
    CHECK_FALSE(c.firstEnvironment);
}
