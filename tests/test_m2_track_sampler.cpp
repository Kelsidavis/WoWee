#include <catch_amalgamated.hpp>
#include "rendering/m2_track_sampler.hpp"

using namespace wowee;
using rendering::m2_track::sampleFloat;

namespace {
pipeline::M2AnimationTrack track(const std::vector<float>& firstKeys) {
    pipeline::M2AnimationTrack t;
    for (float v : firstKeys) {
        t.sequences.emplace_back();
        t.sequences.back().timestamps = {0};
        t.sequences.back().floatValues = {v};
    }
    return t;
}
} // namespace

TEST_CASE("a track with one list answers for every animation", "[m2][track]") {
    // The celestial steed's body: 0.45 opaque, one list, 21 animations.
    const auto t = track({0.45f});
    CHECK(sampleFloat(t, 0, 0.0f, 0.0f, {}, 1.0f) == Catch::Approx(0.45f));
    CHECK(sampleFloat(t, 12, 500.0f, 0.0f, {}, 1.0f) == Catch::Approx(0.45f));
}

TEST_CASE("a track with a list per animation uses its own", "[m2][track]") {
    const auto t = track({0.25f, 0.75f});
    CHECK(sampleFloat(t, 1, 0.0f, 0.0f, {}, 1.0f) == Catch::Approx(0.75f));
}

TEST_CASE("no animation and no keys give the default", "[m2][track]") {
    CHECK(sampleFloat(track({0.25f}), -1, 0.0f, 0.0f, {}, 1.0f) == Catch::Approx(1.0f));
    CHECK(sampleFloat({}, 3, 0.0f, 0.0f, {}, 1.0f) == Catch::Approx(1.0f));
}
