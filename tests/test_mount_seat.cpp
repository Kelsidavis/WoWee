// Where a rider sits on a mount: the model's own seat, or a guess without one.
#include <catch_amalgamated.hpp>

#include "core/mount_seat.hpp"

using wowee::core::mountSeatHeight;
using namespace wowee::pipeline;

namespace {

M2Model modelBetween(float minZ, float maxZ) {
    M2Model model;
    for (const float z : {minZ, maxZ}) {
        M2Vertex v{};
        v.position = glm::vec3(0.0f, 0.0f, z);
        model.vertices.push_back(v);
    }
    return model;
}

}  // namespace

TEST_CASE("the seat the model names is used over its silhouette", "[mount]") {
    // Gryphon_ArmoredMount: the wings reach 3.2 and the saddle is at 1.57.
    M2Model model = modelBetween(0.0f, 3.18f);
    M2Attachment seat{};
    seat.id = 0;
    seat.position = glm::vec3(0.22f, 0.0f, 1.57f);
    model.attachments.push_back(seat);
    CHECK(mountSeatHeight(model) == Catch::Approx(1.57f));
}

TEST_CASE("without a seat the height is a guess from the vertices", "[mount]") {
    CHECK(mountSeatHeight(modelBetween(0.0f, 3.0f)) == Catch::Approx(2.4f));
    CHECK(mountSeatHeight(modelBetween(-2.0f, 0.5f)) == Catch::Approx(1.875f));
    CHECK(mountSeatHeight(modelBetween(0.0f, 0.3f)) == Catch::Approx(1.8f));
    CHECK(mountSeatHeight(M2Model{}) == Catch::Approx(1.8f));
}
