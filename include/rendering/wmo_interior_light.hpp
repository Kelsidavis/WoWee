#pragma once

#include <cstdint>

#include <glm/glm.hpp>

namespace wowee::rendering {

/// MOHD flag: the building's ambient is not in its vertex colours.
///
/// Across the 3.3.5a buildings, no interior vertex colour is darker than the
/// ambient where this is clear, and most are where it is set.
inline constexpr uint32_t kWmoAmbientNotBaked = 0x2;
/// MOHD flag: the vertex colours are kept at half their strength.
inline constexpr uint32_t kWmoHalfVertexColors = 0x8;

/// The light on an interior vertex, from its baked colour and the building's
/// ambient. What the WMO fragment shader multiplies the texture by.
///
/// Dalaran and Stormwind keep the two apart, and taking the brighter of them
/// instead of the sum left their rooms at little more than the ambient (#241).
inline glm::vec3 wmoInteriorLight(const glm::vec3& vertexColor, const glm::vec3& ambient,
                                  uint32_t headerFlags) {
    if ((headerFlags & kWmoAmbientNotBaked) == 0) return vertexColor;
    const float strength = (headerFlags & kWmoHalfVertexColors) != 0 ? 2.0f : 1.0f;
    return glm::min(ambient + vertexColor * strength, glm::vec3(2.0f));
}

}  // namespace wowee::rendering
