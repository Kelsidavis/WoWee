#pragma once

#include "pipeline/m2_loader.hpp"

#include <algorithm>
#include <limits>

namespace wowee::core {

/// How far above a mount's feet its rider sits, in model units.
///
/// The seat is not something to derive: the artist placed it, as attachment 0
/// ("MountMain"), and every rideable model carries one. Without it this is a
/// guess from the tallest vertex, which is right for a horse and wrong for
/// anything with wings, a mast or handlebars: the motorcycle's tallest vertex
/// is 5.11 against a seat at 0.76. The vertices rather than the header bounds,
/// which can be inaccurate.
inline float mountSeatHeight(const pipeline::M2Model& model) {
    constexpr float kDefaultHeight = 1.8f;
    for (const auto& att : model.attachments) {
        if (att.id != 0) continue;
        if (att.position.z > 0.1f) return att.position.z;
        break;
    }
    if (model.vertices.empty()) return kDefaultHeight;

    float minZ = std::numeric_limits<float>::max();
    float maxZ = std::numeric_limits<float>::lowest();
    for (const auto& v : model.vertices) {
        minZ = std::min(minZ, v.position.z);
        maxZ = std::max(maxZ, v.position.z);
    }
    const float extent = maxZ - minZ;
    if (extent <= 0.5f) return kDefaultHeight;
    if (maxZ * 0.8f >= 1.0f) return maxZ * 0.8f;
    if (extent * 0.75f >= 1.0f) return extent * 0.75f;
    return kDefaultHeight;
}

} // namespace wowee::core
