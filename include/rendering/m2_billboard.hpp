#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cmath>
#include <cstdint>

namespace wowee::rendering {

/// Bone flags that turn what the bone carries toward the camera: all the way
/// round, or about the bone's own Y or Z axis only. A glow card is the first
/// kind, a portal the last.
constexpr uint32_t kM2BillboardSpherical = 0x08;
constexpr uint32_t kM2BillboardLockY = 0x20;
constexpr uint32_t kM2BillboardLockZ = 0x40;
constexpr uint32_t kM2BillboardMask = kM2BillboardSpherical | kM2BillboardLockY | kM2BillboardLockZ;

/// The model-space matrix of a billboard bone, its parent's included.
///
/// Built here rather than multiplied onto the parent, because the parent must
/// place and size the card but not turn it: a glow on an animated leg would
/// otherwise swing with the leg. A card is authored facing +X, with Z up.
inline glm::mat4 m2BillboardBoneMatrix(uint32_t flags, const glm::mat4& parent,
                                       const glm::vec3& pivot, const glm::vec3& translation,
                                       const glm::quat& rotation, const glm::vec3& scale,
                                       const glm::vec3& cameraInModel) {
    const glm::vec3 origin(parent * glm::vec4(pivot + translation, 1.0f));
    const glm::mat3 parent3(parent);
    const glm::vec3 parentScale(glm::length(parent3[0]), glm::length(parent3[1]),
                                glm::length(parent3[2]));
    const glm::mat3 authored = parent3 * glm::mat3_cast(rotation);
    constexpr float kTiny = 1e-6f;
    const auto unit = [](const glm::vec3& v, const glm::vec3& fallback) {
        const float len2 = glm::dot(v, v);
        return len2 > kTiny ? v * glm::inversesqrt(len2) : fallback;
    };

    const glm::vec3 toCamera = cameraInModel - origin;
    glm::vec3 x = unit(authored[0], glm::vec3(1, 0, 0));
    glm::vec3 y;
    glm::vec3 z;
    if (flags & kM2BillboardSpherical) {
        x = unit(toCamera, x);
        // Model +Z is up unless the view runs along it, where the cross
        // product collapses and the card would spin.
        const glm::vec3 up = std::abs(x.z) > 0.999f ? glm::vec3(0, 1, 0) : glm::vec3(0, 0, 1);
        y = glm::normalize(glm::cross(up, x));
        z = glm::cross(x, y);
    } else if (flags & kM2BillboardLockY) {
        y = unit(authored[1], glm::vec3(0, 1, 0));
        x = unit(toCamera - y * glm::dot(toCamera, y), x);
        z = glm::cross(x, y);
    } else {
        z = unit(authored[2], glm::vec3(0, 0, 1));
        x = unit(toCamera - z * glm::dot(toCamera, z), x);
        y = glm::cross(z, x);
    }

    const glm::vec3 size = parentScale * scale;
    glm::mat4 m(1.0f);
    m[0] = glm::vec4(x * size.x, 0.0f);
    m[1] = glm::vec4(y * size.y, 0.0f);
    m[2] = glm::vec4(z * size.z, 0.0f);
    m[3] = glm::vec4(origin, 1.0f);
    return glm::translate(m, -pivot);
}

} // namespace wowee::rendering
