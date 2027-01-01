#pragma once

#include <algorithm>
#include <cmath>

#include <glm/glm.hpp>

namespace wowee::ui {

/// The minimap draws the world rotated around the player and scaled from yards
/// to pixels. Both directions of that transform live here because the client
/// needs both: markers project outward, clicks invert back.
///
/// Offsets are minimap pixels measured from its centre with **+y down**, which
/// is ImGui's screen space and the space the marker code already worked in.
/// Deltas are render space, relative to the player.
struct MinimapView {
    /// Yards the minimap covers, centre to edge.
    float viewRadius = 100.0f;
    /// Half the minimap's on-screen width.
    float mapRadius = 70.0f;
    /// How far the map is turned, pre-resolved - see minimapBearing. Both are
    /// 1/0 when the map does not rotate with the camera, the default.
    float cosBearing = 1.0f;
    float sinBearing = 0.0f;
};

/// The angle that turns the map until a render-space direction points up it.
///
/// The one definition, for the shader that draws the map and for everything
/// placed on it. Each used to work its own out: the map came out a quarter turn
/// from the way the camera looked, and the marks on it mirrored besides.
inline float minimapBearing(const glm::vec3& forward) {
    return std::atan2(forward.y, forward.x);
}

/// Whether an offset from the centre is on the map, `inset` pixels in from its
/// edge. A square map has its corners as well.
inline bool minimapContains(float px, float py, float mapRadius, bool square,
                            float inset = 0.0f) {
    const float reach = mapRadius - inset;
    if (reach < 0.0f) return false;
    if (square) return std::abs(px) <= reach && std::abs(py) <= reach;
    return px * px + py * py <= reach * reach;
}

/// Where a unit direction from the centre meets the map's edge, `inset` pixels
/// in.
inline glm::vec2 minimapEdgePoint(float nx, float ny, float mapRadius, bool square,
                                  float inset = 0.0f) {
    float reach = mapRadius - inset;
    if (square) reach /= std::max({std::abs(nx), std::abs(ny), 1e-4f});
    return {nx * reach, ny * reach};
}

/// Render-space delta from the player to an offset in minimap pixels.
///
/// Exact inverse of the minimap display shader:
///   mapUV = playerUV + vec2(rotated.y, -rotated.x) * zoom * 2
/// where rotated = R(bearing) * vec2(-center.x, center.y). At bearing 0 render
/// +X is up the map and render +Y is to its left.
inline glm::vec2 renderDeltaToMinimapOffset(float dx, float dy, const MinimapView& v) {
    const float rx = -(dy * v.cosBearing - dx * v.sinBearing);
    const float ry = -(dy * v.sinBearing + dx * v.cosBearing);
    if (v.viewRadius <= 0.0f) return {0.0f, 0.0f};
    return {rx / v.viewRadius * v.mapRadius, ry / v.viewRadius * v.mapRadius};
}

/// An offset in minimap pixels back to a render-space delta from the player.
inline glm::vec2 minimapOffsetToRenderDelta(float px, float py, const MinimapView& v) {
    if (v.mapRadius <= 0.0f) return {0.0f, 0.0f};
    const float rx = px / v.mapRadius * v.viewRadius;
    const float ry = py / v.mapRadius * v.viewRadius;
    const float oldRx = -rx;
    const float rotX = oldRx * v.cosBearing - ry * v.sinBearing;
    const float rotY = oldRx * v.sinBearing + ry * v.cosBearing;
    return {-rotY, rotX};
}

}  // namespace wowee::ui
