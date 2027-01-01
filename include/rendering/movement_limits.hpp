#pragma once

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <optional>
#include <glm/glm.hpp>

namespace wowee::rendering::movement {

// The retail client rejects ground steeper than 50 degrees and steps higher
// than roughly 0.6 yards. Keep these limits shared by terrain, WMO, and M2
// collision paths so release builds cannot silently diverge by surface type.
inline constexpr float kMaxWalkableSlopeDegrees = 50.0f;
inline constexpr float kMinWalkableNormalZ = 0.642787635f; // cos(50 degrees)
inline constexpr float kMaxStepUp = 0.60f;

inline bool isWalkableNormal(float normalZ) {
    return normalZ >= kMinWalkableNormalZ;
}

/// The upward component of the heightfield's normal at a point, from four
/// samples around it.
///
/// The terrain query answers a height and nothing else, so the slope limit that
/// governs WMO and M2 floors was never applied to the ground itself - the
/// constant for it existed and was only ever used as the fallback limit for
/// those other two. A mountain of any steepness was therefore walkable, held
/// back by nothing but the per-step height budget, which a smooth heightfield
/// never trips. This recovers the missing normal by finite difference.
///
/// sample() returns the height at a point, or nothing where there is no ground
/// - at a hole, or off the loaded tiles. A missing neighbour makes the slope
/// unknowable rather than steep, so the answer is 1 and the caller lets it
/// pass: refusing on absent data would stop the player at every tile edge.
template <typename SampleFn>
glm::vec3 heightfieldNormal(SampleFn&& sample, float x, float y, float spacing) {
    const auto west  = sample(x - spacing, y);
    const auto east  = sample(x + spacing, y);
    const auto south = sample(x, y - spacing);
    const auto north = sample(x, y + spacing);
    if (!west || !east || !south || !north) return {0.0f, 0.0f, 1.0f};

    const float dzdx = (*east - *west) / (2.0f * spacing);
    const float dzdy = (*north - *south) / (2.0f * spacing);
    return glm::vec3(-dzdx, -dzdy, 1.0f) / std::sqrt(dzdx * dzdx + dzdy * dzdy + 1.0f);
}

template <typename SampleFn>
float heightfieldNormalZ(SampleFn&& sample, float x, float y, float spacing) {
    return heightfieldNormal(sample, x, y, spacing).z;
}

/// Where a step taken in flight ends, when it would end inside the ground.
///
/// Flight has no use for the step-up budget that keeps a walker on the ground:
/// a flying mount at speed rises more than 0.6 yards a frame up any steep
/// slope, so the floor pick refused the hillside ahead as out of reach, and
/// nothing else holds the heightfield up in flight. The mount flew into the
/// hill and on through it.
///
/// So the step goes as far as the surface, and what is left of it slides along
/// the surface with the part driving into the slope taken out: a gentle rise
/// is skimmed up, a steep one climbed slowly, and a sheer face stops the step.
/// Flying straight down ends on the ground, which is how a landing starts.
///
/// Only a step that crosses the surface is touched. One that starts under it is
/// in a cave or a tunnel, or somewhere else this cannot vouch for, and ground
/// that answers nothing - a hole, a tile not loaded - is no ground.
template <typename SampleFn>
glm::vec3 flightStepAgainstGround(SampleFn&& sample, const glm::vec3& from,
                                  const glm::vec3& to, float normalSpacing) {
    const auto endGround = sample(to.x, to.y);
    if (!endGround || to.z >= *endGround) return to;
    // Feet on the ground read a hair either side of it.
    constexpr float kContactSlack = 0.25f;
    const auto startGround = sample(from.x, from.y);
    if (!startGround || from.z < *startGround - kContactSlack) return to;

    // Where along the step the feet meet the surface: from is above it (or
    // touching), to is below.
    const glm::vec3 step = to - from;
    float above = 0.0f;
    float below = 1.0f;
    for (int i = 0; i < 10; ++i) {
        const float mid = 0.5f * (above + below);
        const glm::vec3 p = from + step * mid;
        const auto ground = sample(p.x, p.y);
        if (!ground || p.z >= *ground) above = mid;
        else below = mid;
    }
    const glm::vec3 contact = from + step * above;

    glm::vec3 rest = step * (1.0f - above);
    const glm::vec3 n = heightfieldNormal(sample, contact.x, contact.y, normalSpacing);
    const float into = glm::dot(rest, n);
    if (into < 0.0f) rest -= into * n;

    glm::vec3 end = contact + rest;
    if (const auto ground = sample(end.x, end.y); ground && end.z < *ground) end.z = *ground;
    return end;
}

inline bool isReachableStep(float deltaZ) {
    return deltaZ >= -0.25f && deltaZ <= kMaxStepUp;
}

/// Whether the outdoor heightfield at this spot is a roof rather than a floor.
///
/// Inside an interior WMO group - Undercity's halls, a building's rooms - the
/// heightfield overhead is meaningless, and letting it stand as a floor
/// candidate kicks the player up to the surface whenever the WMO floor query
/// finds nothing underfoot.
///
/// But being "inside" is decided by bounding-box containment, and an
/// underground WMO's interior box reaches up through the ground above it. So
/// standing on the hillside over a cave counts as inside, and discarding the
/// terrain there leaves the WMO as the only candidate - whose nearest surface
/// below is the cave's ceiling. The player drops through the hill they are
/// walking on and stands on the roof of the room underneath.
///
/// Hence the height test as well as the containment one: ground higher than the
/// player could step onto cannot be the ground they are standing on, which is
/// the whole of what the veto ever meant. Undercity's surface sits ~113m above
/// its halls and is still refused; a hillside at the feet is kept.
/// Whether this ground is too far above the feet to be the ground underfoot.
///
/// The one question behind both rules below: terrain the player could not step
/// onto is not terrain they are standing on.
inline bool terrainOutOfReach(float terrainZ, float feetZ, float stepUpBudget) {
    return terrainZ > feetZ + stepUpBudget + 0.5f;
}

inline bool terrainIsOverheadRoof(bool insideInteriorWmo, float terrainZ,
                                  float feetZ, float stepUpBudget) {
    return insideInteriorWmo && terrainOutOfReach(terrainZ, feetZ, stepUpBudget);
}

/// The height a floor pick should measure "nearest" from.
///
/// Nearest to the feet is right while the player is standing: it is what lets a
/// step onto a ledge win once the feet are level with it, and what stops a
/// stray frame on the storey above latching the pick up there.
///
/// It is wrong the moment the feet are under the floor they are on. At the
/// Undercity elevator ramp the feet sat 2.81 below the landing - still a
/// candidate - and 2.39 above the hall floor five yards further down, so
/// measured from the feet the lower one was nearer by 0.42 and the player
/// dropped through the ramp. Below the last ground by more than a step is
/// falling, whatever the grounded flag says, so anchor where the airborne case
/// already anchors and the floor underfoot wins by its true margin.
///
/// This cannot haul anyone up onto a floor they really walked off: once they
/// are past its edge it is not a candidate over their feet at all.
inline bool standingOnLastGround(bool grounded, float feetZ, float lastGroundZ) {
    return grounded && feetZ > lastGroundZ - kMaxStepUp;
}

inline float floorArbitrationAnchor(bool grounded, float feetZ, float lastGroundZ) {
    return standingOnLastGround(grounded, feetZ, lastGroundZ) ? feetZ : lastGroundZ;
}

/// Where to look down from for a floor while falling, or nothing when the usual
/// probe from the last ground reaches far enough.
///
/// Airborne, the last ground is whatever floor was last seen below, and one
/// frame over a gap may see one far down. Probing from there on, every floor
/// above it went unseen and the player fell through it. A floor the feet were
/// above a frame ago is one to land on, never the ceiling of a jump.
[[nodiscard]] inline std::optional<float> fallProbeTop(bool grounded, float verticalVelocity,
                                                       float previousFeetZ,
                                                       float usualProbeZ) {
    constexpr float kClearance = 0.05f;
    const float top = previousFeetZ + kClearance;
    if (grounded || verticalVelocity >= 0.0f || top <= usualProbeZ) return std::nullopt;
    return top;
}

/// At a tunnel seam, whether the WMO floor should be taken over the terrain.
///
/// Take it only when the terrain is not ground the player could be standing
/// on. That is what a tunnel mouth looks like from inside it: the heightfield
/// overhead is the hillside over the tunnel, and letting it win would lift the
/// player back out rather than let them walk in.
///
/// The seam used to prefer the WMO floor whatever it was, and that also fires
/// where a ramp merely passes under the heightfield beside it. The Orgrimmar
/// valley entrance runs its ramp about 1.3 yards below the ground it meets, so
/// a player standing on that ground - terrain right at their feet - was pulled
/// down onto the ramp and ended up inside the hillside, walking through the
/// terrain with the ramp overhead.
///
/// Measured against the feet rather than against the gap between the two
/// surfaces: 1.3 yards is more than a step, so a gap test calls the Orgrimmar
/// ramp a tunnel. Where the player is standing answers it and the gap does not.
inline bool wmoFloorIsWayIn(float terrainZ, float feetZ, float stepUpBudget) {
    return terrainOutOfReach(terrainZ, feetZ, stepUpBudget);
}

/// Where a step taken in flight ends, when it would end above a ceiling.
///
/// Wall collision leaves out surfaces flat enough to stand on, because the
/// floor pick answers for those - from above. From below nothing did, and a
/// flying mount climbed through every storey of a tower.
///
/// `cast(origin, direction, reach)` answers the nearest surface along a ray as
/// a distance and an upward normal, or nothing. The step is cast from the
/// middle of the body, so a sloping ceiling flown into sideways turns it along
/// the slope, and then what is over the head takes back any climb there is no
/// room for. It never pushes the feet below where they were, so standing under
/// something low is not being held down.
template <typename CastFn>
glm::vec3 flightStepUnderCeiling(CastFn&& cast, const glm::vec3& from, const glm::vec3& to,
                                 float bodyHeight) {
    const glm::vec3 up(0.0f, 0.0f, 1.0f);
    const glm::vec3 middle(0.0f, 0.0f, 0.5f * bodyHeight);
    constexpr float kClearance = 0.3f;

    glm::vec3 end = to;
    const glm::vec3 step = to - from;
    const float length = glm::length(step);
    if (length < 1e-4f) return to;
    const glm::vec3 direction = step / length;
    if (const auto hit = cast(from + middle, direction, length + kClearance);
        hit && isWalkableNormal(hit->normal.z) && glm::dot(direction, hit->normal) > 0.0f) {
        const float free = std::clamp(hit->distance - kClearance, 0.0f, length);
        glm::vec3 rest = direction * (length - free);
        rest -= std::max(0.0f, glm::dot(rest, hit->normal)) * hit->normal;
        end = from + direction * free + rest;
    }

    if (end.z > from.z) {
        const float headroom = bodyHeight - middle.z;
        // From the height the step started at, so a fast climb cannot start the
        // cast on the far side of the ceiling.
        const glm::vec3 under(end.x, end.y, from.z);
        const float climb = end.z - from.z;
        if (const auto hit = cast(under + middle, up, headroom + climb)) {
            end.z = from.z + std::clamp(hit->distance - headroom, 0.0f, climb);
        }
    }
    return end;
}

/// The floor a player entering the world stands on: the one nearest the height
/// the server gave. The highest within reach is the storey above, or the hill
/// over a cave, as often as it is the right one.
[[nodiscard]] inline std::optional<float> entryFloor(
    float serverZ, std::initializer_list<std::optional<float>> floors) {
    std::optional<float> best;
    for (const auto& floor : floors) {
        if (floor && (!best || std::abs(*floor - serverZ) < std::abs(*best - serverZ))) best = floor;
    }
    return best;
}

/// Whether a player who may fly comes into the world already in the air: the
/// floor under where the server put them is out of reach, or there is none.
/// Wrong only briefly if the floor has yet to load, since touching it lands.
[[nodiscard]] inline bool entersWorldFlying(float serverZ, std::optional<float> floorZ) {
    constexpr float kStandingSlack = 2.0f;
    return !floorZ || serverZ - *floorZ > kStandingSlack;
}

/// The height to hold a character at for one more frame when the floor beside a
/// structure is suddenly far below, which may be a ray that missed the structure.
/// `holdTopZ` is where the hold began. Nothing once it has sunk further than a
/// step: the structure could not be stepped back onto, so the drop is real.
[[nodiscard]] inline std::optional<float> structureHold(float lastGroundZ, float holdTopZ) {
    constexpr float kSinkPerFrame = 0.20f;
    constexpr float kRounding = 0.01f;
    const float heldZ = lastGroundZ - kSinkPerFrame;
    if (holdTopZ - heldZ > kMaxStepUp + kRounding) return std::nullopt;
    return heldZ;
}

/// Whether a player who may fly and has lost the ground takes off rather than
/// falls: riding off a ledge is flying on from it. `floorZ` is the floor below,
/// or nothing when none has been found for longer than a seam between floors.
///
/// Not for a bump at riding speed, which breaks contact for a frame or two, nor
/// for a drop short enough to step down.
[[nodiscard]] inline bool ledgeTakesOff(float feetZ, std::optional<float> floorZ,
                                        float airborneSeconds) {
    constexpr float kBumpSeconds = 0.15f;
    return airborneSeconds >= kBumpSeconds && entersWorldFlying(feetZ, floorZ);
}

} // namespace wowee::rendering::movement
