// What becomes of the server's packets about a door: how it swings and stands,
// and whether it stops a body. Needs neither a server nor a graphics card. See
// game_replay.hpp.
#include <catch_amalgamated.hpp>

#include "core/entity_spawn_callback_handler.hpp"
#include "core/entity_spawner.hpp"
#include "game_replay.hpp"
#include "pipeline/asset_manager.hpp"
#include "rendering/animation/animation_ids.hpp"
#include "rendering/m2_renderer.hpp"
#include "rendering/m2_renderer_internal.h"
#include "rendering/renderer.hpp"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using replay::Session;
using replay::UpdateObject;

namespace {

using wowee::game::ObjectType;
using wowee::game::Opcode;
using wowee::game::UF;
using wowee::game::wireOpcode;
using wowee::network::Packet;
namespace go_state = wowee::game::go_state;
namespace go_type = wowee::game::go_type;

constexpr uint64_t kObject = 0xF110000000000001ull;
constexpr uint32_t kEntry = 160870;

using States = std::vector<uint8_t>;

Packet hasType(uint32_t type) { return replay::gameObjectInfo(kEntry, type, "Quarry Gate"); }

/// A packet that carries only the object's guid.
Packet aboutObject(Opcode opcode) {
    Packet p(wireOpcode(opcode));
    p.writeUInt64(kObject);
    return p;
}

/// A session with one game object, and the states the client was told of.
struct ObjectInView {
    Session session;
    States states;

    explicit ObjectInView(const UpdateObject::Fields& extra = {}) {
        session.handler().setGameObjectStateCallback([this](uint64_t guid, uint8_t state) {
            CHECK(guid == kObject);
            states.push_back(state);
        });
        UpdateObject::Fields fields{{UF::OBJECT_FIELD_ENTRY, kEntry}};
        fields.insert(extra.begin(), extra.end());
        session.receive(UpdateObject().create(kObject, ObjectType::GAMEOBJECT, fields));
    }

    void learnType(uint32_t type) { session.receive(hasType(type)); }

    /// The states told of by such a packet.
    States after(Opcode opcode) {
        states.clear();
        session.receive(aboutObject(opcode));
        return states;
    }
};

}  // namespace

TEST_CASE("a door coming into view has the state the server gave it", "[replay][door]") {
    CHECK(ObjectInView({{UF::GAMEOBJECT_BYTES_1, 0xFF000001u}}).states == States{go_state::READY});
    CHECK(ObjectInView({{UF::GAMEOBJECT_BYTES_1, 0xFF000000u}}).states == States{go_state::ACTIVE});
    // Open, with nothing else in the field: zero, so the server leaves it out.
    CHECK(ObjectInView().states == States{go_state::ACTIVE});
}

TEST_CASE("the despawn animation does not open a door", "[replay][door]") {
    ObjectInView object({{UF::GAMEOBJECT_BYTES_1, 0xFF000001u}});
    SECTION("nor a button or a trapdoor") {
        for (const uint32_t type : {go_type::DOOR, go_type::BUTTON, go_type::TRAPDOOR}) {
            CAPTURE(type);
            object.learnType(type);
            CHECK(object.after(Opcode::SMSG_GAMEOBJECT_DESPAWN_ANIM).empty());
        }
    }
    SECTION("nor anything that could be one") {
        CHECK(object.after(Opcode::SMSG_GAMEOBJECT_DESPAWN_ANIM).empty());
    }
    SECTION("but it springs a trap") {
        object.learnType(go_type::TRAP);
        CHECK(object.after(Opcode::SMSG_GAMEOBJECT_DESPAWN_ANIM) == States{go_state::ACTIVE});
    }
}

TEST_CASE("a reset game object is shut", "[replay][door]") {
    ObjectInView object;
    CHECK(object.after(Opcode::SMSG_GAMEOBJECT_RESET_STATE) == States{go_state::READY});
}

TEST_CASE("a solid door is found over its whole mesh", "[door]") {
    wowee::rendering::M2ModelGPU gate;
    gate.boundMin = {-10, -1, 0};
    gate.boundMax = {10, 1, 20};
    gate.collision.vertices = {{-10, 0, 0}, {10, 0, 0}, {10, 0, 20}, {-10, 0, 20}};
    gate.collision.indices = {0, 1, 2, 0, 2, 3};
    gate.collision.build();

    glm::vec3 lo, hi;
    wowee::rendering::getInstanceCollisionBounds(gate, true, lo, hi);
    for (const auto& v : gate.collision.vertices) {
        CHECK(glm::all(glm::lessThanEqual(lo, v)));
        CHECK(glm::all(glm::greaterThanEqual(hi, v)));
    }
    // Any other doodad keeps the tight box.
    wowee::rendering::getInstanceCollisionBounds(gate, false, lo, hi);
    CHECK(hi.x == Catch::Approx(6.6f));
}

// ── The door in the world ────────────────────────────────────────────────────
//
// From the packet to the pose and the collision, through the client's own
// callbacks, EntitySpawner and M2Renderer. Only the model is put in by hand:
// loading one needs a graphics card.

namespace wowee::rendering {

struct WorldTestAccess {
    static M2Renderer& addM2Renderer(Renderer& renderer) {
        renderer.m2Renderer = std::make_unique<M2Renderer>();
        return *renderer.m2Renderer;
    }
    static void addModel(M2Renderer& m2, uint32_t modelId, M2ModelGPU model) {
        m2.models.emplace(modelId, std::move(model));
    }
    static const M2Instance& instance(const M2Renderer& m2, uint32_t instanceId) {
        return m2.instances[m2.instanceIndexById.at(instanceId)];
    }

    /// As if the display id had been looked up and its model loaded before.
    static void addDisplay(core::EntitySpawner& spawner, uint32_t displayId, uint32_t modelId) {
        spawner.gameObjectLookupsBuilt_ = true;
        spawner.gameObjectDisplayIdToPath_[displayId] = "World\\Fake\\FakeGate.m2";
        spawner.gameObjectDisplayIdModelCache_[displayId] = modelId;
    }

    /// Makes the records the cull shader reads, as a frame does.
    static void makeCullRecords(M2Renderer& m2) {
        m2.cullRecordsMadeWith_ = {.layoutVersion = m2.instanceLayoutVersion_,
                                   .maxRenderDistanceSq = 1e6f,
                                   .viewCap = 1000.0f,
                                   .groundDetailMaxDistance = 100.0f};
        m2.cullRecords_.clear();
        for (const M2Instance& instance : m2.instances) {
            m2.cullRecords_.push_back(M2Renderer::makeCullRecord(instance, m2.cullRecordsMadeWith_));
        }
    }
    /// Whether those records still say where everything is.
    static bool cullRecordsAreCurrent(const M2Renderer& m2) {
        REQUIRE(m2.cullRecordsMadeWith_.layoutVersion == m2.instanceLayoutVersion_);
        REQUIRE(m2.cullRecords_.size() == m2.instances.size());
        for (std::size_t i = 0; i < m2.instances.size(); ++i) {
            const auto fresh = M2Renderer::makeCullRecord(m2.instances[i], m2.cullRecordsMadeWith_);
            if (std::memcmp(&fresh, &m2.cullRecords_[i], sizeof(fresh)) != 0) return false;
        }
        return true;
    }
};

}  // namespace wowee::rendering

namespace {

using wowee::rendering::M2ModelGPU;
using wowee::rendering::M2Renderer;
using wowee::rendering::WorldTestAccess;
namespace anim = wowee::rendering::anim;

constexpr uint32_t kDisplay = 411;
constexpr uint32_t kModel = 1;

// As wide as the Quarry Gate: the box other doodads are found by would leave
// holes at its sides.
constexpr float kHalfWidth = 8.0f;
constexpr float kHalfDepth = 0.2f;
constexpr float kHeight = 12.0f;
constexpr float kBody = 0.5f;
constexpr float kStopsAt = kHalfDepth + kBody;

/// An animation that turns the leaf on its hinge.
struct Swing {
    uint32_t animationId;
    float fromDegrees, toDegrees;
};

constexpr float kSwingSeconds = 1.0f;
constexpr Swing kStand{anim::STAND, 0, 0};
constexpr Swing kOpen{anim::OPEN, 0, 90};
constexpr Swing kClose{anim::CLOSE, 90, 0};
constexpr Swing kDestroy{anim::DESTROY, 0, -90};
constexpr Swing kClosed{anim::CLOSED, 0, 0};
constexpr Swing kOpened{anim::OPENED, 90, 90};

/// Four walls wound to look outward, and a top to stand on.
M2ModelGPU::CollisionMesh box(const glm::vec3& lo, const glm::vec3& hi) {
    M2ModelGPU::CollisionMesh mesh;
    mesh.vertices = {{lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z}, {lo.x, hi.y, lo.z},
                     {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
    mesh.indices = {0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6,
                    3, 0, 4, 3, 4, 7, 4, 5, 6, 4, 6, 7};
    mesh.build();
    return mesh;
}

M2ModelGPU gateWith(std::initializer_list<Swing> swings) {
    M2ModelGPU gate;
    gate.name = "World\\Fake\\FakeGate.m2";
    gate.boundMin = {-kHalfWidth, -kHalfDepth, 0};
    gate.boundMax = {kHalfWidth, kHalfDepth, kHeight};
    gate.boundRadius = glm::length(gate.boundMax - gate.boundMin) / 2.0f;
    gate.collision = box(gate.boundMin, gate.boundMax);
    gate.hasAnimation = true;

    wowee::pipeline::M2Bone hinge{};
    hinge.keyBoneId = -1;
    hinge.parentBone = -1;
    hinge.pivot = {-kHalfWidth, 0, 0};
    hinge.rotation.interpolationType = 1;
    constexpr auto kLength = static_cast<uint32_t>(kSwingSeconds * 1000.0f);
    const auto turned = [](float degrees) {
        return glm::angleAxis(glm::radians(degrees), glm::vec3(0, 0, 1));
    };
    for (const Swing& swing : swings) {
        wowee::pipeline::M2Sequence sequence{};
        sequence.id = swing.animationId;
        sequence.duration = kLength;
        gate.sequences.push_back(sequence);
        wowee::pipeline::M2AnimationTrack::SequenceKeys keys;
        keys.timestamps = {0, kLength};
        keys.quatValues = {turned(swing.fromDegrees), turned(swing.toDegrees)};
        hinge.rotation.sequences.push_back(keys);
    }
    gate.bones.push_back(hinge);
    return gate;
}

M2ModelGPU fakeGate() { return gateWith({kStand, kOpen, kClose, kDestroy}); }

/// A gate the server puts in the world, somebody who looks at it and somebody
/// who walks. Places are relative to the gate: x along it, y through it.
class GateInWorld {
public:
    explicit GateInWorld(M2ModelGPU model = fakeGate())
        : m2_(WorldTestAccess::addM2Renderer(renderer_)),
          spawner_(&renderer_, &assets_, &session_.handler(), &services_),
          callbacks_(spawner_, renderer_, session_.handler(), [](uint64_t) { return false; }) {
        WorldTestAccess::addModel(m2_, kModel, std::move(model));
        WorldTestAccess::addDisplay(spawner_, kDisplay, kModel);
        callbacks_.setupCallbacks();
    }
    // Despawns the gate while what the callbacks call still exists.
    ~GateInWorld() { session_.handler().disconnect(); }
    GateInWorld(const GateInWorld&) = delete;
    GateInWorld& operator=(const GateInWorld&) = delete;

    /// Comes into view near the Quarry Gate's place, at an odd angle.
    void appear(uint8_t state) {
        UpdateObject::Fields fields{{UF::OBJECT_FIELD_ENTRY, kEntry},
                                    {UF::GAMEOBJECT_DISPLAYID, kDisplay}};
        // The server leaves out a field that is zero.
        if (state != 0) fields[UF::GAMEOBJECT_BYTES_1] = state;
        session_.receive(UpdateObject().create(kObject, ObjectType::GAMEOBJECT, fields, false,
                                               {-6749.2f, -1161.6f, 187.5f, 2.1f}));
        // One call builds only what fits its time budget.
        for (int i = 0; i < 100 && !isStanding(); ++i) spawner_.update();
        REQUIRE(isStanding());
    }
    void learnType(uint32_t type) { session_.receive(hasType(type)); }
    void changeTo(uint8_t state) {
        session_.receive(UpdateObject().values(kObject, {{UF::GAMEOBJECT_BYTES_1, state}}));
    }
    void receive(Opcode opcode) { session_.receive(aboutObject(opcode)); }
    void goOutOfView() {
        Packet p = aboutObject(Opcode::SMSG_DESTROY_OBJECT);
        p.writeUInt8(0);
        session_.receive(p);
        REQUIRE_FALSE(spawner_.isGameObjectSpawned(kObject));
    }

    /// As when the map changes: the renderer drops every instance at once.
    void loseInstances() { m2_.clearInstances(); }

    void lookAway() { looking_ = false; }
    void lookBack() { looking_ = true; }

    /// Lets time run at 50 frames a second; returns the angle in each.
    std::vector<float> watch(float seconds) {
        constexpr float kFrame = 0.02f;
        const glm::vec3 eye = toWorld({0, -40, 2});
        const glm::vec3 at = toWorld({0, looking_ ? 0.0f : -80.0f, 2});
        const glm::mat4 view = glm::lookAt(eye, at, glm::vec3(0, 0, 1));
        const glm::mat4 projection = glm::perspective(glm::radians(60.0f), 1.6f, 0.1f, 1000.0f);
        std::vector<float> angles;
        for (int i = 0; i < std::lround(seconds / kFrame); ++i) {
            m2_.update(kFrame, eye, projection * view);
            angles.push_back(angle());
        }
        return angles;
    }
    /// How far it is drawn open, in degrees.
    [[nodiscard]] float angle() const {
        const auto& bones = instance().boneMatrices;
        REQUIRE(bones.size() == 1);
        return glm::degrees(std::atan2(bones[0][0][1], bones[0][0][0]));
    }

    /// Holds the key down for some yards, in steps as the client divides them.
    [[nodiscard]] glm::vec3 walk(const glm::vec3& from, const glm::vec2& direction, float yards,
                                 float step = 0.1f) const {
        glm::vec3 at = toWorld(from);
        const glm::vec3 delta =
            toWorld(from + glm::vec3(glm::normalize(direction) * step, 0.0f)) - at;
        for (int i = 0; i < std::lround(yards / step); ++i) {
            const glm::vec3 candidate = at + delta;
            glm::vec3 adjusted = candidate;
            m2_.checkCollision(at, candidate, adjusted, kBody);
            at = {adjusted.x, adjusted.y, candidate.z};
        }
        return glm::inverse(instance().modelMatrix) * glm::vec4(at, 1.0f);
    }
    /// How far through the gate somebody gets who walks at it from 3 yards.
    [[nodiscard]] float fromTheFront(float x = 0.0f, float step = 0.1f) const {
        return walk({x, -3, 0}, {0, 1}, 6, step).y;
    }
    [[nodiscard]] float fromBehind(float x = 0.0f, float step = 0.1f) const {
        return walk({x, 3, 0}, {0, -1}, 6, step).y;
    }

    /// Runs at the gate and jumps, so as to be highest at its middle. How far
    /// through it somebody has got when back on the ground.
    [[nodiscard]] float jumpAtIt() const {
        constexpr float kRun = 7.0f, kUp = 7.96f, kGravity = 19.29f, kFrame = 1.0f / 60.0f;
        const auto heightAt = [](float t) { return kUp * t - 0.5f * kGravity * t * t; };
        glm::vec3 at = toWorld({0, -kRun * kUp / kGravity, 0});
        const glm::vec3 along = toWorld({0, 1, 0}) - toWorld({0, 0, 0});
        const float ground = at.z;
        for (float t = kFrame; heightAt(t) > 0.0f; t += kFrame) {
            glm::vec3 candidate = at + along * (kRun * kFrame);
            candidate.z = ground + heightAt(t);
            glm::vec3 adjusted = candidate;
            m2_.checkCollision(at, candidate, adjusted, kBody, true);
            at = {adjusted.x, adjusted.y, candidate.z};
        }
        return (glm::inverse(instance().modelMatrix) * glm::vec4(at, 1.0f)).y;
    }

    void checkStopsThePlayer() const {
        for (const float x : {-7.9f, -5.0f, -2.0f, 0.0f, 2.0f, 5.0f, 7.9f}) {
            CAPTURE(x);
            CHECK(fromTheFront(x) == Catch::Approx(-kStopsAt).margin(0.02));
            CHECK(fromBehind(x) == Catch::Approx(kStopsAt).margin(0.02));
        }
    }
    void checkLetsThePlayerThrough() const {
        // In steps so small that the weak push of other doodads would stop them.
        constexpr float kSmallStep = 0.01f;
        CHECK(fromTheFront(0, kSmallStep) > 2.5f);
        CHECK(fromBehind(0, kSmallStep) < -2.5f);
    }

private:
    [[nodiscard]] bool isStanding() const {
        return spawner_.isGameObjectSpawned(kObject) &&
               m2_.hasInstance(spawner_.getGameObjectInstances().at(kObject).instanceId);
    }
    [[nodiscard]] const wowee::rendering::M2Instance& instance() const {
        return WorldTestAccess::instance(
            m2_, spawner_.getGameObjectInstances().at(kObject).instanceId);
    }
    [[nodiscard]] glm::vec3 toWorld(const glm::vec3& p) const {
        return instance().modelMatrix * glm::vec4(p, 1.0f);
    }

    Session session_;
    wowee::pipeline::AssetManager assets_;  // never initialized: there is nothing to read
    wowee::game::GameServices services_;
    wowee::rendering::Renderer renderer_;
    M2Renderer& m2_;
    wowee::core::EntitySpawner spawner_;
    wowee::core::EntitySpawnCallbackHandler callbacks_;
    bool looking_ = true;
};

// Not called near: a macro in windows.h.
auto aboutDegrees(float degrees) { return Catch::Approx(degrees).margin(2.5); }

}  // namespace

TEST_CASE("a door opens when the server opens it, and lets the player through", "[replay][door]") {
    GateInWorld gate;
    gate.appear(go_state::READY);
    gate.learnType(go_type::DOOR);
    gate.watch(3);
    CHECK(gate.angle() == aboutDegrees(0));
    gate.checkStopsThePlayer();

    gate.changeTo(go_state::ACTIVE);
    gate.watch(kSwingSeconds / 2);
    CHECK(gate.angle() == aboutDegrees(45));
    gate.watch(kSwingSeconds);
    CHECK(gate.angle() == aboutDegrees(90));
    gate.checkLetsThePlayerThrough();

    // It stays open until the server says otherwise.
    const auto angles = gate.watch(60);
    CHECK(std::ranges::all_of(angles, [](float a) { return a == aboutDegrees(90); }));

    gate.changeTo(go_state::READY);
    gate.watch(kSwingSeconds / 2);
    CHECK(gate.angle() == aboutDegrees(45));
    gate.watch(kSwingSeconds);
    CHECK(gate.angle() == aboutDegrees(0));
    gate.checkStopsThePlayer();
}

TEST_CASE("a door that shuts itself swings shut once and stays shut", "[replay][door]") {
    GateInWorld gate;
    gate.appear(go_state::READY);
    gate.learnType(go_type::DOOR);
    gate.changeTo(go_state::ACTIVE);
    gate.watch(10);
    REQUIRE(gate.angle() == aboutDegrees(90));

    // GameObject::Update (GO_JUST_DEACTIVATED) sends the state one tick before
    // the animation; with a door that a script shuts it can be the other way round.
    SECTION("told its state first") {
        gate.changeTo(go_state::READY);
        gate.receive(Opcode::SMSG_GAMEOBJECT_DESPAWN_ANIM);
    }
    SECTION("told its state last") {
        gate.receive(Opcode::SMSG_GAMEOBJECT_DESPAWN_ANIM);
        gate.changeTo(go_state::READY);
    }
    SECTION("told its state between frames") {
        gate.changeTo(go_state::READY);
        gate.watch(kSwingSeconds / 2);
        gate.receive(Opcode::SMSG_GAMEOBJECT_DESPAWN_ANIM);
    }
    SECTION("and told again that it is shut while it swings") {
        gate.changeTo(go_state::READY);
        gate.watch(kSwingSeconds / 2);
        gate.changeTo(go_state::READY);
        gate.receive(Opcode::SMSG_GAMEOBJECT_RESET_STATE);
        CHECK(gate.watch(0.02f).front() == aboutDegrees(45));
    }
    const auto angles = gate.watch(30);
    const auto opensAgain = [](float a, float b) { return b > a + 0.01f; };
    CHECK(std::ranges::adjacent_find(angles, opensAgain) == angles.end());
    CHECK(angles.back() == aboutDegrees(0));
    gate.checkStopsThePlayer();
}

TEST_CASE("a door that swings behind the player's back is drawn where it is", "[replay][door]") {
    GateInWorld gate;
    gate.appear(go_state::READY);
    gate.learnType(go_type::DOOR);
    gate.watch(1);

    gate.lookAway();
    gate.changeTo(go_state::ACTIVE);
    SECTION("when they turn back after it") {
        gate.watch(5);
        CHECK(gate.angle() == aboutDegrees(0));  // nobody sees it, so it is not posed
        gate.lookBack();
        CHECK(gate.watch(0.02f).front() == aboutDegrees(90));
    }
    SECTION("when they turn back during it") {
        gate.watch(kSwingSeconds / 2);
        CHECK(gate.angle() == aboutDegrees(0));
        gate.lookBack();
        CHECK(gate.watch(0.02f).front() == aboutDegrees(45));
    }
}

TEST_CASE("a door is found as it stands, without a swing", "[replay][door]") {
    GateInWorld gate;
    SECTION("open") {
        gate.appear(go_state::ACTIVE);
        CHECK(gate.watch(0.02f).front() == aboutDegrees(90));
        gate.learnType(go_type::DOOR);  // the answer comes after the door
        gate.watch(3);
        CHECK(gate.angle() == aboutDegrees(90));
        gate.checkLetsThePlayerThrough();

        SECTION("and shut on coming back") {
            gate.goOutOfView();
            gate.appear(go_state::READY);
            CHECK(gate.watch(0.02f).front() == aboutDegrees(0));
            gate.checkStopsThePlayer();
        }
    }
    SECTION("shut") {
        gate.appear(go_state::READY);
        CHECK(gate.watch(0.02f).front() == aboutDegrees(0));
        gate.learnType(go_type::DOOR);
        gate.checkStopsThePlayer();

        SECTION("and open on coming back") {
            gate.goOutOfView();
            gate.appear(go_state::ACTIVE);
            CHECK(gate.watch(0.02f).front() == aboutDegrees(90));
            gate.checkLetsThePlayerThrough();
        }
    }
}

TEST_CASE("a door the renderer dropped is built again as it stands", "[replay][door]") {
    const uint8_t before = GENERATE(go_state::ACTIVE, go_state::READY);
    const uint8_t after = GENERATE(go_state::ACTIVE, go_state::READY);
    CAPTURE(int{before}, int{after});
    GateInWorld gate;
    gate.appear(before);
    gate.learnType(go_type::DOOR);
    gate.watch(2);
    gate.loseInstances();
    gate.appear(after);
    CHECK(gate.watch(0.02f).front() == aboutDegrees(after == go_state::ACTIVE ? 90 : 0));
    if (after == go_state::ACTIVE) gate.checkLetsThePlayerThrough();
    else gate.checkStopsThePlayer();
}

TEST_CASE("a door blown open lets the player through", "[replay][door]") {
    const bool hasPose = GENERATE(true, false);
    CAPTURE(hasPose);
    GateInWorld gate(hasPose ? fakeGate() : gateWith({kStand, kOpen, kClose}));
    gate.appear(go_state::READY);
    gate.learnType(go_type::DOOR);
    gate.watch(1);
    gate.changeTo(go_state::ACTIVE_ALTERNATIVE);
    gate.watch(5);
    CHECK(gate.angle() == aboutDegrees(hasPose ? -90 : 90));
    gate.checkLetsThePlayerThrough();
}

TEST_CASE("a door that shuts on the player lets them walk out", "[replay][door]") {
    GateInWorld gate;
    gate.appear(go_state::ACTIVE);
    gate.learnType(go_type::DOOR);
    gate.watch(1);
    gate.changeTo(go_state::READY);
    gate.watch(2);
    for (const float y : {-0.1f, 0.0f, 0.1f}) {
        CAPTURE(y);
        CHECK(gate.walk({3, y, 0}, {0, 1}, 4).y > 3.0f);
        CHECK(gate.walk({3, y, 0}, {0, -1}, 4).y < -3.0f);
    }
    // And not back in.
    gate.checkStopsThePlayer();
}

TEST_CASE("nobody jumps through a shut door", "[replay][door]") {
    // A troll cage, a pillar in the Ring of Valor and a gate: a jump rises 1.64.
    const float height = GENERATE(1.89f, 2.37f, kHeight);
    CAPTURE(height);
    M2ModelGPU model = fakeGate();
    model.boundMax.z = height;
    model.collision = box(model.boundMin, model.boundMax);
    GateInWorld gate(std::move(model));
    gate.appear(go_state::READY);
    gate.learnType(go_type::DOOR);
    CHECK(gate.jumpAtIt() == Catch::Approx(-kStopsAt).margin(0.02));
}

TEST_CASE("what is low enough is jumped over, shut or not", "[replay][door]") {
    M2ModelGPU model = fakeGate();
    model.boundMax.z = 0.9f;
    model.collision = box(model.boundMin, model.boundMax);
    GateInWorld gate(std::move(model));
    gate.appear(go_state::READY);
    gate.learnType(go_type::DOOR);
    CHECK(gate.jumpAtIt() > kStopsAt);
}

TEST_CASE("a shut door of a single sheet stops the player from both sides", "[replay][door]") {
    M2ModelGPU model = fakeGate();
    CHECK_FALSE(model.collision.isSheet);
    model.collision = {};
    model.collision.vertices = {{-kHalfWidth, 0, 0}, {kHalfWidth, 0, 0},
                                {kHalfWidth, 0, kHeight}, {-kHalfWidth, 0, kHeight}};
    model.collision.indices = {0, 1, 2, 0, 2, 3};
    model.collision.build();
    CHECK(model.collision.isSheet);
    GateInWorld gate(std::move(model));
    gate.appear(go_state::READY);
    gate.learnType(go_type::DOOR);
    CHECK(gate.fromTheFront() == Catch::Approx(-kBody).margin(0.02));
    CHECK(gate.fromBehind() == Catch::Approx(kBody).margin(0.02));
}

TEST_CASE("a trap that stays in view springs every time", "[replay][door]") {
    GateInWorld trap;
    trap.appear(go_state::READY);
    trap.learnType(go_type::TRAP);
    for (int i = 0; i < 3; ++i) {
        CAPTURE(i);
        trap.receive(Opcode::SMSG_GAMEOBJECT_DESPAWN_ANIM);
        const auto angles = trap.watch(2 * kSwingSeconds);
        CHECK(angles.front() < 10.0f);
        CHECK(angles.back() == aboutDegrees(90));
    }
}

TEST_CASE("walking at a shut door aslant leads along it", "[replay][door]") {
    GateInWorld gate;
    gate.appear(go_state::READY);
    gate.learnType(go_type::DOOR);
    const glm::vec3 end = gate.walk({-4, -3, 0}, {1, 1}, 8);
    CHECK(end.y == Catch::Approx(-kStopsAt).margin(0.02));
    CHECK(end.x == Catch::Approx(-4 + 8 / std::sqrt(2.0f)).margin(0.1));
}

TEST_CASE("a door without an animation into its pose still takes it", "[replay][door]") {
    // Ulduar's third sigil door has only the poses, the open one first; the Blood
    // Furnace's cells swing shut, but not open.
    const bool swingsShut = GENERATE(false, true);
    const bool typeFirst = GENERATE(true, false);
    CAPTURE(swingsShut, typeFirst);
    GateInWorld gate(swingsShut ? gateWith({kStand, kClosed, kClose, kOpened})
                                : gateWith({kOpened, kStand, kClosed}));
    if (typeFirst) gate.learnType(go_type::DOOR);
    gate.appear(go_state::READY);
    if (!typeFirst) gate.learnType(go_type::DOOR);
    CHECK(gate.watch(0.02f).front() == aboutDegrees(0));
    gate.checkStopsThePlayer();

    gate.changeTo(go_state::ACTIVE);
    auto angles = gate.watch(5);
    CHECK(std::ranges::all_of(angles, [](float a) { return a == aboutDegrees(90); }));
    gate.checkLetsThePlayerThrough();

    gate.changeTo(go_state::READY);
    gate.watch(kSwingSeconds);
    angles = gate.watch(5);
    CHECK(std::ranges::all_of(angles, [](float a) { return a == aboutDegrees(0); }));
    gate.checkStopsThePlayer();
}

TEST_CASE("a door whose one animation is the opening opens by it", "[replay][door]") {
    const uint8_t open = GENERATE(go_state::ACTIVE, go_state::ACTIVE_ALTERNATIVE);
    CAPTURE(int{open});
    GateInWorld gate(gateWith({{anim::STAND, 0, 90}}));
    gate.appear(go_state::READY);
    gate.learnType(go_type::DOOR);
    gate.watch(5);
    CHECK(gate.angle() == aboutDegrees(0));
    gate.checkStopsThePlayer();

    gate.changeTo(open);
    gate.watch(5);
    CHECK(gate.angle() == aboutDegrees(90));
    gate.checkLetsThePlayerThrough();

    gate.changeTo(go_state::READY);
    gate.watch(5);
    CHECK(gate.angle() == aboutDegrees(0));
    gate.checkStopsThePlayer();
}

TEST_CASE("a shut book neither swings nor shuts anyone out", "[replay][door]") {
    // It has CLOSE, but a type that holds no pose.
    constexpr uint32_t kText = 9;
    const bool typeFirst = GENERATE(true, false);
    CAPTURE(typeFirst);
    GateInWorld book;
    if (typeFirst) book.learnType(kText);
    book.appear(go_state::READY);
    if (!typeFirst) book.learnType(kText);
    const auto angles = book.watch(5);
    CHECK(std::ranges::all_of(angles, [](float a) { return a == aboutDegrees(0); }));
    CHECK(book.fromTheFront() > 1.0f);
    CHECK(book.fromBehind() < -1.0f);
}

TEST_CASE("a brazier burns and a lift's pulley turns in any state", "[replay][door]") {
    // Their pose is not the server's to set, unlike a door's. (Lifts and their
    // doors also have UPDATEFLAG_TRANSPORT, which is left out here.)
    const uint32_t type = GENERATE(8u, 11u);  // SPELL_FOCUS, TRANSPORT
    const uint8_t state = GENERATE(go_state::ACTIVE, go_state::READY);
    const bool typeFirst = GENERATE(true, false);
    CAPTURE(type, int{state}, typeFirst);
    GateInWorld object(gateWith({{anim::STAND, -40, 40}}));
    if (typeFirst) object.learnType(type);
    object.appear(state);
    if (!typeFirst) object.learnType(type);
    const auto angles = object.watch(5);
    const auto [least, most] = std::ranges::minmax(angles);
    CHECK(least < -30.0f);
    CHECK(most > 30.0f);
    CHECK(object.fromTheFront() > 1.0f);
    CHECK(object.fromBehind() < -1.0f);
}

TEST_CASE("what moves is solid and drawn where it is now", "[door]") {
    // Lifts and trams are moved every frame by one of these two.
    using Move = std::function<void(M2Renderer&, uint32_t, const glm::vec3&)>;
    const auto [how, move] = GENERATE(table<std::string, Move>(
        {{"by position",
          [](M2Renderer& m2, uint32_t id, const glm::vec3& to) { m2.setInstancePosition(id, to); }},
         {"by matrix", [](M2Renderer& m2, uint32_t id, const glm::vec3& to) {
              m2.setInstanceTransform(id, glm::translate(glm::mat4(1.0f), to));
          }}}));
    CAPTURE(how);
    M2Renderer m2;
    const glm::vec3 start(1544, 240, -41);
    const glm::vec3 step(1.5f, -0.7f, 0.8f);
    constexpr int kSteps = 120;
    // Others all along the way, which stop nobody. With nothing filed nearby the
    // renderer searches all it has, and a wrong place in its grid goes unseen.
    const auto addNeighbours = [&] {
        for (int i = 0; i <= kSteps; ++i) {
            const glm::vec3 above = start + step * static_cast<float>(i) + glm::vec3(0, 0, 2);
            m2.setSkipCollision(m2.createInstance(kModel, above), true);
        }
    };

    SECTION("the deck of a lift") {
        M2ModelGPU lift;
        lift.boundMin = {-5, -5, -1};
        lift.boundMax = {5, 5, 0};
        lift.boundRadius = 7.1f;
        lift.collision = box(lift.boundMin, lift.boundMax);
        WorldTestAccess::addModel(m2, kModel, lift);
        const uint32_t id = m2.createInstance(kModel, start);
        REQUIRE(id != 0);
        addNeighbours();
        WorldTestAccess::makeCullRecords(m2);
        for (int i = 1; i <= kSteps; ++i) {
            CAPTURE(i);
            const glm::vec3 at = start + step * static_cast<float>(i);
            move(m2, id, at);
            const auto floor = m2.getFloorHeight(at.x + 4, at.y - 4, at.z + 0.5f);
            REQUIRE(floor.has_value());
            REQUIRE(*floor == Catch::Approx(at.z).margin(0.01));
            REQUIRE(WorldTestAccess::cullRecordsAreCurrent(m2));
        }
        CHECK_FALSE(m2.getFloorHeight(start.x, start.y, start.z + 0.5f).has_value());
    }
    SECTION("a shut gate, to its very ends") {
        WorldTestAccess::addModel(m2, kModel, fakeGate());
        const uint32_t id = m2.createInstance(kModel, start);
        REQUIRE(id != 0);
        addNeighbours();
        m2.setSolidCollision(id, true);
        WorldTestAccess::makeCullRecords(m2);
        const glm::vec3 at = start + step * static_cast<float>(kSteps);
        move(m2, id, at);
        CHECK(WorldTestAccess::cullRecordsAreCurrent(m2));
        for (const float x : {-7.9f, 0.0f, 7.9f}) {
            CAPTURE(x);
            glm::vec3 stopped;
            CHECK(m2.checkCollision(at + glm::vec3(x, -0.8f, 0), at + glm::vec3(x, -0.5f, 0),
                                    stopped, kBody));
            CHECK(stopped.y - at.y == Catch::Approx(-kStopsAt).margin(0.02));
            const glm::vec3 there = start + glm::vec3(x, 0, 0);
            CHECK_FALSE(m2.checkCollision(there - glm::vec3(0, 0.8f, 0),
                                          there - glm::vec3(0, 0.5f, 0), stopped, kBody));
        }
    }
}
