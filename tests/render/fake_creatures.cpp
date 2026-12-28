#include "fake_creatures.hpp"

#include <string>
#include <vector>

namespace wowee::test {

namespace {

using glm::vec3;

const std::string kFolder = "Creature\\FakeShown\\";
const std::string kChecker = "World\\Fake\\Checker.blp";

void addCreatureTextures(DataFolder& data) {
    const auto add = [&](const std::string& name, TextureFormat format, auto colour) {
        data.add(kFolder + name, textureFile(paint(64, 64, colour), format));
    };
    // Four colours, the right half of them half see-through.
    add("First.blp", TextureFormat::Dxt5, [](int x, int y) {
        const vec3 colours[] = {{230, 130, 110}, {130, 210, 130}, {130, 150, 230}, {220, 210, 130}};
        return shade(colours[x / 32 + y / 32 * 2], 1, x < 32 ? 1.0f : 0.5f);
    });
    // Warm above and cool below, every other stripe nearly see-through.
    add("Second.blp", TextureFormat::Dxt5, [](int x, int y) {
        return shade(y < 32 ? vec3(230, 150, 70) : vec3(70, 140, 220), 1, x / 8 % 2 ? 1.0f : 0.2f);
    });
    add("Wing.blp", TextureFormat::Dxt1, [](int x, int y) {
        return shade({250, 150, 60}, (x + y) % 16 < 4 ? 0.5f : 1.0f);
    });
}

/// A wall with every way a second texture joins the first: above on solid
/// surfaces, below on ones that let the checkered board behind them through.
Model joined() {
    Model m;
    m.textures = {{kChecker}, {kFolder + "First.blp"}, {kFolder + "Second.blp"}};
    m.surfaces = {{.texture = 0}};
    m.mesh.part(0).box({-0.4f, -4.5f, 0.1f}, {-0.2f, 4.5f, 3.3f}, 3.0f);
    float z = 1.8f;
    for (const auto blend : {Model::Opaque, Model::Alpha}) {
        float y = -4.3f;
        for (const auto join : {Model::JoinOpaque, Model::JoinMod, Model::JoinAdd, Model::JoinMod2x,
                                Model::JoinMod2xNA, Model::JoinAddNA}) {
            m.mesh.part(int(m.surfaces.size())).quad({0, y, z}, {0, y + 1.3f, z}, {0, y + 1.3f, z + 1.3f}, {0, y, z + 1.3f});
            m.surfaces.push_back({.texture = 1, .blend = blend, .secondTexture = 2, .join = join});
            y += 1.45f;
        }
        z -= 1.45f;
    }
    return m;
}

/// Balls that mirror their surroundings in the first texture, in the second,
/// and in a see-through one, and over them panels on which the first texture
/// slides, the second slides, and the colour changes.
Model mirrors() {
    Model m;
    m.sequences = {{0, 4000}};
    m.textures = {{kFolder + "First.blp"}, {kFolder + "Second.blp"}};
    m.scrolls = {{.move = {{{0, vec3(0)}, {4000, vec3(1, 0, 0)}}}}, {.move = {{{0, vec3(0)}, {4000, vec3(0, 1, 0)}}}}};
    m.fades = {{.colour = {{{0, vec3(1, 0.3f, 0.2f)}, {4000, vec3(0.2f, 0.4f, 1)}}}}};
    m.surfaces = {{.secondTexture = 1, .join = Model::JoinMod, .mirror = true},
                  {.secondTexture = 1, .join = Model::JoinAdd, .mirrorSecond = true},
                  {.blend = Model::Alpha, .mirror = true},
                  {.scroll = 0, .secondTexture = 1, .join = Model::JoinMod},
                  {.secondScroll = 1, .secondTexture = 1, .join = Model::JoinMod},
                  {.fade = 0}};
    for (int i = 0; i < 3; ++i) {
        const float y = 1.6f * float(i) - 1.6f;
        m.mesh.part(i).ball({0, y, 0.9f}, 0.7f);
        m.mesh.part(i + 3).quad({0, y - 0.7f, 1.8f}, {0, y + 0.7f, 1.8f}, {0, y + 0.7f, 3.2f}, {0, y - 0.7f, 3.2f});
    }
    return m;
}

/// Without a list of how textures join, as models had it before 3.x, only the
/// see-through ball mirrors.
Model oldMirrors() {
    Model m;
    m.textures = {{kFolder + "First.blp"}};
    m.surfaces = {{.mirror = true}, {.blend = Model::Alpha, .mirror = true}};
    m.mesh.part(0).ball({0, -0.8f, 0.9f}, 0.7f);
    m.mesh.part(1).ball({0, 0.8f, 0.9f}, 0.7f);
    return m;
}

/// Three posts that sway, each with a card that turns to whoever looks at it:
/// all the way, about its own y, and about its own z.
Model cards() {
    Model m;
    m.sequences = {{0, 2000}};
    m.textures = {{"World\\Fake\\Wood.blp"}, {kFolder + "First.blp"}};
    m.surfaces = {{.texture = 0}, {.texture = 1, .flags = Model::TwoSided}};
    m.bones = {{}};
    m.mesh.part(0);
    for (int i = 0; i < 3; ++i) {
        const vec3 foot(0, 2.2f * float(i) - 2.2f, 0);
        m.bones.push_back({.parent = 0, .pivot = foot, .turn = swing(2000, kForward, {15, 40, 15})});
        m.mesh.bone(uint8_t(1 + i)).box(foot + vec3(-0.08f, -0.08f, 0), foot + vec3(0.08f, 0.08f, 1.6f));
    }
    m.mesh.part(1);
    for (int i = 0; i < 3; ++i) {
        const vec3 middle(0, 2.2f * float(i) - 2.2f, 1.9f);
        constexpr uint32_t kinds[] = {Model::Billboard, Model::BillboardAcross, Model::BillboardUpright};
        m.bones.push_back({.parent = int16_t(1 + i), .pivot = middle, .flags = kinds[i]});
        m.mesh.bone(uint8_t(4 + i)).quad(middle + vec3(0, -0.7f, -0.7f), middle + vec3(0, 0.7f, -0.7f),
                                         middle + vec3(0, 0.7f, 0.7f), middle + vec3(0, -0.7f, 0.7f));
    }
    return m;
}

/// A body with wings. In the air some models have movements of their own,
/// Hover and Fly, and others an airborne kind of each one on the ground. What
/// makes the body see-through and blue is written down once for all of them.
Model flying(bool fighter) {
    struct Movement {
        uint16_t id;  ///< in AnimationData.dbc
        float lean;
        std::vector<float> wing;
    };
    const Movement stands{0, 0, {80}}, walks{4, 5, {70, 80, 70}}, runs{5, 10, {60, 80, 60}};
    const std::vector<Movement> movements =
        fighter ? std::vector<Movement>{stands, walks, runs, {229, -45, {0, 20, 0}}, {233, 0, {20, -10, 20}}, {234, 35, {30, -30, 30}}}
                : std::vector<Movement>{stands, walks, runs, {193, -15, {10, 30, 10}}, {135, 20, {40, -40, 40}}};
    Model m;
    m.sequences.clear();
    m.textures = {{kFolder + "First.blp"}, {kFolder + "Wing.blp"}};
    m.surfaces = {{.texture = 0, .blend = Model::Alpha, .fade = 0, .opacity = 0},
                  {.texture = 1, .flags = Model::TwoSided, .opacity = 1}};
    m.fades = {{.colour = vec3(0.3f, 0.5f, 1)}};
    m.opacities = {0.45f, 1.0f};
    m.fades[0].colour.once = m.opacities[0].once = true;
    m.bones = {{}, {.parent = 0, .pivot = {0, 0.3f, 1}}, {.parent = 0, .pivot = {0, -0.3f, 1}}};
    m.mesh.part(0).box({-1, -0.3f, 0.6f}, {1, 0.3f, 1.2f});
    m.mesh.part(1).box({1, -0.2f, 0.9f}, {1.4f, 0.2f, 1.3f});
    m.mesh.bone(1).quad({-0.5f, 0.3f, 1}, {0.5f, 0.3f, 1}, {0.3f, 2, 1}, {-0.3f, 2, 1});
    m.mesh.bone(2).quad({-0.3f, -2, 1}, {0.3f, -2, 1}, {0.5f, -0.3f, 1}, {-0.5f, -0.3f, 1});
    for (const Movement& move : movements) {
        constexpr uint32_t kMs = 1000;
        m.sequences.push_back({move.id, kMs});
        m.bones[0].turn.sequences.push_back(swing(kMs, kLeft, {move.lean}));
        m.bones[1].turn.sequences.push_back(swing(kMs, kForward, move.wing));
        m.bones[2].turn.sequences.push_back(swing(kMs, -kForward, move.wing));
    }
    m.attachments = {{.id = 0, .at = {0, 0, 1.2f}}};
    return m;
}

} // namespace

void addCreatures(DataFolder& data) {
    addCreatureTextures(data);
    addModel(data, kFolder + "Joined.m2", joined());
    addModel(data, kFolder + "Mirrors.m2", mirrors());
    addModel(data, kFolder + "OldMirrors.m2", oldMirrors());
    addModel(data, kFolder + "Cards.m2", cards());
    addModel(data, kFolder + "FlyingMount.m2", flying(false));
    addModel(data, kFolder + "FlyingFighter.m2", flying(true));
}

} // namespace wowee::test
