#include "fake_named.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace wowee::test {

namespace {

using glm::vec2;
using glm::vec3;

const std::string kFolder = "World\\Fake\\";
const std::string kLampGlass = "Dungeons\\Textures\\Doodads\\StormwindLampGlass.blp";

void addNamedTextures(DataFolder& data) {
    const auto add = [&](const std::string& name, TextureFormat format, auto colour) {
        data.add(name, textureFile(paint(64, 64, colour), format));
    };
    const auto glow = [](vec3 colour) {
        return [=](int x, int y) {
            const float light = std::max(1.0f - glm::length(vec2(float(x) - 31.5f, float(y) - 31.5f)) / 32.0f, 0.0f);
            return shade(colour, light, light);
        };
    };
    add(kFolder + "GlowWarm.blp", TextureFormat::Dxt5, glow({255, 200, 110}));
    add(kFolder + "GlowBlue.blp", TextureFormat::Dxt5, glow({120, 170, 255}));
    add(kFolder + "GlowRed.blp", TextureFormat::Dxt5, glow({255, 80, 60}));
    // What burns is painted on black, which the client takes away.
    add(kFolder + "FlameLickSmall.blp", TextureFormat::Dxt1, [](int x, int y) {
        const float up = 1.0f - float(y) / 63.0f, out = std::abs(float(x) - 31.5f) / 32.0f;
        const bool flame = out < 0.75f * (1.0f - up) * (0.7f + 0.3f * speckle(x / 6, y / 10, 8));
        return flame ? shade(glm::mix(vec3(255, 235, 120), vec3(230, 70, 20), up), 1) : shade({0, 0, 0}, 1);
    });
    add(kFolder + "LavaLump.blp", TextureFormat::Dxt1, [](int x, int y) {
        const bool coal = glm::length(vec2(float(x % 16) - 7.5f, float(y % 16) - 7.5f)) < 7.0f;
        return coal ? shade({255, 120, 40}, 0.5f + 0.5f * speckle(x / 4, y / 4, 9)) : shade({0, 0, 0}, 1);
    });
    add("Particles\\Gradient64b.blp", TextureFormat::Dxt5, [](int, int y) {
        const float light = 1.0f - float(y) / 63.0f;
        return shade({230, 235, 255}, light, light);
    });
    add(kLampGlass, TextureFormat::Dxt1, [](int x, int y) {
        const bool frame = x % 32 < 4 || y % 32 < 4;
        return frame ? shade({60, 60, 70}, 1) : shade({250, 230, 170}, 1);
    });
}

/// Bone 1 of these turns to whoever looks at it.
Model::Bone facing(float height) {
    return {.parent = 0, .pivot = {0, 0, height}, .flags = Model::Billboard};
}

/// A cage of glass on a post, with a card of light over it if there is one.
/// Low, because light hardly shows against the sky.
Model lamp(const std::string& glass, const std::string& light) {
    Model m;
    m.textures = {{kFolder + "Wood.blp"}, {glass}};
    m.surfaces = {{.texture = 0}, {.texture = 1, .flags = Model::Unlit}};
    m.bones = {{}, facing(1.5f)};
    m.mesh.part(0).box({-0.1f, -0.1f, 0}, {0.1f, 0.1f, 1.2f});
    m.mesh.part(1).box({-0.25f, -0.25f, 1.2f}, {0.25f, 0.25f, 1.8f}, 0.5f);
    if (light.empty()) return m;
    m.textures.push_back({light});
    m.surfaces.push_back({.texture = 2, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided});
    m.mesh.part(2).bone(1).quad({0, -1, 0.5f}, {0, 1, 0.5f}, {0, 1, 2.5f}, {0, -1, 2.5f});
    return m;
}

Model::Particles flames(float height) {
    return {.at = {0, 0, height}, .texture = 2, .blend = 4, .speed = 1.2f, .lifetime = 0.7f, .perSecond = 30,
            .area = {0.4f, 0.4f}, .colours = {{255, 220, 120}, {255, 130, 40}, {130, 20, 0}},
            .sizes = {0.35f, 0.3f, 0.1f}};
}

/// Stone with crossed cards of `burning` on it, which claim to be solid.
Model hearth(float height, const std::string& burning, bool light) {
    Model m;
    m.textures = {{kFolder + "Rock.blp"}, {kFolder + burning}, {kFolder + "GlowWarm.blp"}};
    m.surfaces = {{.texture = 0}, {.texture = 1, .flags = Model::Unlit | Model::TwoSided}};
    m.bones = {{}, facing(height + 0.8f)};
    m.mesh.part(0).cone({0, 0, 0}, height, 0.9f, 1.1f);
    m.mesh.part(1);
    m.mesh.quad({0, -0.9f, height}, {0, 0.9f, height}, {0, 0.9f, height + 1.8f}, {0, -0.9f, height + 1.8f});
    m.mesh.quad({-0.9f, 0, height}, {0.9f, 0, height}, {0.9f, 0, height + 1.8f}, {-0.9f, 0, height + 1.8f});
    if (light) {
        m.surfaces.push_back({.texture = 2, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided});
        m.mesh.part(2).bone(1).quad({0, -1.2f, height - 0.4f}, {0, 1.2f, height - 0.4f},
                                    {0, 1.2f, height + 2}, {0, -1.2f, height + 2});
        m.particles = {flames(height + 0.1f)};
    }
    return m;
}

/// Cloth in strips, so that it can bend, from `top` down.
Model cloth(float top, float bottom) {
    Model m;
    m.textures = {{kFolder + "Wood.blp"}, {kFolder + "Banner.blp"}};
    m.surfaces = {{.texture = 0}, {.texture = 1, .flags = Model::TwoSided}};
    m.mesh.part(1);
    constexpr int kStrips = 8;
    for (int i = 0; i < kStrips; ++i) {
        const float low = glm::mix(top, bottom, float(i + 1) / kStrips), high = glm::mix(top, bottom, float(i) / kStrips);
        m.mesh.quad({0, 0, low}, {0, 2, low}, {0, 2, high}, {0, 0, high}, {1, 1.0f / kStrips});
    }
    return m;
}

/// One that swings on a chain from an arm of its post.
Model hangingLamp() {
    Model m;
    m.textures = {{kFolder + "Wood.blp"}, {kFolder + "Window.blp"}, {kFolder + "GlowWarm.blp"}};
    m.surfaces = {{.texture = 0}, {.texture = 1, .flags = Model::Unlit},
                  {.texture = 2, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided}};
    m.sequences = {{0, 2000}};
    m.bones = {{}, {.parent = 0, .pivot = {0, 1, 3}, .turn = swing(2000, kForward, {-20, 20, -20})},
               {.parent = 1, .pivot = {0, 1, 1.8f}, .turn = swing(2000, kForward, {-15, 15, -15})}};
    m.mesh.part(0).box({-0.1f, -0.1f, 0}, {0.1f, 0.1f, 3.1f}).box({-0.05f, 0, 3}, {0.05f, 1.1f, 3.1f});
    m.mesh.bone(1).box({-0.03f, 0.97f, 1.8f}, {0.03f, 1.03f, 3});
    m.mesh.part(1).bone(2).box({-0.2f, 0.8f, 1.3f}, {0.2f, 1.2f, 1.8f}, 0.5f);
    m.mesh.part(2).quad({0, 0.2f, 0.75f}, {0, 1.8f, 0.75f}, {0, 1.8f, 2.35f}, {0, 0.2f, 2.35f});
    return m;
}

void addLights(DataFolder& data, const auto& stand) {
    // The colour of a light is in the names too: elves' lamps are blue.
    addModel(data, kFolder + "FakeElfLamp.m2", lamp(kFolder + "Window.blp", kFolder + "GlowBlue.blp"));
    addModel(data, kFolder + "FakeRedLantern.m2", lamp(kFolder + "Window.blp", kFolder + "GlowRed.blp"));
    addModel(data, kFolder + "FakeStreetLamp.m2", lamp(kLampGlass, ""));
    Model torch = lamp(kFolder + "Wood.blp", kFolder + "GlowWarm.blp");
    torch.particles = {flames(1.8f)};
    addModel(data, kFolder + "FakeTorch.m2", torch);
    addModel(data, kFolder + "FakeHangingLantern.m2", hangingLamp());
    addModel(data, kFolder + "FakeBrazier.m2", hearth(1.2f, "FlameLickSmall.blp", true));
    addModel(data, kFolder + "FakeBonfire.m2", hearth(0.3f, "FlameLickSmall.blp", true));
    addModel(data, kFolder + "FakeForge.m2", hearth(0.8f, "LavaLump.blp", false));
    // The wind takes one by its lower edge, the other by its upper one.
    Model banner = cloth(3.4f, 0.4f);
    banner.mesh.part(0).box({-0.05f, -0.2f, 3.4f}, {0.05f, 2.2f, 3.5f}, 1);
    addModel(data, kFolder + "FakeBanner.m2", banner);
    Model flag = cloth(3.8f, 2.2f);
    flag.mesh.part(0).box({-0.05f, -0.1f, 0}, {0.05f, 0, 4}, 1);
    addModel(data, kFolder + "FakeFlag.m2", flag);
    stand(190, {"FakeElfLamp.m2", "FakeRedLantern.m2", "FakeStreetLamp.m2", "FakeTorch.m2", "FakeHangingLantern.m2",
                "FakeBrazier.m2", "FakeBonfire.m2", "FakeForge.m2", "FakeBanner.m2", "FakeFlag.m2"});
}

void addEffects(DataFolder& data, const auto& stand) {
    Model stone;
    stone.textures = {{kFolder + "Rock.blp"}, {kFolder + "Glow.blp"}, {kFolder + "Spot.blp"}};
    stone.surfaces = {{.texture = 0}};
    stone.mesh.part(0).cone({0, 0, 0}, 0.4f, 0.7f, 0.5f);
    stone.sequences = {{0, 2000}};

    // Only its smoke is drawn.
    addModel(data, kFolder + "FakeChimneySmoke.m2", stone);

    Model portal;  // turned round and round by the client
    portal.textures = {{kFolder + "Quarters.blp"}};
    portal.surfaces = {{.blend = Model::Alpha, .flags = Model::Unlit | Model::TwoSided}};
    portal.mesh.part(0).quad({0, -1.5f, 0.3f}, {0, 1.5f, 0.3f}, {0, 1.5f, 3.3f}, {0, -1.5f, 3.3f});
    addModel(data, kFolder + "FakeInstancePortal.m2", portal);

    // Nothing but an effect, for the folder it is in: brighter, and its trail
    // needs a bone that moves.
    Model aura = stone;
    aura.bones = {{}, {.parent = 0, .pivot = {0, 0, 1.5f}, .move = {{{0, vec3(0, 1.2f, 0)}, {500, vec3(0, 0, 1)},
                   {1000, vec3(0, -1.2f, 0)}, {1500, vec3(0, 0, -1)}, {2000, vec3(0, 1.2f, 0)}}}}};
    aura.surfaces.push_back({.texture = 2, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided});
    aura.particles = {{.at = {0, 0, 1.5f}, .texture = 1, .blend = 4, .shape = Model::Particles::Sphere, .speed = 0.4f,
                       .vertical = 3, .horizontal = 3, .gravity = 0.1f, .lifetime = 1.2f, .perSecond = 40,
                       .area = {0.4f, 0.8f}, .colours = {{200, 120, 255}, {150, 60, 255}, {60, 0, 160}},
                       .sizes = {0.2f, 0.35f, 0.1f}}};
    aura.ribbons = {{.at = {0, 0, 1.5f}, .bone = 1, .texture = 2, .surface = 1, .colour = {0.8f, 0.5f, 1},
                     .above = 0.2f, .below = 0.2f, .edgesPerSecond = 30, .lifetime = 1}};
    addModel(data, kFolder + "ParticleEmitters\\FakeAura.m2", aura);

    Model ray;  // soft where its side is seen edge on
    ray.textures = {{"Particles\\Gradient64b.blp"}};
    ray.surfaces = {{.blend = Model::Add, .flags = Model::Unlit | Model::TwoSided}};
    ray.mesh.part(0).cone({0, 0, 0}, 4, 1.3f, 0.3f);
    addModel(data, kFolder + "FakeLightRay.m2", ray);

    // Without a speed of their own both drift: flies any way, steam down.
    Model flies = stone;
    flies.particles = {{.at = {0, 0, 1.8f}, .texture = 1, .blend = 4, .speed = 0, .lifetime = 3, .perSecond = 8,
                        .area = {0.6f, 0.6f}, .colours = {{220, 255, 120}, {200, 255, 100}, {120, 200, 40}},
                        .sizes = {0.15f, 0.15f, 0.1f}}};
    addModel(data, kFolder + "FakeFireflies.m2", flies);
    Model steam = flies;
    steam.particles[0] = {.at = {0, 0, 3}, .texture = 1, .blend = 2, .speed = 0, .lifetime = 1.5f, .perSecond = 30,
                          .area = {0.3f, 0.3f}, .alphas = {0.6f, 0.4f, 0}, .sizes = {0.4f, 0.7f, 1}};
    addModel(data, kFolder + "FakeSteam.m2", steam);

    // A searchlight, which swings back the way it came, beside a propeller,
    // which goes on turning.
    Model airship;
    airship.sequences = {{0, 2000}};
    airship.textures = {{kFolder + "Wood.blp"}, {"Particles\\Gradient64b.blp"}};
    airship.surfaces = {{.texture = 0}, {.texture = 1, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided}};
    airship.bones = {{}, {.parent = 0, .pivot = {0.4f, 1, 3}, .turn = {{{0, around(kForward, 0)}, {2000, around(kForward, 170)}}}},
                     {.parent = 0, .pivot = {0, -1, 3.2f}, .turn = {{{0, around(kForward, -35)}, {2000, around(kForward, 35)}}}}};
    airship.mesh.part(0).box({-0.3f, -1.5f, 3}, {0.3f, 1.5f, 3.6f});
    airship.mesh.bone(1).box({0.35f, 0.9f, 2}, {0.45f, 1.1f, 4});
    airship.mesh.part(1).bone(2).cone({0, -1, 0.2f}, 3, 0.8f, 0.1f);
    addModel(data, kFolder + "FakeZepAnimation.m2", airship);

    Model lava;  // flows without saying so
    lava.textures = {{kFolder + "Rock.blp"}, {kFolder + "Lava.blp"}};
    lava.surfaces = {{.texture = 0}, {.texture = 1, .flags = Model::Unlit}};
    lava.mesh.part(0).box({-1.4f, -1.4f, 0}, {1.4f, 1.4f, 0.4f});
    lava.mesh.part(1).quad({-1.2f, 1.2f, 0.45f}, {-1.2f, -1.2f, 0.45f}, {1.2f, -1.2f, 0.45f}, {1.2f, 1.2f, 0.45f});
    addModel(data, kFolder + "FakeLavaPool.m2", lava);
    stand(206, {"FakeChimneySmoke.m2", "FakeInstancePortal.m2", "ParticleEmitters\\FakeAura.m2", "FakeLightRay.m2",
                "FakeFireflies.m2", "FakeSteam.m2", "FakeZepAnimation.m2", "FakeLavaPool.m2"});
}

/// A boat that floats, reeds with flies over them, and a bird that flaps its
/// wings and now and then glides instead.
void addPondLife(DataFolder& data) {
    Model boat;
    boat.textures = {{kFolder + "Wood.blp"}};
    boat.surfaces = {{.flags = Model::TwoSided}};
    boat.mesh.part(0).box({-3, -0.8f, -0.3f}, {3, 0.8f, 0.1f}).box({-3, -0.9f, -0.2f}, {3, -0.75f, 0.7f});
    boat.mesh.box({-3, 0.75f, -0.2f}, {3, 0.9f, 0.7f}).box({-0.2f, -0.8f, 0.4f}, {0.2f, 0.8f, 0.5f});
    addModel(data, kFolder + "FakeBoat.m2", boat);

    Model reed;
    reed.textures = {{kFolder + "Blades.blp"}, {kFolder + "Glow.blp"}};
    reed.surfaces = {{.blend = Model::AlphaKey, .flags = Model::TwoSided}};
    reed.mesh.part(0).quad({-1, 0, 0}, {1, 0, 0}, {1, 0, 4}, {-1, 0, 4}).quad({0, -1, 0}, {0, 1, 0}, {0, 1, 4}, {0, -1, 4});
    reed.particles = {{.at = {0, 0, 4}, .texture = 1, .blend = 2, .speed = 0.3f, .gravity = -0.1f, .lifetime = 1.5f,
                       .perSecond = 4, .area = {0.5f, 0.5f}, .sizes = {0.1f, 0.1f, 0.05f}}};
    addModel(data, kFolder + "FakeCattail.m2", reed);

    Model raven;
    raven.textures = {{kFolder + "Rock.blp"}};
    raven.surfaces = {{.flags = Model::TwoSided}};
    raven.sequences = {{0, 700}, {0, 2500}};
    Track<glm::quat> left, right;
    left.sequences = {swing(700, kForward, {40, -35, 40}), swing(2500, kForward, {15, 5, 15})};
    right.sequences = {swing(700, kForward, {-40, 35, -40}), swing(2500, kForward, {-15, -5, -15})};
    raven.bones = {{}, {.parent = 0, .pivot = {0, 0.2f, 0}, .turn = left}, {.parent = 0, .pivot = {0, -0.2f, 0}, .turn = right}};
    raven.mesh.part(0).box({-0.9f, -0.2f, -0.2f}, {0.9f, 0.2f, 0.2f});
    raven.mesh.bone(1).box({-0.4f, 0.2f, -0.05f}, {0.4f, 2.2f, 0.05f});
    raven.mesh.bone(2).box({-0.4f, -2.2f, -0.05f}, {0.4f, -0.2f, 0.05f});
    addModel(data, kFolder + "FakeRaven.m2", raven);
}

/// Somebody with a candle on their head, which flickers. Each part is blended
/// in another way.
void addKobold(DataFolder& data) {
    Model m;
    m.textures = {{kFolder + "Rock.blp"}, {kFolder + "Lattice.blp"}, {kFolder + "Glass.blp"},
                  {kFolder + "FlameLickSmall.blp"}, {kFolder + "Quarters.blp"}};
    m.surfaces = {{.texture = 0},
                  {.texture = 1, .blend = Model::AlphaKey, .flags = Model::TwoSided},
                  {.texture = 2, .blend = Model::Alpha, .flags = Model::TwoSided},
                  {.texture = 3, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided},
                  {.texture = 4, .blend = Model::Mod, .flags = Model::Unlit | Model::TwoSided}};
    m.mesh.part(0).box({-0.3f, -0.4f, 0}, {0.3f, 0.4f, 1.1f}).box({-0.25f, -0.25f, 1.1f}, {0.25f, 0.25f, 1.6f});
    m.mesh.part(1).box({-0.35f, -0.45f, 0.1f}, {0.35f, 0.45f, 0.6f});
    m.mesh.part(2).box({-0.2f, -0.2f, 1.6f}, {0.2f, 0.2f, 1.9f}, 0.4f);
    m.mesh.part(3).quad({0, -0.35f, 1.8f}, {0, 0.35f, 1.8f}, {0, 0.35f, 2.8f}, {0, -0.35f, 2.8f});
    m.mesh.quad({-0.35f, 0, 1.8f}, {0.35f, 0, 1.8f}, {0.35f, 0, 2.8f}, {-0.35f, 0, 2.8f});
    m.mesh.part(4).quad({0.36f, -0.3f, 0.65f}, {0.36f, 0.3f, 0.65f}, {0.36f, 0.3f, 1.05f}, {0.36f, -0.3f, 1.05f});
    addModel(data, "Creature\\FakeKobold\\FakeKoboldCandle.m2", m);
}

} // namespace

void addNamed(DataFolder& data, std::vector<Placed>& placed, const std::function<float(float x, float y)>& height) {
    addNamedTextures(data);
    const auto stand = [&](float x, std::initializer_list<const char*> names) {
        float y = 402;
        for (const char* name : names) {
            placed.push_back({kFolder + name, {x, y, height(x, y)}});
            y += 4.2f;
        }
    };
    addLights(data, stand);
    addEffects(data, stand);
    addPondLife(data);
    addKobold(data);
    placed.push_back({kFolder + "FakeBoat.m2", {331, 215, 18}, 70});
    for (const vec2 at : {vec2(324, 202), vec2(326, 204.5f), vec2(323, 205)}) {
        placed.push_back({kFolder + "FakeCattail.m2", {at, height(at.x, at.y)}});
    }
    placed.push_back({kFolder + "FakeRaven.m2", {328, 208, 23}, 120});
}

} // namespace wowee::test
