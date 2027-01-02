#include "fake_world.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>

#include <glm/gtc/constants.hpp>

#include "fake_creatures.hpp"
#include "fake_interface.hpp"
#include "fake_magic.hpp"
#include "fake_named.hpp"
#include "fake_people.hpp"
#include "world_files.hpp"

// Map 0 is nine tiles, of which the middle one, 0 to 533 yards north and west
// of the origin, has everything on it:
//
//   x north
//   |  450          lava (430, 430)       slime (430, 330)       other sky (450, 80)
//   |  330           cellar (320, 390)             pond (330, 210)
//   |  270                      village (270, 270)
//   |  200   more models (200, 420)
//   |  150   models (150, 420)              puddle (150, 250)
//   |   60   ................ beach, and the sea beyond ....... dark wood (150, 60)
//   +--------------------------------------------------------- y west to the left
//
// Map 1 is the cellar and nothing else.

namespace wowee::test {

namespace {

using glm::vec2;
using glm::vec3;

constexpr float kPi = glm::pi<float>();
const std::string kFolder = "World\\Fake\\";

// ── Textures ─────────────────────────────────────────────────

void addTextures(DataFolder& data) {
    const auto add = [&](const std::string& name, TextureFormat format, int size, auto colour) {
        data.add(name.find('\\') == std::string::npos ? kFolder + name : name,
                 textureFile(paint(size, size, colour), format));
    };
    const auto rough = [](vec3 colour, float depth) {
        return [=](int x, int y) {
            // Coarse and fine, so that some is left in the distance.
            const float light = 1.0f - depth * (0.6f * speckle(x / 8, y / 8, 2) + 0.4f * speckle(x, y));
            return shade(colour, light);
        };
    };
    using enum TextureFormat;
    // An upgraded one, and pink in the game's own file, which nobody should see.
    const auto addUpgraded = [&](const std::string& name, const char* ending, const Blob& better) {
        add(name + ".blp", Dxt1, 8, [](int, int) { return shade({255, 0, 255}, 1); });
        data.add(kFolder + name + ending, better);
    };

    // Land, in the three ways a texture can be stored.
    add("Grass.blp", Dxt1, 128, rough({110, 175, 75}, 0.35f));
    add("DirtRoad.blp", Palette, 128, rough({175, 130, 90}, 0.35f));  // nothing grows on a road
    add("Sand.blp", Dxt1, 128, rough({225, 205, 150}, 0.2f));
    add("Rock.blp", Dxt5, 128, rough({165, 165, 175}, 0.45f));

    // Buildings.
    add("Brick.blp", Dxt1, 128, [](int x, int y) {
        const bool joint = y % 16 < 2 || (x + y / 16 % 2 * 16) % 32 < 2;
        return joint ? shade({95, 90, 85}, 1) : shade({175, 85, 65}, 0.75f + 0.25f * speckle(x / 32, y / 16));
    });
    add("Roof.blp", Dxt1, 64, [](int x, int y) {
        return shade({70, 90, 170}, 0.5f + 0.5f * float((y + (x / 16 % 2) * 4) % 16) / 15.0f);
    });
    add("Wood.blp", Palette, 64, [](int x, int y) {
        return shade({165, 115, 70}, y % 16 < 1 ? 0.4f : 0.8f + 0.2f * speckle(x / 16, y));
    });
    add("Plaster.blp", Dxt1, 64, rough({220, 210, 190}, 0.15f));
    add("Lattice.blp", Dxt5, 64, [](int x, int y) {
        const bool bar = (x + y) % 16 < 5 || (x + 64 - y) % 16 < 5;
        return shade({120, 80, 45}, 1, bar ? 1 : 0);
    });
    add("Glass.blp", Dxt5, 64, [](int x, int y) {
        const bool lead = x % 32 < 3 || y % 32 < 3;
        return lead ? shade({40, 40, 45}, 1) : shade({130, 175, 220}, 1, 0.4f);
    });
    const auto pane = [](int x, int y) {
        const bool frame = x % 32 < 4 || y % 32 < 4;
        return frame ? shade({70, 45, 30}, 1) : shade({245, 205, 110}, 1);
    };
    add("Window.blp", Dxt1, 64, pane);
    // The client knows some materials of a building by their names: a lamp
    // glows, a banner swings and lava flows.
    add("StormwindLampGlass.blp", Dxt1, 64, pane);
    addUpgraded("Banner", ".dds", ddsFile(paint(64, 64, [](int x, int y) {
        return x / 16 == 1 || y / 16 == 1 ? shade({240, 200, 60}, 1) : shade({60, 70, 190}, 1);
    })));
    add("Lava.blp", Dxt1, 64, [](int x, int y) {
        return shade(glm::mix(vec3(120, 20, 0), vec3(255, 170, 40), speckle(x / 8, y / 8, 7)), 1);
    });

    // Models.
    add("Checker.blp", Dxt1, 64, [](int x, int y) {
        return (x / 8 + y / 8) % 2 ? shade({230, 230, 230}, 1) : shade({60, 60, 70}, 1);
    });
    addUpgraded("Quarters", ".png", pngFile(paint(64, 64, [](int x, int y) {  // tells which way is up
        const vec3 colours[] = {{220, 60, 50}, {60, 190, 70}, {60, 90, 220}, {230, 210, 60}};
        return shade(colours[x / 32 + y / 32 * 2], 1);
    })));
    add("Spot.blp", Dxt5, 64, [](int x, int y) {
        const float out = glm::length(vec2(x - 31.5f, y - 31.5f)) / 32.0f;
        return shade({255, 170, 60}, 1, std::clamp(1.4f - 1.4f * out, 0.0f, 1.0f));
    });
    add("Glow.blp", Dxt5, 32, [](int x, int y) {  // for adding: dark at the edge
        const float out = glm::length(vec2(x - 15.5f, y - 15.5f)) / 16.0f;
        return shade({255, 255, 255}, std::clamp(1.0f - out, 0.0f, 1.0f), std::clamp(1.0f - out, 0.0f, 1.0f));
    });
    add("Numbers.blp", Dxt5, 64, [](int x, int y) {  // four pictures in one
        const int index = x / 32 + y / 32 * 2;
        const float out = glm::length(vec2(x % 32 - 15.5f, y % 32 - 15.5f)) / 16.0f;
        const bool ring = out < 0.9f && out > 0.2f * float(index);
        const vec3 colours[] = {{255, 90, 90}, {90, 255, 90}, {90, 120, 255}, {255, 255, 120}};
        return shade(colours[index], ring ? 1 : 0, ring ? 1 : 0);
    });
    add("Bark.blp", Palette, 64, rough({115, 80, 55}, 0.5f));
    add("Leaf.blp", Dxt5, 64, [](int x, int y) {
        const bool leaf = speckle(x / 6, y / 6, 3) > 0.45f && glm::length(vec2(x - 32, y - 32)) < 31;
        return shade({70, 140, 50}, 0.6f + 0.4f * speckle(x, y), leaf ? 1 : 0);
    });
    add("Blades.blp", Dxt5, 64, [](int x, int y) {
        const float tip = 10.0f + 40.0f * speckle(x / 8, 0, 4);
        const bool blade = float(y) > tip && std::abs(x % 8 - 4) * 12 < y - int(tip);
        return shade({120, 190, 60}, 0.5f + float(y) / 128.0f, blade ? 1 : 0);
    });
    add("Falls.blp", Dxt5, 64, [](int x, int y) {
        return shade({200, 225, 255}, 1, 0.3f + 0.7f * speckle(x / 4, y / 16, 5));
    });
    add("Sky.blp", Dxt1, 128, [](int x, int y) {
        const bool star = speckle(x, y, 6) > 0.985f;
        return star ? shade({255, 255, 255}, 1)
                    : shade(glm::mix(vec3(90, 30, 130), vec3(240, 130, 60), float(y) / 127.0f), 1);
    });

    // The two coats of one beast, and its eyes.
    const auto coat = [](vec3 colour) {
        return [=](int x, int y) { return shade(colour, (x / 8 + y / 16) % 3 ? 1.0f : 0.5f); };
    };
    add("Creature\\FakeBeast\\FakeBeastRed.blp", Dxt1, 64, coat({200, 80, 60}));
    add("Creature\\FakeBeast\\FakeBeastBlue.blp", Dxt1, 64, coat({80, 110, 210}));
    add("Creature\\FakeBeast\\FakeBeastEyes.blp", Dxt1, 8, [](int, int) { return shade({255, 240, 80}, 1); });
}

// ── Models ───────────────────────────────────────────────────

/// Something four yards square to look at from in front, on a checkered board
/// that shows what a blend does with what is behind it.
Model panel(const Model::Surface& surface, const std::string& texture) {
    Model m;
    m.textures = {{kFolder + "Checker.blp"}, {kFolder + texture}};
    m.surfaces = {{.texture = 0}, surface};
    m.surfaces[1].texture = 1;
    m.mesh.part(0).box({-0.4f, -2.2f, 0.1f}, {-0.2f, 2.2f, 4.5f}, 4.4f);
    m.mesh.part(1).quad({0, -1.8f, 0.5f}, {0, 1.8f, 0.5f}, {0, 1.8f, 4.1f}, {0, -1.8f, 4.1f});
    return m;
}

/// Models with one thing to show each, in the order they stand in.
void addShownModels(DataFolder& data, std::vector<Placed>& placed) {
    const auto add = [&](const std::string& name, const Model& model) {
        addModel(data, kFolder + name, model);
    };
    // Rows run from east to west in front of somebody who looks at them from
    // the north, where the client has its sun.
    const auto row = [&](float x, float firstY, float step, std::initializer_list<const char*> names) {
        float y = firstY;
        for (const char* name : names) {
            placed.push_back({kFolder + name, {x, y, 0.0f}});
            y += step;
        }
    };

    // How a surface goes over what is behind it.
    add("BlendOpaque.m2", panel({.blend = Model::Opaque}, "Spot.blp"));
    add("BlendKey.m2", panel({.blend = Model::AlphaKey}, "Spot.blp"));
    add("BlendAlpha.m2", panel({.blend = Model::Alpha}, "Spot.blp"));
    add("BlendAdd.m2", panel({.blend = Model::Add, .flags = Model::Unlit}, "Glow.blp"));
    add("BlendAddAlpha.m2", panel({.blend = Model::AddAlpha, .flags = Model::Unlit}, "Quarters.blp"));
    add("BlendMod.m2", panel({.blend = Model::Mod, .flags = Model::Unlit}, "Quarters.blp"));
    add("BlendMod2x.m2", panel({.blend = Model::Mod2x, .flags = Model::Unlit}, "Glow.blp"));
    add("BlendBlendAdd.m2", panel({.blend = Model::BlendAdd, .flags = Model::Unlit}, "Spot.blp"));
    row(150, 402, 6, {"BlendOpaque.m2", "BlendKey.m2", "BlendAlpha.m2", "BlendAdd.m2", "BlendAddAlpha.m2",
                      "BlendMod.m2", "BlendMod2x.m2", "BlendBlendAdd.m2"});

    // A texture that goes on past its edge, one that is smeared, and one of
    // each.
    Model edges;
    edges.textures = {{kFolder + "Quarters.blp"},
                      {kFolder + "Quarters.blp", false, false},
                      {kFolder + "Quarters.blp", true, false},
                      {kFolder + "Quarters.blp", false, true}};
    for (int i = 0; i < 4; ++i) {
        edges.surfaces.push_back({.texture = i, .flags = Model::Unlit});
        const float y = 2.2f * float(i % 2) - 2.1f, z = 2.2f * float(i / 2) + 0.2f;
        edges.mesh.part(i).quad({0, y, z}, {0, y + 2, z}, {0, y + 2, z + 2}, {0, y, z + 2}, vec2(2.5f));
    }
    add("Edges.m2", edges);

    // Colour and transparency that change while one looks.
    Model fading = panel({.blend = Model::Alpha, .fade = 0, .opacity = 0}, "Quarters.blp");
    fading.fades = {{.colour = {{{0, vec3(1, 0.2f, 0.2f)}, {4000, vec3(0.2f, 0.2f, 1)}}},
                     .alpha = {{{0, 1.0f}, {4000, 0.6f}}}}};
    fading.opacities = {{{{0, 1.0f}, {4000, 0.7f}}}};
    fading.sequences = {{0, 4000}};
    add("Fading.m2", fading);

    // A texture that slides, one that turns and one that grows.
    Model sliding;
    sliding.sequences = {{0, 4000}};
    sliding.textures = {{kFolder + "Quarters.blp"}};
    sliding.scrolls = {{.move = {{{0, vec3(0)}, {4000, vec3(1, 0.5f, 0)}}}},
                       {.turn = {{{0, glm::quat(1, 0, 0, 0)}, {4000, around(kUp, 170)}}}},
                       {.scale = {{{0, vec3(1)}, {4000, vec3(3)}}}}};
    for (int i = 0; i < 3; ++i) {
        sliding.surfaces.push_back({.flags = Model::Unlit, .scroll = i});
        const float y = 1.6f * float(i) - 2.4f;
        sliding.mesh.part(i).quad({0, y, 0.5f}, {0, y + 1.5f, 0.5f}, {0, y + 1.5f, 3.5f}, {0, y, 3.5f});
    }
    add("Sliding.m2", sliding);

    // Two textures at once, a ball that mirrors its surroundings, and a glow
    // laid over a ball by being drawn later.
    Model shiny;
    shiny.textures = {{kFolder + "Checker.blp"}, {kFolder + "Quarters.blp"}, {kFolder + "Glow.blp"}};
    shiny.surfaces = {{.texture = 0, .secondTexture = 1},
                      {.texture = 1, .mirror = true},
                      {.texture = 2, .blend = Model::Add, .flags = Model::Unlit, .priority = 1}};
    shiny.mesh.part(0).ball({0, -1.6f, 1}, 0.8f);
    shiny.mesh.part(1).ball({0, 0.2f, 1}, 0.8f);
    shiny.mesh.part(2).quad({0.9f, -0.7f, 0.1f}, {0.9f, 1.1f, 0.1f}, {0.9f, 1.1f, 1.9f}, {0.9f, -0.7f, 1.9f});
    add("Shiny.m2", shiny);

    // Bones: sails on a clock of their own, a flag of three pieces, and signs
    // that turn to whoever looks at them.
    Model moving;
    moving.sequences = {{0, 2000}};
    moving.clocks = {6000};
    moving.textures = {{kFolder + "Wood.blp"}, {kFolder + "Quarters.blp"}};
    moving.surfaces = {{.texture = 0}, {.texture = 1, .flags = Model::TwoSided},
                       {.texture = 1, .flags = Model::Unlit}};
    Track<glm::quat> spin({{0, around(kForward, 0)}, {2000, around(kForward, 120)},
                           {4000, around(kForward, 240)}, {6000, around(kForward, 359)}});
    spin.clock = 0;
    const Track<glm::quat> wave({{0, around(kUp, 0)}, {1000, around(kUp, 35)}, {2000, around(kUp, 0)}});
    moving.bones = {{},
                    {.parent = 0, .pivot = {0.5f, 0, 3}, .turn = spin},
                    {.parent = 0, .pivot = {0, -2, 3}, .turn = wave},
                    {.parent = 2, .pivot = {0, -3, 3}, .turn = wave},
                    {.parent = 3, .pivot = {0, -4, 3}, .turn = wave},
                    {.parent = 0, .pivot = {0, 3, 3}, .flags = Model::Billboard},
                    {.parent = 0, .pivot = {0, 3, 1}, .flags = Model::BillboardUpright}};
    moving.mesh.part(0).box({-0.3f, -0.3f, 0}, {0.3f, 0.3f, 3.3f}).box({-0.1f, -2.1f, 0}, {0.1f, -1.9f, 4});
    moving.mesh.bone(1);
    for (int i = 0; i < 4; ++i) {
        const glm::quat turn = around(kForward, 90.0f * float(i));
        const vec3 hub(0.5f, 0, 3);
        moving.mesh.quad(hub + turn * vec3(0, -0.3f, 0.2f), hub + turn * vec3(0, 0.3f, 0.2f),
                         hub + turn * vec3(0, 0.3f, 1.8f), hub + turn * vec3(0, -0.3f, 1.8f));
    }
    moving.mesh.part(1);
    for (int i = 0; i < 3; ++i) {
        const float y = -2.0f - float(i);
        moving.mesh.bone(uint8_t(2 + i)).quad({0, y - 1, 2.8f}, {0, y, 2.8f}, {0, y, 4}, {0, y - 1, 4});
    }
    moving.mesh.part(2).bone(5).quad({0, 2.4f, 2.4f}, {0, 3.6f, 2.4f}, {0, 3.6f, 3.6f}, {0, 2.4f, 3.6f});
    moving.mesh.bone(6).quad({0, 2.4f, 0.4f}, {0, 3.6f, 0.4f}, {0, 3.6f, 1.6f}, {0, 2.4f, 1.6f});
    add("Moving.m2", moving);

    row(170, 404, 8, {"Edges.m2", "Fading.m2", "Sliding.m2", "Shiny.m2", "Moving.m2"});

    // What comes out of emitters.
    Model stone;
    stone.textures = {{kFolder + "Rock.blp"}, {kFolder + "Glow.blp"}, {kFolder + "Numbers.blp"},
                      {kFolder + "Spot.blp"}};
    stone.surfaces = {{.texture = 0}};
    stone.mesh.part(0).cone({0, 0, 0}, 0.5f, 0.8f, 0.6f);
    stone.sequences = {{0, 2000}};

    Model fountain = stone;
    fountain.particles = {{.at = {0, 0, 0.6f}, .texture = 1, .blend = 2, .shape = Model::Particles::Plane,
                           .speed = 5, .speedVariation = 0.2f, .gravity = 5,
                           .lifetime = 1.8f, .perSecond = 60, .area = {0.3f, 0.3f},
                           .colours = {{120, 180, 255}, {80, 130, 255}, {40, 60, 200}},
                           .sizes = {0.15f, 0.25f, 0.35f}}};
    add("Fountain.m2", fountain);
    Model bubbles = stone;
    bubbles.particles = {{.at = {0, 0, 2}, .texture = 2, .blend = 2, .shape = Model::Particles::Sphere,
                          .flags = Model::Particles::OnePicture | Model::Particles::AnyPicture, .rows = 2, .columns = 2, .speed = 0.8f, .vertical = 1, .horizontal = 1, .gravity = 0.1f, .lifetime = 2,
                          .perSecond = 20, .area = {0.5f, 1.2f}, .sizes = {0.2f, 0.4f, 0.4f}}};
    add("Bubbles.m2", bubbles);
    Model comet = stone;
    comet.bones = {{}, {.parent = 0, .pivot = {0, 0, 2}, .move = {{{0, vec3(0, 1.5f, 0)}, {500, vec3(0, 0, 1)},
                    {1000, vec3(0, -1.5f, 0)}, {1500, vec3(0, 0, -1)}, {2000, vec3(0, 1.5f, 0)}}}}};
    comet.surfaces.push_back({.texture = 3, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided});
    comet.ribbons = {{.at = {0, 0, 2}, .bone = 1, .texture = 3, .surface = 1, .colour = {1, 0.6f, 0.2f},
                      .above = 0.25f, .below = 0.25f, .edgesPerSecond = 30, .lifetime = 1.2f}};
    // A trail without any sparks does not grow in the client.
    comet.particles = {{.at = {0, 0, 2}, .bone = 1, .texture = 1, .blend = 2, .speed = 0.2f, .gravity = 0.1f,
                        .lifetime = 0.5f, .perSecond = 20, .sizes = {0.3f, 0.2f, 0.1f}}};
    add("Comet.m2", comet);

    // The client goes by the names of these: what burns gives light and
    // smokes, and water that falls is drawn as water.
    Model fire = stone;
    fire.particles = {{.at = {0, 0, 0.4f}, .texture = 1, .blend = 4, .speed = 1.5f,
                       .lifetime = 0.8f, .perSecond = 40, .area = {0.5f, 0.5f},
                       .colours = {{255, 210, 100}, {255, 120, 30}, {120, 20, 0}},
                       .sizes = {0.5f, 0.4f, 0.1f}}};
    add("FakeCampfire.m2", fire);
    Model falls;
    falls.sequences = {{0, 1500}};
    falls.textures = {{kFolder + "Falls.blp"}};
    falls.surfaces = {{.blend = Model::Alpha, .flags = Model::TwoSided, .scroll = 0}};
    falls.scrolls = {{.move = {{{0, vec3(0)}, {1500, vec3(0, -1, 0)}}}}};
    falls.mesh.part(0).quad({0.8f, -1.5f, 0}, {0.8f, 1.5f, 0}, {0, 1.5f, 5}, {0, -1.5f, 5});
    add("FakeWaterfall.m2", falls);
    row(130, 405, 7.5f, {"Fountain.m2", "Bubbles.m2", "Comet.m2", "FakeCampfire.m2", "FakeWaterfall.m2"});
}

Model lantern() {
    Model m;
    m.textures = {{kFolder + "Wood.blp"}, {kFolder + "Window.blp"}, {kFolder + "Glow.blp"}};
    m.surfaces = {{.texture = 0}, {.texture = 1, .flags = Model::Unlit},
                  {.texture = 2, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided}};
    m.bones = {{}, {.parent = 0, .pivot = {0, 0, 3.3f}, .flags = Model::Billboard}};
    m.mesh.part(0).box({-0.08f, -0.08f, 0}, {0.08f, 0.08f, 3});
    m.mesh.part(1).box({-0.25f, -0.25f, 3}, {0.25f, 0.25f, 3.6f}, 0.5f);
    m.mesh.part(2).bone(1).quad({0, -0.9f, 2.4f}, {0, 0.9f, 2.4f}, {0, 0.9f, 4.2f}, {0, -0.9f, 4.2f});
    return m;
}

Model tree() {
    Model m;
    m.textures = {{kFolder + "Bark.blp"}, {kFolder + "Leaf.blp"}};
    m.surfaces = {{.texture = 0}, {.texture = 1, .blend = Model::AlphaKey, .flags = Model::TwoSided}};
    m.mesh.part(0).cone({0, 0, -0.5f}, 6, 0.5f, 0.25f);
    m.mesh.part(1);
    for (int i = 0; i < 4; ++i) {
        const float angle = kPi * float(i) / 4.0f;
        const vec3 side(std::cos(angle) * 3, std::sin(angle) * 3, 0);
        m.mesh.quad(-side + kUp * 3.0f, side + kUp * 3.0f, side + kUp * 9.0f, -side + kUp * 9.0f);
    }
    m.mesh.quad({-3, -3, 6}, {3, -3, 6}, {3, 3, 6}, {-3, 3, 6});
    return m;
}

/// Crossed sheets that sway, as the plants on the ground are.
Model tuft() {
    Model m;
    m.sequences = {{0, 1500}};
    m.bones = {{.turn = swing(1500, kForward, {-5, 5, -5})}};
    m.textures = {{kFolder + "Blades.blp"}};
    m.surfaces = {{.blend = Model::AlphaKey, .flags = Model::TwoSided}};
    m.mesh.part(0);
    for (int i = -2; i <= 2; ++i) {
        const float at = 0.7f * float(i), height = 0.9f - 0.15f * float(std::abs(i));
        m.mesh.quad({-1.5f, at, 0}, {1.5f, at, 0}, {1.5f, at, height}, {-1.5f, at, height}, {3, 1});
        m.mesh.quad({at, -1.5f, 0}, {at, 1.5f, 0}, {at, 1.5f, height}, {at, -1.5f, height}, {3, 1});
    }
    return m;
}

Model pebbles() {
    Model m;
    m.textures = {{kFolder + "Rock.blp"}};
    m.surfaces = {{}};
    m.mesh.part(0).cone({0, 0, 0}, 0.3f, 0.3f, 0.1f).cone({0.6f, 0.3f, 0}, 0.2f, 0.25f, 0.1f);
    return m;
}

Model crate() {
    Model m;
    m.textures = {{kFolder + "Wood.blp"}};
    m.surfaces = {{}};
    m.mesh.part(0).box({-0.6f, -0.6f, 0}, {0.6f, 0.6f, 1.2f}, 1.2f);
    return m;
}

/// Turns about its left edge. Which way it stands is the server's word.
Model door() {
    constexpr uint16_t kClose = 146, kOpen = 148;
    Model m = crate();
    m.mesh = {};
    m.mesh.part(0).bone(1).box({-0.1f, -1, 0}, {0.1f, 1, 3}, 2.0f);
    m.sequences = {{0, 1000}, {kClose, 1000}, {kOpen, 1000}};
    Track<glm::quat> turn;
    turn.sequences = {swing(0, kUp, {0}), swing(1000, kUp, {-100, 0}), swing(1000, kUp, {0, -100})};
    m.bones = {{}, {.parent = 0, .pivot = {0, 1, 0}, .turn = turn}};
    return m;
}

/// Four legs, a coat its display row chooses, and a place for a rider.
Model beast() {
    struct Movement {
        uint16_t id;  ///< in AnimationData.dbc
        uint32_t ms;
        vec3 axis;    ///< of the body; the rest turns about the left
        std::vector<float> body, head, legs;
    };
    const std::vector<Movement> movements = {
        {0, 2000, kForward, {0}, {0, 25, 0}, {0}},                 // stands
        {1, 1000, kForward, {0, 90}, {0}, {0}},                    // dies
        {4, 1200, kLeft, {0}, {0, 10, 0}, {-25, 25, -25}},         // walks
        {5, 600, kLeft, {-5, 5, -5}, {0, 15, 0}, {-45, 45, -45}},  // runs
        {9, 600, kLeft, {0, -10, 0}, {0, -30, 0}, {0}},            // is hit
        {16, 800, kLeft, {0, 8, 0}, {0, -30, 40, 0}, {0}},         // bites
        {37, 300, kLeft, {0, -25}, {0}, {0, 40}},                  // jumps,
        {38, 600, kLeft, {-10}, {0}, {40, 45, 40}},                // is in the air
        {39, 300, kLeft, {10, 0}, {0}, {20, 0}},                   // and lands
        {42, 1200, kLeft, {-10}, {0, 10, 0}, {-35, 35, -35}},      // swims
        {94, 1500, kLeft, {0, -40, 0}, {0, 30, 0}, {0, 50, 0}},    // rears up
    };
    Model m;
    m.textures = {{.type = 11}, {.type = 12}};
    m.surfaces = {{.texture = 0}, {.texture = 1, .flags = Model::Unlit}};
    m.sequences.clear();
    m.bones = {{}, {.parent = 0, .pivot = {0.9f, 0, 1.5f}}};
    m.mesh.part(0).box({-1, -0.45f, 0.8f}, {1, 0.45f, 1.7f}, 1.5f);
    for (const float x : {-0.8f, 0.8f}) {
        for (const float y : {-0.3f, 0.3f}) {
            m.mesh.bone(uint8_t(m.bones.size())).box({x - 0.15f, y - 0.12f, 0}, {x + 0.15f, y + 0.12f, 0.8f}, 1.5f);
            m.bones.push_back({.parent = 0, .pivot = {x, y, 0.8f}});
        }
    }
    m.mesh.bone(1).box({0.9f, -0.3f, 1.4f}, {1.8f, 0.3f, 2.1f}, 1.5f);
    m.mesh.part(1).box({1.75f, -0.25f, 1.8f}, {1.85f, -0.1f, 1.95f}).box({1.75f, 0.1f, 1.8f}, {1.85f, 0.25f, 1.95f});
    for (const Movement& move : movements) {
        m.sequences.push_back({move.id, move.ms});
        m.bones[0].turn.sequences.push_back(swing(move.ms, move.axis, move.body));
        m.bones[1].turn.sequences.push_back(swing(move.ms, kLeft, move.head));
        for (size_t leg = 2; leg < m.bones.size(); ++leg) {
            // Those across from each other go together.
            const bool other = leg == 3 || leg == 4;
            m.bones[leg].turn.sequences.push_back(swing(move.ms, other ? -kLeft : kLeft, move.legs));
        }
    }
    m.attachments = {{.id = 0, .at = {0, 0, 1.7f}}};
    return m;
}

Model skyModel() {
    Model m;
    m.textures = {{kFolder + "Sky.blp"}};
    m.surfaces = {{.flags = Model::Unlit | Model::Unfogged}};
    m.sequences = {{0, 60000}};
    m.bones = {{.turn = {{{0, around(kUp, 0)}, {30000, around(kUp, 180)}, {60000, around(kUp, 359)}}}}};
    m.mesh.part(0).ball({0, 0, 0}, 40, true, 16);
    return m;
}

// ── Buildings ────────────────────────────────────────────────

/// A wall from a to b with a hole between two distances along it.
void wallWithHole(Mesh& mesh, vec2 a, vec2 b, float height, float from, float to, float sill, float top) {
    const vec2 way = glm::normalize(b - a);
    const float length = glm::length(b - a);
    const auto piece = [&](float s0, float s1, float z0, float z1) {
        if (s1 <= s0 || z1 <= z0) return;
        const vec2 l = a + way * s0, r = a + way * s1;
        mesh.quad({l, z0}, {r, z0}, {r, z1}, {l, z1}, vec2(s1 - s0, z1 - z0) / 4.0f);
    };
    piece(0, from, 0, height);
    piece(to, length, 0, height);
    piece(from, to, 0, sill);
    piece(from, to, top, height);
}

enum HouseMaterial { Brick, Roof, Glass, Lattice, Window, Wood, Plaster, Lamp, Sign, Banner, Lava };

std::vector<Building::Material> houseMaterials() {
    return {{kFolder + "Brick.blp"},
            {kFolder + "Roof.blp"},
            {kFolder + "Glass.blp", Building::Alpha, Building::TwoSided},
            {kFolder + "Lattice.blp", Building::AlphaKey, Building::TwoSided},
            {kFolder + "Window.blp", Building::Opaque, Building::Window},
            {kFolder + "Wood.blp"},
            {kFolder + "Plaster.blp"},
            {kFolder + "StormwindLampGlass.blp", Building::Opaque, Building::NightGlow},
            {kFolder + "Quarters.blp", Building::Opaque, Building::Unlit | Building::Unfogged},
            {kFolder + "Banner.blp", Building::Opaque, Building::TwoSided},
            {kFolder + "Lava.blp", Building::Opaque, Building::Unlit}};
}

/// Twelve by ten yards with a doorway in front, a window of glass in the left
/// side, painted ones on the right, a lattice porch, and a room inside.
Building house() {
    Building b;
    b.materials = houseMaterials();

    Building::Group outside{.name = "outside", .flags = Building::Outdoor};
    Mesh& o = outside.mesh;
    // The glass comes before the wall behind it on purpose: in the order of
    // the file, that wall would be missing in it.
    o.part(Glass).quad({2, 5, 1.5f}, {-2, 5, 1.5f}, {-2, 5, 4}, {2, 5, 4});
    o.part(Brick);
    wallWithHole(o, {6, -5}, {6, 5}, 6, 4, 6, 0, 3);
    wallWithHole(o, {6, 5}, {-6, 5}, 6, 4, 8, 1.5f, 4);
    wallWithHole(o, {-6, 5}, {-6, -5}, 6, 0, 0, 0, 0);
    wallWithHole(o, {-6, -5}, {6, -5}, 6, 0, 0, 0, 0);
    o.quad({6, -5, 6}, {6, 5, 6}, {6, 0.01f, 9}, {6, -0.01f, 9});
    o.quad({-6, 5, 6}, {-6, -5, 6}, {-6, -0.01f, 9}, {-6, 0.01f, 9});
    o.part(Roof);
    o.quad({-6.6f, -5.6f, 5.7f}, {6.6f, -5.6f, 5.7f}, {6.6f, 0, 9.1f}, {-6.6f, 0, 9.1f}, {6, 3});
    o.quad({6.6f, 5.6f, 5.7f}, {-6.6f, 5.6f, 5.7f}, {-6.6f, 0, 9.1f}, {6.6f, 0, 9.1f}, {6, 3});
    o.part(Window).quad({-4, -5.15f, 2}, {-1, -5.15f, 2}, {-1, -5.15f, 4}, {-4, -5.15f, 4});
    o.part(Lamp).quad({1, -5.15f, 2}, {4, -5.15f, 2}, {4, -5.15f, 4}, {1, -5.15f, 4});
    o.part(Sign).quad({6.15f, 2, 3.5f}, {6.15f, 4, 3.5f}, {6.15f, 4, 5.5f}, {6.15f, 2, 5.5f});
    o.part(Banner).quad({6.3f, -4.5f, 3.2f}, {6.3f, -3, 3.2f}, {6.3f, -3, 5.6f}, {6.3f, -4.5f, 5.6f});
    o.part(Lattice);
    o.quad({9, -4, 0}, {9, -1.5f, 0}, {9, -1.5f, 2.5f}, {9, -4, 2.5f}).quad({6, -4, 0}, {9, -4, 0}, {9, -4, 2.5f}, {6, -4, 2.5f});
    o.part(Wood).box({6, -4.2f, 2.5f}, {9.2f, 4.2f, 2.7f}).box({8.9f, 3.9f, 0}, {9.1f, 4.1f, 2.5f});

    // The room has its light in its corners rather than from the sun.
    Building::Group inside{.name = "inside", .flags = Building::Indoor};
    Mesh& i = inside.mesh;
    i.part(Plaster).colour({150, 110, 80, 255});
    wallWithHole(i, {5.8f, 4.8f}, {5.8f, -4.8f}, 5, 3.8f, 5.8f, 0, 3);
    wallWithHole(i, {-5.8f, 4.8f}, {5.8f, 4.8f}, 5, 3.8f, 7.8f, 1.5f, 4);
    i.colour({80, 90, 140, 255});
    wallWithHole(i, {-5.8f, -4.8f}, {-5.8f, 4.8f}, 5, 0, 0, 0, 0);
    wallWithHole(i, {5.8f, -4.8f}, {-5.8f, -4.8f}, 5, 0, 0, 0, 0);
    i.part(Wood).colour({140, 130, 110, 255});
    i.quad({-5.8f, -4.8f, 0.05f}, {5.8f, -4.8f, 0.05f}, {5.8f, 4.8f, 0.05f}, {-5.8f, 4.8f, 0.05f}, {3, 3});
    i.colour({70, 60, 50, 255});
    i.quad({-5.8f, 4.8f, 5}, {5.8f, 4.8f, 5}, {5.8f, -4.8f, 5}, {-5.8f, -4.8f, 5}, {3, 3});

    b.groups = {outside, inside};
    b.furniture = {{kFolder + "FakeLantern.m2", {-3, 3, 0.05f}},
                   {kFolder + "Crate.m2", {-4, -3, 0.05f}, 30},
                   {kFolder + "Crate.m2", {-4, -3, 1.25f}, 10, 0.7f, {120, 160, 255, 255}},
                   {kFolder + "FakeLantern.m2", {9, 4, 0}}};
    b.portals = {{0, 1, {{5.9f, 1, 0}, {5.9f, -1, 0}, {5.9f, -1, 3}, {5.9f, 1, 3}}}};
    return b;
}

/// A basin of canal water with a wall around it.
Building basin() {
    Building b;
    b.materials = houseMaterials();
    Building::Group group{.name = "basin"};
    Mesh& m = group.mesh;
    m.part(Brick);
    const float side = kChunkYards / 8.0f * 4.0f;
    m.box({-1, -1, -3}, {side + 1, 0, 1}).box({-1, side, -3}, {side + 1, side + 1, 1});
    m.box({-1, 0, -3}, {0, side, 1}).box({side, 0, -3}, {side + 1, side, 1});
    m.quad({0, 0, -2}, {side, 0, -2}, {side, side, -2}, {0, side, -2}, {4, 4});
    group.liquid = Building::Liquid{.type = 5, .corner = {0, 0, 1.6f}, .tilesX = 4, .tilesY = 4};
    b.groups = {group};
    return b;
}

/// Three rooms in a row, the last around a corner, with an opening between
/// each two; the last has lava in it, and more of it running down a wall.
Building cellar() {
    Building b;
    b.materials = houseMaterials();
    const auto room = [](const char* name, vec3 low, vec3 high, Rgba light) {
        Building::Group g{.name = name, .flags = Building::Indoor};
        g.mesh.colour(light);
        g.mesh.part(Wood).quad({low.x, low.y, low.z}, {high.x, low.y, low.z}, {high.x, high.y, low.z},
                               {low.x, high.y, low.z}, vec2(high.x - low.x, high.y - low.y) / 4.0f);
        g.mesh.part(Plaster).quad({low.x, high.y, high.z}, {high.x, high.y, high.z}, {high.x, low.y, high.z},
                                  {low.x, low.y, high.z}, vec2(4));
        g.mesh.part(Brick);
        return g;
    };
    // Four walls, seen from within, each with an opening where one is given.
    const auto walls = [](Mesh& m, vec2 l, vec2 h, vec2 north, vec2 west, vec2 south, vec2 east) {
        wallWithHole(m, {h.x, h.y}, {h.x, l.y}, 6, north.x, north.y, 0, 4);
        wallWithHole(m, {l.x, h.y}, {h.x, h.y}, 6, west.x, west.y, 0, 4);
        wallWithHole(m, {l.x, l.y}, {l.x, h.y}, 6, south.x, south.y, 0, 4);
        wallWithHole(m, {h.x, l.y}, {l.x, l.y}, 6, east.x, east.y, 0, 4);
    };
    // From one side of a wall to the other, through the opening above a and b.
    // The rooms may not share a plane: which wall shows would be up to rounding.
    const auto passage = [](Mesh& m, vec3 a, vec3 b, vec3 deep) {
        const vec3 up(0, 0, 4);
        m.quad(a, b, b + deep, a + deep).quad(a + up, a + deep + up, b + deep + up, b + up);
        m.quad(a, a + deep, a + deep + up, a + up).quad(b + deep, b, b + up, b + deep + up);
    };
    const vec2 none(0);
    constexpr float kWall = 0.4f;
    auto first = room("first", {0, 0, 0}, {16, 16, 6}, {200, 160, 110, 255});
    walls(first.mesh, {0, 0}, {16, 16}, {6, 10}, none, none, none);
    passage(first.mesh, {16, 10, 0}, {16, 6, 0}, {kWall, 0, 0});
    auto second = room("second", {16 + kWall, 0, 0}, {40, 16, 6}, {90, 120, 190, 255});
    walls(second.mesh, {16 + kWall, 0}, {40, 16}, none, {16 - kWall, 20 - kWall}, {6, 10}, none);
    passage(second.mesh, {32, 16, 0}, {36, 16, 0}, {0, kWall, 0});
    auto third = room("third", {24, 16 + kWall, 0}, {40, 40, 6}, {180, 90, 80, 255});
    walls(third.mesh, {24, 16 + kWall}, {40, 40}, none, none, none, {4, 8});
    third.liquid = Building::Liquid{.type = 3, .corner = {25, 25, 1.3f}, .tilesX = 3, .tilesY = 3};
    third.mesh.part(Lava).quad({30, 39.9f, 0}, {34, 39.9f, 0}, {34, 39.9f, 5}, {30, 39.9f, 5}, {1, 2});
    b.groups = {first, second, third};
    b.portals = {{0, 1, {{16, 10, 0}, {16, 6, 0}, {16, 6, 4}, {16, 10, 4}}},
                 {1, 2, {{32, 16, 0}, {36, 16, 0}, {36, 16, 4}, {32, 16, 4}}}};
    b.furniture = {{kFolder + "FakeLantern.m2", {12, 13, 0}}, {kFolder + "Crate.m2", {20, 12, 0}, 20},
                   {kFolder + "FakeLantern.m2", {36, 4, 0}}, {kFolder + "Crate.m2", {37, 22, 0}, 45}};
    return b;
}

// ── Land ─────────────────────────────────────────────────────

constexpr vec2 kVillage{270, 270}, kShown{150, 420}, kPond{330, 210}, kLava{430, 430}, kSlime{430, 330}, kPuddle{150, 250};
constexpr vec2 kHouses[] = {{285, 255}, {285, 285}};
constexpr float kVillageHeight = 22, kShownHeight = 24;

/// 1 within `core` of the middle and 0 further out than `reach`.
float near(vec2 at, vec2 middle, float reach, float core) {
    return 1.0f - glm::smoothstep(core, reach, glm::distance(at, middle));
}

float landHeight(float x, float y) {
    const vec2 at(x, y);
    // Level with the village, rolling, and mountains around all of it but the
    // sea in the south.
    float height = 22.0f + 3.0f * std::sin(x / 31.0f) * std::cos(y / 27.0f);
    const float edge = std::max({x - 520.0f, y - 520.0f, 13.0f - y, 0.0f});
    height += 70.0f * glm::smoothstep(0.0f, 160.0f, edge) * (0.8f + 0.2f * std::sin(x / 17.0f + y / 23.0f));
    height = glm::mix(-14.0f, height, glm::smoothstep(20.0f, 110.0f, x));
    height = glm::mix(height, kVillageHeight, near(at, kVillage, 60, 40));
    height = glm::mix(height, kShownHeight, near(at, kShown, 60, 45));
    height -= 9.0f * near(at, kPond, 34, 8);
    height -= 7.0f * near(at, kLava, 30, 14);
    height -= 7.0f * near(at, kSlime, 30, 14);
    height = glm::mix(height, 19.0f, near(at, kPuddle, 13, 4));
    return height;
}

Land::Chunk landChunk(float x, float y) {
    enum { Grass, Road, Sand, Rock };
    constexpr uint32_t kPlants = 1, kPebbles = 2, kCorner = 2, kDarkWood = 10;
    const vec2 at(x, y);
    Land::Chunk c;
    c.area = x > 380 && y < 160 ? kCorner : x < 250 && y < 90 ? kDarkWood : 1;
    c.layers = {
        {.texture = Grass, .clutter = kPlants},
        {.texture = Road, .amount = [](float x, float y) {
             const vec2 at(x, y);
             const float path = 1.0f - glm::smoothstep(2.0f, 5.0f, std::abs(y - 262.0f + 6 * std::sin(x / 14)));
             return std::max({path, near(at, kShown, 50, 40), near(at, kLava, 32, 24), near(at, kSlime, 32, 24)});
         }},
        {.texture = Sand, .clutter = kPebbles, .amount = [](float x, float y) {
             return std::max(1.0f - glm::smoothstep(70.0f, 100.0f, x), near({x, y}, kPond, 34, 26));
         }},
        {.texture = Rock, .amount = [](float x, float y) { return glm::smoothstep(30.0f, 50.0f, landHeight(x, y)); }},
    };
    // Both ways of storing the paint, side by side, and one chunk with no more
    // than its ground.
    c.packed = int(std::floor(y / kChunkYards)) % 2 != 0;
    if (glm::distance(at, vec2(380, 260)) < kChunkYards / 2) c.layers.resize(1);

    const auto within = [&](vec2 middle) {
        return std::max(std::abs(x - middle.x), std::abs(y - middle.y)) < 34 + kChunkYards / 2;
    };
    const auto fill = [&](Land::Liquid liquid, float height, bool inOneList) {
        c.liquid = liquid;
        c.liquidHeight = height;
        c.liquidInOneList = inOneList;
    };
    if (within(kPond)) fill(Land::Liquid::Water, 18, false);
    if (within(kLava)) fill(Land::Liquid::Magma, 19, true);
    if (within(kSlime)) fill(Land::Liquid::Slime, 19, true);
    if (x < 90) fill(Land::Liquid::Ocean, 0, true);
    if (glm::distance(at, kPuddle) < kChunkYards / 2) fill(Land::Liquid::Water, 20.5f, true);  // alone in its chunk
    // A way into the ground behind the village.
    if (glm::distance(at, vec2(217, 317)) < kChunkYards / 2) c.holes = 0x0660;
    // No plants under the houses.
    for (int i = 0; i < 64; ++i) {
        const vec2 quad = at + kChunkYards * (0.5f - (vec2(i / 8, i % 8) + 0.5f) / 8.0f);
        for (const vec2 house : kHouses) {
            if (glm::distance(quad, house) < 10) c.bare |= uint64_t{1} << i;
        }
    }
    return c;
}

void addLandAndPlaces(DataFolder& data) {
    Land land;
    for (const char* name : {"Grass.blp", "DirtRoad.blp", "Sand.blp", "Rock.blp"}) {
        land.textures.push_back(kFolder + name);
    }
    land.height = landHeight;
    land.chunk = landChunk;

    addShownModels(data, land.models);
    for (int i = 0; i < 70; ++i) {
        // Around the village, further out each time, and not in the water.
        const float angle = 2.4f * float(i), out = 45.0f + 2.2f * float(i);
        const vec2 at = kVillage + out * vec2(std::cos(angle), std::sin(angle));
        if (landHeight(at.x, at.y) < 19 || glm::distance(at, kShown) < 60 || glm::distance(at, kPuddle) < 24) continue;
        land.models.push_back({kFolder + "FakeTree.m2", {at, 0}, std::fmod(float(i) * 37.0f, 360.0f),
                               0.8f + 0.007f * float(i)});
    }
    land.models.push_back({kFolder + "FakeLantern.m2", {268, 256, 0}});
    land.models.push_back({kFolder + "FakeCampfire.m2", {262, 280, 0}});
    land.models.push_back({kFolder + "Crate.m2", {258, 284, 0}, 25});
    for (Placed& p : land.models) p.at.z = landHeight(p.at.x, p.at.y);
    addNamed(data, land.models, landHeight);

    land.buildings = {{kFolder + "House.wmo", {kHouses[0], kVillageHeight}, 0},
                      {kFolder + "House.wmo", {kHouses[1], kVillageHeight}, 235},
                      {kFolder + "Basin.wmo", {240, 262, kVillageHeight}, 0},
                      {kFolder + "Cellar.wmo", {320, 390, 28}, 0}};
    addLand(data, "Azeroth", land, 30, 32);
}

// ── Tables ───────────────────────────────────────────────────

/// Colours by the hour. Channels 0 to 7 are sunlight, light from everywhere,
/// five bands of sky from the top down, and fog; channel 9 is the sun itself.
struct Weather {
    std::array<vec3, 8> night, dawn, day, dusk;
    float fogEnd;       ///< yards
    float clouds;       ///< 0 to 1
};

void addLight(std::vector<Row>& colours, std::vector<Row>& numbers, uint32_t id, const Weather& w) {
    constexpr uint32_t kColours = 18, kNumbers = 6, kHour = 120;  // time is in half minutes
    const auto band = [](uint32_t row, std::vector<uint32_t> times, std::vector<Cell> values) {
        Row out{row, times.size()};
        for (size_t i = 0; i < 16; ++i) out.push_back(i < times.size() ? times[i] : 0);
        for (size_t i = 0; i < 16; ++i) out.push_back(i < values.size() ? values[i] : Cell(0));
        return out;
    };
    for (uint32_t channel = 0; channel < kColours; ++channel) {
        const uint32_t from = channel == 9 ? 0 : std::min(channel, 7u);
        std::vector<Cell> values;
        for (const auto& hour : {w.night, w.dawn, w.day, w.dusk, w.night}) {
            const vec3 c = hour[from];
            values.push_back(uint32_t(c.b) | uint32_t(c.g) << 8 | uint32_t(c.r) << 16);
        }
        colours.push_back(band((id - 1) * kColours + channel + 1,
                               {4 * kHour, 6 * kHour, 12 * kHour, 19 * kHour, 22 * kHour}, values));
    }
    // Hazier in the morning than in the evening.
    numbers.push_back(band((id - 1) * kNumbers + 1, {6 * kHour, 20 * kHour}, {w.fogEnd * 27.0f, w.fogEnd * 36.0f}));
    const float values[kNumbers] = {0, 0.25f, 1.0f, w.clouds, 1.0f, 1.0f};
    for (uint32_t i = 1; i < kNumbers; ++i) {
        numbers.push_back(band((id - 1) * kNumbers + i + 1, {0}, {values[i]}));
    }
}

void addTables(DataFolder& data) {
    addTable(data, "Map", {{0, "Azeroth"}, {1, "FakeCellar"}});
    // The area it is in, and the bit that says somebody has been there.
    const auto area = [](uint32_t id, uint32_t in, const char* name) {
        return Row{id, 0, in, id, 0, 0, 0, 0, 0, 0, 0, name};
    };
    // The last has the number of one whose haze and long night are the client's own.
    addTable(data, "AreaTable", {area(1, 0, "Fake Village"), area(2, 0, "Fake Corner"), area(3, 1, "Fake Pond"), area(10, 0, "Fake Dark Wood")});
    addTable(data, "GroundEffectTexture", {{1, 1, 1, 1, 1, 1, 1, 1, 1, 48, 0}, {2, 2, 2, 2, 2, 1, 1, 1, 1, 24, 0}});
    addTable(data, "GroundEffectDoodad", {{1, "FakeTuft.mdl", 0}, {2, "FakePebbles.mdl", 0}});

    // The last three numbers of a model are its footprint: which, and how many
    // inches long and wide.
    const auto shown = [](uint32_t id, const std::string& name) { return Row{id, 0, "Creature\\FakeShown\\" + name + ".mdx", 0, 1.0f, 0}; };
    addTable(data, "CreatureModelData", {{1, 0, "Creature\\FakeBeast\\FakeBeast.mdx", 0, 1.0f, 0, 7, 14.0f, 12.0f},
                                         {2, 0, "Character\\Human\\Male\\HumanMale.mdx", 0, 1.0f, 0, 1, 12.0f, 6.0f},
                                         {3, 0, "Character\\Human\\Female\\HumanFemale.mdx", 0, 1.0f, 0, 1, 10.0f, 5.0f},
                                         {4, 0, "Creature\\FakeKobold\\FakeKoboldCandle.mdx", 0, 1.0f, 0, 1, 8.0f, 5.0f},
                                         shown(5, "Joined"), shown(6, "Mirrors"), shown(7, "OldMirrors"),
                                         shown(8, "Cards"), shown(9, "FlyingMount"), shown(10, "FlyingFighter")});
    // 3 and 4 are people, whom another table dresses.
    addTable(data, "CreatureDisplayInfo", {{1, 1, 0, 0, 1.0f, 255, "FakeBeastRed", "FakeBeastEyes", ""},
                                           {2, 1, 0, 0, 1.6f, 255, "FakeBeastBlue", "FakeBeastEyes", ""},
                                           {3, 2, 0, 1, 1.0f, 255, "", "", ""},
                                           {4, 3, 0, 2, 1.0f, 255, "", "", ""},
                                           {5, 4, 0, 0, 1.0f, 255, "", "", ""},
                                           {6, 5, 0, 0, 1.0f, 255, "", "", ""},
                                           {7, 6, 0, 0, 1.0f, 255, "", "", ""},
                                           {8, 7, 0, 0, 1.0f, 255, "", "", ""},
                                           {9, 8, 0, 0, 1.0f, 255, "", "", ""},
                                           {10, 9, 0, 0, 1.0f, 255, "", "", ""},
                                           {11, 10, 0, 0, 1.0f, 255, "", "", ""}});
    addTable(data, "GameObjectDisplayInfo", {{1, kFolder + "FakeDoor.mdx"}, {2, kFolder + "Basin.wmo"}, {3, kFolder + "House.wmo"}});

    // Fine, wet, under water, and the corner with a sky of its own.
    const Weather fine{
        .night = {{{40, 50, 90}, {30, 35, 60}, {5, 8, 25}, {10, 15, 40}, {15, 22, 55}, {20, 30, 65}, {25, 35, 70}, {25, 35, 70}}},
        .dawn = {{{220, 150, 110}, {90, 85, 110}, {60, 80, 150}, {110, 120, 180}, {190, 150, 160}, {240, 170, 130}, {250, 190, 140}, {230, 180, 150}}},
        .day = {{{255, 240, 215}, {150, 160, 175}, {45, 100, 200}, {80, 140, 225}, {120, 175, 235}, {160, 200, 240}, {190, 215, 240}, {175, 205, 235}}},
        .dusk = {{{230, 130, 80}, {90, 75, 95}, {40, 50, 110}, {90, 70, 130}, {170, 90, 110}, {230, 120, 80}, {250, 150, 80}, {200, 130, 110}}},
        .fogEnd = 900, .clouds = 0.35f};
    const auto evenly = [](std::array<vec3, 8> c, float fogEnd, float clouds) {
        auto dark = c;
        for (vec3& colour : dark) colour *= 0.35f;
        return Weather{dark, c, c, c, fogEnd, clouds};
    };
    const Weather wet = evenly({{{130, 130, 135}, {95, 100, 110}, {80, 85, 95}, {95, 100, 110}, {110, 115, 125}, {120, 125, 135}, {130, 135, 140}, {125, 130, 140}}}, 350, 1);
    const Weather under = evenly({{{60, 130, 140}, {40, 90, 110}, {10, 50, 80}, {15, 60, 90}, {20, 70, 100}, {20, 75, 105}, {20, 80, 110}, {20, 80, 110}}}, 80, 0);
    const Weather strange = evenly({{{230, 150, 230}, {110, 70, 130}, {60, 20, 90}, {90, 30, 110}, {130, 50, 120}, {170, 80, 110}, {210, 110, 90}, {150, 80, 130}}}, 500, 0);
    std::vector<Row> colours, numbers;
    addLight(colours, numbers, 1, fine);
    addLight(colours, numbers, 2, wet);
    addLight(colours, numbers, 3, under);
    addLight(colours, numbers, 4, strange);
    addTable(data, "LightIntBand", colours);
    addTable(data, "LightFloatBand", numbers);
    addTable(data, "LightParams", {{1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 1}});
    addTable(data, "LightSkybox", {{1, "Environments\\Stars\\FakeSky.mdx"}});
    // Places are in 36ths of a yard from the grid's corner. At the very corner
    // is the light for wherever no other one is. The client has its own for that
    // and never looks there, so the middle of the land gets one with a place,
    // which meets the strange one on the way to the corner.
    const auto from = [](float place) { return (32.0f * kTileYards - place) * 36.0f; };
    addTable(data, "Light", {{1, 0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 2, 3},
                             {2, 0, from(80), 30.0f * 36, from(450), 40.0f * 36, 90.0f * 36, 4, 4, 3},
                             {3, 1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 2, 3},
                             {4, 0, from(200), 30.0f * 36, from(300), 80.0f * 36, 145.0f * 36, 1, 2, 3}});
}

} // namespace

void writeFakeWorld(const std::filesystem::path& into) {
    DataFolder data(into);
    addTextures(data);
    addTables(data);
    addPeople(data);
    addCreatures(data);
    addMagic(data);
    addInterface(data, landHeight);
    addModel(data, kFolder + "FakeLantern.m2", lantern());
    addModel(data, kFolder + "FakeTree.m2", tree());
    addModel(data, kFolder + "Crate.m2", crate());
    addModel(data, kFolder + "FakeDoor.m2", door());
    addModel(data, "World\\NoDXT\\Detail\\FakeTuft.m2", tuft());
    addModel(data, "World\\NoDXT\\Detail\\FakePebbles.m2", pebbles());
    addModel(data, "Creature\\FakeBeast\\FakeBeast.m2", beast());
    addModel(data, "Environments\\Stars\\FakeSky.m2", skyModel());
    addBuilding(data, kFolder + "House.wmo", house());
    addBuilding(data, kFolder + "Basin.wmo", basin());
    addBuilding(data, kFolder + "Cellar.wmo", cellar());
    addLandAndPlaces(data);
    addIndoorMap(data, "FakeCellar", {kFolder + "Cellar.wmo"});
    data.finish();
}

} // namespace wowee::test
