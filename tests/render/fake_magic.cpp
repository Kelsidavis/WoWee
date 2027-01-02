#include "fake_magic.hpp"

#include <cmath>
#include <string>

namespace wowee::test {

namespace {

using glm::vec2;
using glm::vec3;

void addMagicTextures(DataFolder& data) {
    // Marks, by the names the client asks for: white on nothing, except that
    // the light of a print is how deep it is.
    const auto add = [&](const std::string& name, vec3 colour, auto inside) {
        data.add(name, textureFile(paint(64, 64, [=](int x, int y) {
            const bool on = inside(vec2(float(x) - 31.5f, float(y) - 31.5f) / 32.0f);
            return shade(colour, on ? 1 : 0, on ? 1 : 0);
        }), TextureFormat::Dxt5));
    };
    const auto bang = [](vec2 p) {
        return std::abs(p.x) < 0.2f && ((p.y > -0.9f && p.y < 0.35f) || (p.y > 0.55f && p.y < 0.9f));
    };
    const auto hook = [](vec2 p) {
        const float out = glm::length(p - vec2(0, -0.35f));
        const bool bow = out > 0.28f && out < 0.55f && !(p.x < 0 && p.y > -0.35f);
        return bow || (std::abs(p.x) < 0.14f && ((p.y > 0.05f && p.y < 0.4f) || (p.y > 0.6f && p.y < 0.9f)));
    };
    const std::string icons = "Interface\\GossipFrame\\";
    add(icons + "AvailableQuestIcon.blp", {255, 210, 40}, bang);
    add(icons + "ActiveQuestIcon.blp", {255, 210, 40}, hook);
    add(icons + "IncompleteQuestIcon.blp", {170, 170, 170}, hook);
    const std::string prints = "Textures\\Footsteps\\";
    add(prints + "FakeShoe.blp", {255, 255, 255}, [](vec2 p) {
        return std::abs(p.x) < 0.5f - 0.2f * p.y && std::abs(p.y) < 0.95f && std::abs(p.y - 0.35f) > 0.08f;
    });
    add(prints + "FakePaw.blp", {255, 255, 255}, [](vec2 p) {
        const auto toe = [&](float x, float y, float size) { return glm::length(p - vec2(x, y)) < size; };
        return toe(0, 0.35f, 0.5f) || toe(-0.6f, -0.3f, 0.25f) || toe(0, -0.6f, 0.25f) || toe(0.6f, -0.3f, 0.25f);
    });
}

/// Something that is nothing but light, in the pictures all fake models use.
Model glowing(uint32_t ms) {
    enum { Glow, Spot };
    Model m;
    m.textures = {{"World\\Fake\\Glow.blp"}, {"World\\Fake\\Spot.blp"}};
    m.surfaces = {{.texture = Glow, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided},
                  {.texture = Spot, .blend = Model::Add, .flags = Model::Unlit | Model::TwoSided}};
    m.sequences = {{0, ms}};
    m.bones = {{.flags = Model::Billboard}};
    return m;
}

/// Faces whoever looks, `size` yards to a side.
void addCard(Model& m, int surface, float size) {
    const float h = size / 2;
    m.mesh.part(surface).quad({0, -h, -h}, {0, h, -h}, {0, h, h}, {0, -h, h});
}

void addMagicModels(DataFolder& data) {
    // The client goes by the names: a hand's is in both hands and moves with
    // them, a chest's and a head's go where those are.
    Model gather = glowing(1000);
    addCard(gather, 1, 1.0f);
    gather.bones[0].scale = {{{0, vec3(0.6f)}, {500, vec3(1.2f)}, {1000, vec3(0.6f)}}};
    gather.particles = {{.texture = 0, .blend = 4, .shape = Model::Particles::Sphere, .speed = 0.8f,
                         .vertical = 3, .horizontal = 3, .lifetime = 0.5f, .perSecond = 40,
                         .colours = {{255, 200, 90}, {255, 130, 40}, {200, 60, 20}}, .sizes = {0.15f, 0.1f, 0.05f}}};
    addModel(data, "Spells\\FakeGather_Hand.m2", gather);

    Model flash = glowing(2000);
    addCard(flash, 0, 1.6f);
    flash.fades = {{.colour = {vec3(0.4f, 0.7f, 1)}}};
    flash.surfaces[0].fade = 0;
    addModel(data, "Spells\\FakeFlash_Chest.m2", flash);

    Model halo = glowing(2000);
    halo.bones = {{.turn = {{{0, around(kUp, 0)}, {1000, around(kUp, 180)}, {2000, around(kUp, 359)}}}}};
    halo.mesh.part(1).cone({0, 0, 0.35f}, 0.12f, 0.45f, 0.5f);
    addModel(data, "Spells\\FakeHalo_Head.m2", halo);

    // Along the blade of an enchanted sword.
    Model shine = glowing(1000);
    shine.bones = {{.scale = {{{0, vec3(1)}, {500, vec3(1.3f)}, {1000, vec3(1)}}}}};

    shine.mesh.part(0).quad({-0.6f, 0, -0.25f}, {0.6f, 0, -0.25f}, {0.6f, 0, 0.25f}, {-0.6f, 0, 0.25f});
    shine.mesh.quad({-0.6f, -0.25f, 0}, {0.6f, -0.25f, 0}, {0.6f, 0.25f, 0}, {-0.6f, 0.25f, 0});
    addModel(data, "Spells\\FakeShine.m2", shine);

    // Flies along x, with its tail behind.
    Model bolt = glowing(500);
    bolt.bones = {{}};
    bolt.mesh.part(1).ball({0, 0, 0}, 0.3f, false, 6);
    bolt.mesh.quad({-1.6f, 0, 0}, {0, 0, -0.3f}, {0.3f, 0, 0}, {0, 0, 0.3f});
    bolt.mesh.quad({-1.6f, 0, 0}, {0, -0.3f, 0}, {0.3f, 0, 0}, {0, 0.3f, 0});
    addModel(data, "Spells\\FakeBolt.m2", bolt);

    Model burst = glowing(1000);
    burst.bones = {{.scale = {{{0, vec3(0.2f)}, {1000, vec3(1.5f)}}}}};
    burst.mesh.part(1).ball({0, 0, 1}, 1, false, 8);
    burst.opacities = {{{{0, 1.0f}, {1000, 0.2f}}}};
    burst.surfaces[1].opacity = 0;
    addModel(data, "Spells\\FakeBurst.m2", burst);

    // These the client has built in by name.
    Model level = glowing(3000);
    level.bones = {{.move = {{{0, vec3(0)}, {3000, vec3(0, 0, 1.5f)}}}}};
    level.mesh.part(1).cone({0, 0, 0}, 3, 0.9f, 0.6f);
    level.particles = {{.at = {0, 0, 0.2f}, .texture = 0, .speed = 3, .lifetime = 1, .perSecond = 50,
                        .area = {1, 1}, .colours = {{255, 240, 150}, {255, 220, 90}, {200, 150, 40}}}};
    addModel(data, "Spells\\LevelUp\\LevelUp.m2", level);

    Model sparks = glowing(1000);
    sparks.particles = {{.at = {0, 0, 0.2f}, .texture = 0, .speed = 1.2f, .lifetime = 0.8f, .perSecond = 30,
                         .area = {0.8f, 0.8f}, .colours = {{255, 250, 180}, {255, 240, 120}, {255, 220, 60}}}};
    addModel(data, "Particles\\LootFX.m2", sparks);

    Model arrow = glowing(1000);
    arrow.textures = {{"World\\Fake\\Wood.blp"}};
    arrow.surfaces = {{}};
    arrow.bones = {{}};
    arrow.mesh.part(0).box({-0.5f, -0.03f, -0.03f}, {0.5f, 0.03f, 0.03f}, 0.5f).box({0.4f, -0.07f, -0.07f}, {0.55f, 0.07f, 0.07f}, 0.5f);
    addModel(data, "Item\\ObjectComponents\\Ammo\\ArrowFlight_01.m2", arrow);
}

void addMagicTables(DataFolder& data) {
    enum Effect : uint32_t { Gather = 1, Flash, Halo, Bolt, Burst };
    addTable(data, "SpellVisualEffectName", {{Gather, "", "Spells\\FakeGather_Hand.mdx"}, {Flash, "", "Spells\\FakeFlash_Chest.mdx"},
                                             {Halo, "", "Spells\\FakeHalo_Head.mdx"}, {Bolt, "", "Spells\\FakeBolt.mdx"},
                                             {Burst, "", "Spells\\FakeBurst.mdx"}});
    enum Kit : uint32_t { GatherKit = 1, FlashKit, HaloKit, BurstKit };
    addTable(data, "SpellVisualKit", {{GatherKit, 0, 0, 0, 0, 0, Gather, Gather}, {FlashKit, 0, 0, 0, Flash},
                                      {HaloKit, 0, 0, Halo}, {BurstKit, 0, 0, 0, 0, Burst}});
    // One that is prepared, let go, flies and lands, and one that just is.
    addTable(data, "SpellVisual", {{1, GatherKit, FlashKit, BurstKit, 0, 0, 0, 0, Bolt}, {2, 0, HaloKit}});
    const auto spell = [](uint32_t id, uint32_t visual, const char* name) {
        constexpr size_t kSpeed = 47, kVisual = 131, kName = 136, kColumns = 234;
        Row row(kColumns, 0);
        row[0] = id;
        row[kSpeed] = 8.0f;  // yards a second
        row[kVisual] = visual;
        row[kName] = name;
        return row;
    };
    constexpr uint32_t kAutoShot = 75;
    addTable(data, "Spell", {spell(1, 1, "Fake Bolt"), spell(2, 2, "Fake Halo"), spell(kAutoShot, 0, "Auto Shot")});

    // The one enchant there is, what shows of it at each of five places on the
    // weapon, and the model for the first.
    Row enchant(38, 0);
    constexpr size_t kEnchantName = 14, kEnchantVisual = 31;
    enchant[0] = 1;
    enchant[kEnchantName] = "Fake Shine";
    enchant[kEnchantVisual] = 1;
    addTable(data, "SpellItemEnchantment", {enchant});
    addTable(data, "ItemVisuals", {{1, 1, 0, 0, 0, 0}});
    addTable(data, "ItemVisualEffects", {{1, "Spells\\FakeShine.mdx"}});

    enum { Wave = 67, Dance = 69 };
    addTable(data, "Emotes", {{3, "", Wave, 0, 0}, {10, "", Dance, 0, 2}});
    // The client wants all six of these, and takes the rows it knows.
    std::vector<Row> prints;
    for (const uint32_t id : {1, 3, 4, 5, 6, 7}) {
        prints.push_back({id, id == 1 ? "Textures\\Footsteps\\FakeShoe" : "Textures\\Footsteps\\FakePaw"});
    }
    addTable(data, "FootprintTextures", prints);
}

} // namespace

void addMagic(DataFolder& data) {
    addMagicTextures(data);
    addMagicModels(data);
    addMagicTables(data);
}

} // namespace wowee::test
