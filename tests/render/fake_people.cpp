#include "fake_people.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

// Everybody has the same body, of boxes, with parts that go on and off by their
// number: a hundred to a kind of part, the first of which is the bare one. The
// skin is one picture for all of the body, and what somebody wears is painted
// over a part of it, so it is the client that has to put it together.

namespace wowee::test {

namespace {

using glm::vec2;
using glm::vec3;

// ── The skin ─────────────────────────────────────────────────

/// Where a part of the body is in the skin, in 256ths of it.
struct Region {
    int x, y, width, height;
};
constexpr Region kArmUpper{0, 0, 128, 64}, kArmLower{0, 64, 128, 64}, kHand{0, 128, 128, 32},
    kFace{0, 160, 128, 96}, kTorso{128, 0, 128, 96}, kLegUpper{128, 96, 128, 64},
    kLegLower{128, 160, 128, 64}, kFoot{128, 224, 128, 32}, kLeg{128, 96, 128, 128};

/// A box that has its region wound around it, a quarter to a side with the
/// front first. `flare` is how much wider it is at the bottom.
void limb(Mesh& mesh, vec3 low, vec3 high, Region region, float flare = 0.0f) {
    const vec3 l = low - vec3(flare, flare, 0), h(high.x + flare, high.y + flare, low.z);
    const vec3 bottom[] = {{h.x, l.y, l.z}, {h.x, h.y, l.z}, {l.x, h.y, l.z}, {l.x, l.y, l.z}};
    const vec3 top[] = {{high.x, low.y, high.z}, {high.x, high.y, high.z}, {low.x, high.y, high.z}, {low.x, low.y, high.z}};
    const auto side = [&](vec3 a, vec3 b, vec3 c, vec3 d, float from, float height) {
        const size_t first = mesh.vertices.size();
        mesh.quad(a, b, c, d);
        for (size_t i = first; i < mesh.vertices.size(); ++i) {
            vec2& uv = mesh.vertices[i].uv;
            uv = {(float(region.x) + (from + uv.x / 4) * float(region.width)) / 256.0f,
                  (float(region.y) + uv.y * height * float(region.height)) / 256.0f};
        }
    };
    for (int i = 0; i < 4; ++i) {
        const int next = (i + 1) % 4;
        side(bottom[i], bottom[next], top[next], top[i], float(i) / 4, 1);
    }
    side(top[0], top[1], top[2], top[3], 0.5f, 0.1f);
    side(bottom[3], bottom[2], bottom[1], bottom[0], 0.5f, 0.1f);
}

constexpr vec3 kPale{225, 175, 145}, kDark{140, 95, 70};

void addSkins(DataFolder& data) {
    const auto add = [&](const std::string& name, vec2 size, auto colour, TextureFormat format = TextureFormat::Dxt5) {
        data.add(name, textureFile(paint(int(size.x), int(size.y), colour), format));
    };
    // Lines across it, so that a part in the wrong place shows. One is stored
    // at the size the regions are counted in and one at twice that.
    const auto skin = [](vec3 tone, int scale) {
        return [=](int x, int y) {
            return shade(tone, (y / scale) % 16 == 0 ? 0.8f : (x / scale) % 32 == 0 ? 0.9f : 1.0f);
        };
    };
    for (const std::string sex : {"Male", "Female"}) {
        const std::string folder = "Character\\Human\\" + sex + "\\Human" + sex;
        add(folder + "Skin00_00.blp", {256, 256}, skin(kPale, 1));
        add(folder + "Skin00_01.blp", {512, 512}, skin(kDark, 2));
        add(folder + "Skin00_00_Extra.blp", {64, 64}, [](int, int) { return shade(kPale, 0.85f); });
        for (int tone = 0; tone < 2; ++tone) {
            const std::string number = "00_0" + std::to_string(tone) + ".blp";
            const auto worn = [=](vec3 colour) { return [=](int, int y) { return shade(colour, y < 4 ? 0.6f : 1); }; };
            add(folder + "NakedPelvisSkin" + number, {128, 64}, worn({90, 90, 110}));
            if (sex == "Female") add(folder + "NakedTorsoSkin" + number, {128, 64}, worn({150, 80, 100}));
            // Eyes above, mouth below: two pictures that have to meet.
            add(folder + "FaceUpper" + number, {128, 32}, [=](int x, int y) {
                const bool eye = y > 18 && y < 26 && (std::abs(x - 9) < 4 || std::abs(x - 22) < 4);
                return eye ? shade(x % 13 == 9 ? vec3(20, 40, 90) : vec3(250, 250, 250), 1) : Rgba(0);
            });
            add(folder + "FaceLower" + number, {128, 64}, [=](int x, int y) {
                const bool mouth = y > 28 && y < 34 && std::abs(x - 16) < 8;
                const bool nose = y < 16 && std::abs(x - 16) < 3;
                return mouth ? shade({170, 50, 50}, 1) : nose ? shade(tone ? kDark : kPale, 0.7f) : Rgba(0);
            });
        }
    }
    // Somebody whose clothes are part of the skin.
    add("Textures\\BakedNpcTextures\\FakeBaked.blp", {256, 256}, [](int x, int y) {
        const auto in = [&](Region r) { return x >= r.x && x < r.x + r.width && y >= r.y && y < r.y + r.height; };
        const bool eye = y > 178 && y < 186 && (std::abs(x - 9) < 4 || std::abs(x - 22) < 4);
        if (in(kTorso) || in(kArmUpper) || in(kArmLower)) return shade({60, 130, 80}, x % 32 < 2 ? 0.7f : 1);
        if (in(kLeg)) return shade({200, 185, 140}, x % 32 < 2 ? 0.7f : 1);
        return eye ? shade({30, 30, 40}, 1) : shade(kPale, 1);
    }, TextureFormat::Dxt1);
    const auto strands = [](vec3 colour) {
        return [=](int x, int y) { return shade(colour, 0.6f + 0.4f * speckle(x / 3, y / 24, 8)); };
    };
    add("Character\\Human\\Hair00_00.blp", {64, 64}, strands({120, 70, 35}));
    add("Character\\Human\\Hair00_01.blp", {64, 64}, strands({215, 110, 40}));
}

// ── Movements ────────────────────────────────────────────────

enum BodyBone : uint8_t {
    Root, Waist, Head, ArmR, ForearmR, ArmL, ForearmL, LegR, ShinR, LegL, ShinL, Cape, kBodyBones
};

/// One bone in one movement, turning about an axis from angle to angle.
struct Swing {
    BodyBone bone;
    vec3 axis;
    std::vector<float> degrees;
};
struct Movement {
    std::vector<uint16_t> ids;  ///< in AnimationData.dbc
    uint32_t ms;
    std::vector<Swing> swings;
    float sink = 0.0f;          ///< yards the body is lower
};

/// Forward is a negative turn about the left, for what hangs down.
const std::vector<Movement>& movements() {
    constexpr vec3 kL = kLeft, kF = kForward, kU = kUp;
    static const std::vector<Movement> all = {
        {{0}, 2000, {{Head, kU, {-8, 8, -8}}, {ArmR, kL, {0, 4, 0}}, {ArmL, kL, {0, 4, 0}}, {Cape, kL, {6, 10, 6}}}},
        {{1, 6}, 1000, {{Root, kL, {0, -90}}, {ArmR, kF, {0, -50}}, {ArmL, kF, {0, 50}}}, -0.15f},
        {{4, 13, 11, 12}, 1000, {{LegR, kL, {-25, 25, -25}}, {LegL, kL, {25, -25, 25}}, {ShinR, kL, {0, 20, 0}},
              {ShinL, kL, {20, 0, 20}}, {ArmR, kL, {20, -20, 20}}, {ArmL, kL, {-20, 20, -20}}, {Cape, kL, {15, 20, 15}}}},
        {{5, 143}, 600, {{Waist, kL, {12, 12}}, {LegR, kL, {-50, 35, -50}}, {LegL, kL, {35, -50, 35}},
              {ShinR, kL, {10, 70, 10}}, {ShinL, kL, {70, 10, 70}}, {ArmR, kL, {40, -40, 40}},
              {ArmL, kL, {-40, 40, -40}}, {ForearmR, kL, {-70, -70}}, {ForearmL, kL, {-70, -70}},
              {Cape, kL, {45, 55, 45}}}},
        {{8, 9, 24, 30, 36}, 600, {{Waist, kL, {0, -25, 0}}, {Head, kL, {0, -20, 0}}, {ArmR, kL, {0, -70, 0}}, {ArmL, kL, {0, -90, 0}}, {ForearmL, kL, {0, -60, 0}}}},
        {{17, 18, 16, 57}, 1000, {{ArmR, kL, {-60, -170, -40, -60}}, {ForearmR, kL, {-30, -60, 0, -30}}, {Waist, kU, {0, -20, 25, 0}}}},
        {{25, 26, 27, 56}, 2000, {{ArmR, kL, {-40, -35, -40}}, {ForearmR, kL, {-50, -50}}, {ArmL, kL, {-40, -45, -40}},
              {ForearmL, kL, {-60, -60}}, {LegR, kL, {10, 10}}, {LegL, kL, {-15, -15}}}},
        {{31, 51, 52, 124, 125}, 2000, {{ArmR, kL, {-80, -90, -80}}, {ArmL, kL, {-80, -70, -80}}, {ForearmR, kL, {-20, -20}}, {ForearmL, kL, {-20, -20}}}},
        {{32, 53, 54}, 1000, {{ArmR, kL, {-90, -170, -90}}, {ArmL, kL, {-90, -170, -90}}, {Waist, kL, {0, -10, 10}}}},
        {{37, 38, 39, 40}, 800, {{LegR, kL, {-50, -40}}, {ShinR, kL, {70, 60}}, {LegL, kL, {10, 20}}, {ShinL, kL, {30, 20}},
              {ArmR, kF, {-70, -60}}, {ArmL, kF, {70, 60}}, {Cape, kL, {70, 80}}}},
        {{41}, 2000, {{ArmR, kF, {-60, -80, -60}}, {ArmL, kF, {60, 80, 60}}, {LegR, kL, {-15, 15, -15}}, {LegL, kL, {15, -15, 15}}}},
        {{42, 43, 44, 45}, 1200, {{Root, kL, {75, 75}}, {ArmR, kL, {-170, -60, -170}}, {ArmL, kL, {-60, -170, -60}},
              {LegR, kL, {-15, 15, -15}}, {LegL, kL, {15, -15, 15}}, {Head, kL, {-50, -50}}}, 0.4f},
        {{50, 188}, 1000, {{Waist, kL, {60, 65, 60}}, {ArmR, kL, {-60, -80, -60}}, {LegR, kL, {-60, -60}}, {ShinR, kL, {90, 90}}, {ShinL, kL, {40, 40}}}, 0.35f},
        {{67}, 1200, {{ArmR, kF, {-150, -150}}, {ForearmR, kF, {-20, 40, -20}}}},
        {{69}, 1600, {{Root, kU, {0, 90, 180, 270, 360}}, {ArmR, kF, {-150, -90, -150}}, {ArmL, kF, {90, 150, 90}}, {LegR, kL, {-30, 0, -30}}}},
        {{89, 90}, 1000, {{ArmR, kL, {-40, 40, -40}}, {ForearmR, kL, {-60, -90, -60}}}},
        {{91}, 2000, {{LegR, kF, {-40, -40}}, {LegL, kF, {40, 40}}, {ShinR, kF, {30, 30}}, {ShinL, kF, {-30, -30}},
              {ArmR, kL, {-45, -40, -45}}, {ArmL, kL, {-45, -40, -45}}, {Cape, kL, {30, 35, 30}}}, 0.9f},
        {{96, 97, 98}, 1000, {{LegR, kL, {-90, -90}}, {LegL, kL, {-80, -80}}, {ShinR, kL, {15, 15}}, {Waist, kL, {-8, -8}}, {Cape, kL, {20, 20}}}, 0.75f},
        {{119, 120}, 1200, {{Waist, kL, {40, 45, 40}}, {LegR, kL, {-50, -10, -50}}, {LegL, kL, {-10, -50, -10}}, {ShinR, kL, {60, 40, 60}}, {ShinL, kL, {40, 60, 40}}}, 0.25f},
    };
    return all;
}

void addMovements(Model& body) {
    body.sequences.clear();
    for (const Movement& m : movements()) {
        for (const uint16_t id : m.ids) {
            body.sequences.push_back({id, m.ms});
            for (int bone = 0; bone < kBodyBones; ++bone) {
                const auto found = std::ranges::find(m.swings, bone, &Swing::bone);
                body.bones[bone].turn.sequences.push_back(
                    found == m.swings.end() ? swing(m.ms, kUp, {0}) : swing(m.ms, found->axis, found->degrees));
            }
            body.bones[Root].move.sequences.push_back({{0, vec3(0, 0, -m.sink)}});
        }
    }
}

// ── The body ─────────────────────────────────────────────────

Model body(bool woman) {
    enum Texture { Skin, Hair, Extra, Cloak };
    Model m;
    m.textures = {{.type = 1}, {.type = 6}, {.type = 8}, {.type = 2}};
    const float shoulder = woman ? 0.2f : 0.26f, arm = woman ? 0.055f : 0.075f, leg = woman ? 0.085f : 0.1f;
    const float hip = woman ? 0.12f : 0.13f, depth = woman ? 0.12f : 0.14f;
    const float armY = shoulder + arm + 0.01f;

    m.bones.assign(kBodyBones, {});
    const auto bone = [&](BodyBone index, int16_t parent, vec3 pivot, int32_t key = -1) {
        m.bones[index] = {.parent = parent, .pivot = pivot, .key = key};
    };
    enum Key { ShoulderL = 2, ShoulderR = 3, SpineLow = 4, HeadKey = 6 };
    bone(Waist, Root, {0, 0, 0.95f}, SpineLow);
    bone(Head, Waist, {0, 0, 1.52f}, HeadKey);
    bone(ArmR, Waist, {0, -armY, 1.45f}, ShoulderR);
    bone(ForearmR, ArmR, {0, -armY, 1.17f});
    bone(ArmL, Waist, {0, armY, 1.45f}, ShoulderL);
    bone(ForearmL, ArmL, {0, armY, 1.17f});
    bone(LegR, Root, {0, -hip, 0.93f});
    bone(ShinR, LegR, {0, -hip, 0.5f});
    bone(LegL, Root, {0, hip, 0.93f});
    bone(ShinL, LegL, {0, hip, 0.5f});
    bone(Cape, Waist, {-depth, 0, 1.45f});
    addMovements(m);

    const auto part = [&](uint16_t geoset, int texture = Skin, uint16_t flags = 0) -> Mesh& {
        m.surfaces.push_back({.texture = texture, .flags = flags, .geoset = geoset});
        return m.mesh.part(int(m.surfaces.size()) - 1);
    };
    // The same on both sides, y being how far out its middle is.
    const auto pair = [&](Mesh& mesh, BodyBone right, BodyBone left, float y, float half, float from, float to,
                          Region region, float flare = 0.0f, float ahead = 0.0f) {
        for (const float side : {-1.0f, 1.0f}) {
            mesh.bone(side < 0 ? right : left);
            limb(mesh, {-half, side * y - half, from}, {half + ahead, side * y + half, to}, region, flare);
        }
    };

    Mesh& mesh = part(0);
    mesh.bone(Waist);
    limb(mesh, {-depth, -shoulder, 0.93f}, {depth, shoulder, 1.5f}, kTorso);
    mesh.bone(Head);
    limb(mesh, {-0.06f, -0.06f, 1.48f}, {0.06f, 0.06f, 1.56f}, kArmUpper);
    limb(mesh, {-0.13f, -0.12f, 1.54f}, {0.13f, 0.12f, 1.85f}, kFace);
    pair(mesh, ArmR, ArmL, armY, arm, 1.15f, 1.48f, kArmUpper);
    pair(mesh, LegR, LegL, hip, leg, 0.48f, 0.95f, kLegUpper);

    // Bald, short and long, and what goes with a beard.
    const auto cap = [](Mesh& on, float grow, float back) {
        on.bone(Head).box({-0.13f - grow, -0.12f - grow, 1.84f}, {0.13f + grow, 0.12f + grow, 1.87f + grow}, 0.3f);
        if (back > 0) on.box({-0.13f - grow, -0.12f - grow, 1.85f - back}, {-0.02f, 0.12f + grow, 1.85f}, 0.3f);
    };
    cap(part(1), 0, 0);
    cap(part(2, Hair), 0.02f, 0.2f);
    cap(part(3, Hair), 0.03f, 0.55f);
    // Without a first one the client would give everybody the second.
    for (const uint16_t none : {101, 201}) part(none).bone(Head).box({0, 0, 1.6f}, {0.01f, 0.01f, 1.61f});
    part(102, Hair).bone(Head).box({0.05f, -0.1f, 1.45f}, {0.17f, 0.1f, 1.59f}, 0.3f);
    part(202, Hair).box({0.1f, -0.06f, 1.65f}, {0.15f, 0.06f, 1.68f}, 0.3f);
    part(302, Hair).box({0, -0.13f, 1.58f}, {0.06f, -0.1f, 1.8f}, 0.3f).box({0, 0.1f, 1.58f}, {0.06f, 0.13f, 1.8f}, 0.3f);
    part(702, Extra).box({-0.02f, -0.16f, 1.66f}, {0.03f, -0.12f, 1.74f}, 1).box({-0.02f, 0.12f, 1.66f}, {0.03f, 0.16f, 1.74f}, 1);

    // Bare, and with something on.
    const auto forearms = [&](uint16_t geoset, float grow) {
        Mesh& on = part(geoset);
        pair(on, ForearmR, ForearmL, armY, arm * 0.9f + grow, 0.9f, 1.17f, kArmLower, grow / 2);
        pair(on, ForearmR, ForearmL, armY, arm * 0.8f + grow, 0.78f, 0.9f, kHand);
    };
    forearms(401, 0);
    forearms(402, 0.025f);
    const auto shins = [&](uint16_t geoset, float grow) {
        Mesh& on = part(geoset);
        pair(on, ShinR, ShinL, hip, leg * 0.85f + grow, 0.08f, 0.5f, kLegLower);
        pair(on, ShinR, ShinL, hip, leg * 0.8f + grow, 0, 0.09f, kFoot, 0, 0.12f);
    };
    shins(501, 0);
    shins(502, 0.025f);
    pair(part(802), ArmR, ArmL, armY, arm + 0.015f, 1.12f, 1.3f, kArmUpper, 0.04f);
    Mesh& robe = part(1302).bone(Root);
    limb(robe, {-depth, -shoulder, 0.1f}, {depth, shoulder, 0.95f}, kLeg, 0.15f);
    part(1502, Cloak, Model::TwoSided).bone(Cape).quad({-depth - 0.1f, shoulder + 0.1f, 0.25f}, {-depth - 0.1f, -shoulder - 0.1f, 0.25f},
                                                       {-depth - 0.02f, -shoulder, 1.48f}, {-depth - 0.02f, shoulder, 1.48f});

    m.attachments = {{0, ForearmL, {0, armY + arm, 1.0f}}, {1, ForearmR, {0.03f, -armY, 0.83f}},
                     {2, ForearmL, {0.03f, armY, 0.83f}},  {4, ForearmL, {0, armY, 1.17f}},
                     {5, ArmR, {0, -armY, 1.48f}},         {6, ArmL, {0, armY, 1.48f}},
                     {11, Head, {0, 0, 1.7f}},             {12, Waist, {-depth - 0.05f, 0, 1.3f}},
                     {19, Root, {0, 0, 0}},                {28, Waist, {-depth - 0.05f, 0, 1.2f}},
                     {32, Waist, {0, shoulder, 0.95f}},    {33, Waist, {0, -shoulder, 0.95f}}};
    return m;
}

// ── What there is to wear ────────────────────────────────────

/// Items paint over these, in the order of their columns in the table.
constexpr std::array<std::pair<const char*, vec2>, 8> kPaint = {{
    {"ArmUpperTexture", {128, 64}}, {"ArmLowerTexture", {128, 64}}, {"HandTexture", {128, 32}},
    {"TorsoUpperTexture", {128, 64}}, {"TorsoLowerTexture", {128, 32}}, {"LegUpperTexture", {128, 64}},
    {"LegLowerTexture", {128, 64}}, {"FootTexture", {128, 32}}}};
enum Painted : uint32_t { ArmU = 1, ArmLo = 2, Hands = 4, TorsoU = 8, TorsoLo = 16, LegU = 32, LegLo = 64, Feet = 128 };

struct Item {
    std::string name;
    uint32_t paints = 0;
    vec3 colour{0};
    uint32_t part = 0, robe = 0;   ///< which of the body's parts it swaps, after the bare one
    std::string leftModel, rightModel, leftTexture, rightTexture;
    uint32_t hides = 2;            ///< HelmetGeosetVisData row
    bool thin = false;             ///< what is under it shines through
};

/// ItemDisplayInfo by row, from 1.
std::vector<Item> items() {
    return {
        {.name = "Plate", .paints = ArmU | TorsoU | TorsoLo, .colour = {150, 160, 185}, .part = 1},
        {.name = "Robe", .paints = ArmU | ArmLo | TorsoU | TorsoLo | LegU | LegLo, .colour = {95, 60, 160}, .part = 1, .robe = 1},
        {.name = "Trousers", .paints = LegU | LegLo, .colour = {110, 85, 55}},
        {.name = "Boots", .paints = LegLo | Feet, .colour = {80, 50, 35}, .part = 1},
        {.name = "Gloves", .paints = ArmLo | Hands, .colour = {190, 60, 50}, .part = 1},
        {.name = "Belt", .paints = TorsoLo, .colour = {220, 180, 60}},
        {.name = "Cape", .part = 1, .leftTexture = "FakeCape"},
        {.name = "Tabard", .paints = TorsoU | TorsoLo, .colour = {240, 240, 235}, .thin = true},
        {.name = "Helm", .leftModel = "FakeHelm.mdx", .leftTexture = "FakeMetal", .hides = 1},
        {.name = "Crown", .leftModel = "FakeCrown.mdx", .leftTexture = "FakeGold"},
        {.name = "Shoulders", .leftModel = "LFakeShoulder.mdx", .rightModel = "RFakeShoulder.mdx", .leftTexture = "FakeGold", .rightTexture = "FakeMetal"},
        {.name = "Sword", .leftModel = "FakeSword.mdx", .leftTexture = "FakeBlade"},
        {.name = "Shield", .leftModel = "FakeShield.mdx", .leftTexture = "FakeCrest"},
        {.name = "Staff", .leftModel = "FakeStaff.mdx", .leftTexture = "FakeBlade"},
        {.name = "Shirt", .paints = ArmU | ArmLo | TorsoU, .colour = {70, 150, 90}},
        {.name = "Bracers", .paints = ArmLo, .colour = {200, 200, 210}},
    };
}

void addClothes(DataFolder& data) {
    const std::string parts = "Item\\ObjectComponents\\";
    const auto add = [&](const std::string& name, auto colour) {
        data.add(parts + name + ".blp", textureFile(paint(64, 64, colour), TextureFormat::Dxt5));
    };
    const auto metal = [](vec3 colour) {
        return [=](int x, int y) { return shade(colour, 0.7f + 0.3f * float((x + y) % 32) / 32.0f); };
    };
    const auto crest = [](int x, int y) {
        const bool cross = std::abs(x - 32) < 7 || std::abs(y - 26) < 7;
        return cross ? shade({240, 200, 60}, 1) : shade({150, 40, 45}, 1);
    };
    add("Cape\\FakeCape", crest);
    add("Shield\\FakeCrest", crest);
    add("Weapon\\FakeBlade", metal({200, 215, 240}));
    for (const char* folder : {"Head\\", "Shoulder\\"}) {
        add(folder + std::string("FakeMetal"), metal({150, 160, 185}));
        add(folder + std::string("FakeGold"), metal({240, 200, 70}));
    }

    for (const Item& item : items()) {
        for (size_t i = 0; i < kPaint.size(); ++i) {
            if (!(item.paints & 1u << i)) continue;
            // Seams at the edges, buttons down the front, a pink patch that
            // means a hole, and one that is cut differently for a woman.
            const auto cloth = [&](vec3 colour) {
                return [=, thin = item.thin](int x, int y) {
                    if (y < 3 || y >= int(kPaint[i].second.y) - 3) return shade(colour, 0.5f);
                    if (std::abs(x - 16) < 2 && y % 12 < 4) return shade({250, 230, 150}, 1);
                    if (std::abs(x - 84) < 6 && std::abs(y - 14) < 6) return shade({255, 0, 255}, 1);
                    return shade(colour, x % 32 < 2 ? 0.75f : 1.0f, thin ? 0.6f : 1.0f);
                };
            };
            const std::string file = std::string("Item\\TextureComponents\\") + kPaint[i].first + "\\Fake" + item.name;
            const auto [width, height] = std::pair(int(kPaint[i].second.x), int(kPaint[i].second.y));
            if (item.name == "Shirt") {
                data.add(file + "_M.blp", textureFile(paint(width, height, cloth(item.colour)), TextureFormat::Dxt5));
                data.add(file + "_F.blp", textureFile(paint(width, height, cloth({200, 110, 150})), TextureFormat::Dxt5));
            } else {
                data.add(file + "_U.blp", textureFile(paint(width, height, cloth(item.colour)), TextureFormat::Dxt5));
            }
        }
    }

    // Things to hold: the first texture is their own, the second the item's.
    Model thing;
    thing.textures = {{"World\\Fake\\Wood.blp"}, {.type = 2}};
    thing.surfaces = {{.texture = 0}, {.texture = 1}};
    thing.attachments = {{.id = 0, .at = {0.55f, 0, 0}}};  // where an enchanted sword glows
    const auto addThing = [&](const std::string& name, auto shape) {
        Model m = thing;
        shape(m.mesh);
        addModel(data, parts + name + ".m2", m);
    };
    addThing("Weapon\\FakeSword", [](Mesh& mesh) {
        mesh.part(0).box({-0.12f, -0.02f, -0.02f}, {0.08f, 0.02f, 0.02f}, 0.3f).box({0.08f, -0.03f, -0.12f}, {0.11f, 0.03f, 0.12f}, 0.3f);
        mesh.part(1).box({0.11f, -0.012f, -0.05f}, {1.0f, 0.012f, 0.05f}, 0.5f);
    });
    addThing("Weapon\\FakeStaff", [](Mesh& mesh) {
        mesh.part(0).box({-0.03f, -0.03f, -0.8f}, {0.03f, 0.03f, 1.1f}, 0.5f);
        mesh.part(1).ball({0, 0, 1.2f}, 0.13f);
    });
    addThing("Shield\\FakeShield", [](Mesh& mesh) {
        mesh.part(0).box({-0.3f, 0, -0.35f}, {0.3f, 0.04f, 0.35f}, 0.5f);
        mesh.part(1).quad({0.28f, 0.05f, -0.33f}, {-0.28f, 0.05f, -0.33f}, {-0.28f, 0.05f, 0.33f}, {0.28f, 0.05f, 0.33f});
    });
    // One that fits every head, and one made for men and for women.
    addThing("Head\\FakeCrown", [](Mesh& mesh) { mesh.part(1).cone({0, 0, 0.12f}, 0.12f, 0.17f, 0.22f); });
    const auto helm = [](float horns) {
        return [=](Mesh& mesh) {
            mesh.part(1).box({-0.16f, -0.15f, -0.05f}, {0.1f, 0.15f, 0.2f}, 0.5f).box({0.1f, -0.15f, 0.05f}, {0.16f, 0.15f, 0.2f}, 0.5f);
            mesh.part(0).box({-0.03f, -0.15f - horns, 0.1f}, {0.03f, -0.15f, 0.16f}, 0.3f).box({-0.03f, 0.15f, 0.1f}, {0.03f, 0.15f + horns, 0.16f}, 0.3f);
        };
    };
    addThing("Head\\FakeHelm_HuM", helm(0.2f));
    addThing("Head\\FakeHelm_HuF", helm(0.05f));
    addThing("Shoulder\\LFakeShoulder", [](Mesh& mesh) { mesh.part(1).ball({0, 0, 0}, 0.15f, false, 6); });
    addThing("Shoulder\\RFakeShoulder", [](Mesh& mesh) { mesh.part(1).box({-0.13f, -0.13f, -0.08f}, {0.13f, 0.13f, 0.1f}, 0.5f); });
}

// ── Tables ───────────────────────────────────────────────────

void addPeopleTables(DataFolder& data) {
    std::vector<Row> looks, scalps, beards;
    for (uint32_t sex = 0; sex < 2; ++sex) {
        enum Section { SkinRow, FaceRow, BeardRow, HairRow, UnderwearRow };
        const std::string folder = std::string("Character\\Human\\") + (sex ? "Female\\HumanFemale" : "Male\\HumanMale");
        const auto look = [&](Section section, uint32_t kind, uint32_t colour, std::string a, std::string b = "", std::string c = "") {
            looks.push_back({uint32_t(looks.size() + 1), 1, sex, section, kind, colour, std::move(a), std::move(b), std::move(c), 0});
        };
        for (uint32_t tone = 0; tone < 2; ++tone) {
            const std::string number = "00_0" + std::to_string(tone) + ".blp";
            look(SkinRow, 0, tone, folder + "Skin" + number, folder + "Skin00_00_Extra.blp");
            look(FaceRow, 0, tone, folder + "FaceLower" + number, folder + "FaceUpper" + number);
            look(UnderwearRow, 0, tone, folder + "NakedPelvisSkin" + number, sex ? folder + "NakedTorsoSkin" + number : "");
        }
        for (uint32_t style = 0; style < 3; ++style) {
            scalps.push_back({uint32_t(scalps.size() + 1), 1, sex, style, style + 1, 0});
            for (uint32_t colour = 0; colour < 2; ++colour) {
                look(HairRow, style, colour, "Character\\Human\\Hair00_0" + std::to_string(colour) + ".blp");
            }
        }
        beards.push_back({1, sex, 0, 0, 0, 0, 1, 1, 1});
        beards.push_back({1, sex, 1, 0, 0, 0, 2, 2, 2});
    }
    addTable(data, "CharSections", looks);
    addTable(data, "CharHairGeosets", scalps);
    addTable(data, "CharacterFacialHairStyles", beards);

    std::vector<Row> displays;
    for (const Item& item : items()) {
        Row row{uint32_t(displays.size() + 1), item.leftModel, item.rightModel, item.leftTexture, item.rightTexture, "", "",
                item.part, 0, item.robe, 0, 0, 0, item.hides, item.hides};
        for (size_t i = 0; i < kPaint.size(); ++i) row.push_back(item.paints & 1u << i ? "Fake" + item.name : "");
        row.insert(row.end(), {0, 0});
        displays.push_back(std::move(row));
    }
    addTable(data, "ItemDisplayInfo", displays);
    addTable(data, "HelmetGeosetVisData", {{1, 0xffffffffu, 0, 0, 0, 0, 0, 0}, {2, 0}});

    // Two whom the world's own people are made of: one the client dresses, by
    // slot, and one whose clothes come painted on the skin.
    const auto dressed = [](uint32_t id, uint32_t sex, std::initializer_list<uint32_t> worn, const char* baked) {
        Row row{id, 1, sex, 0, 0, 2, sex, 0};
        row.insert(row.end(), worn.begin(), worn.end());
        row.insert(row.end(), {0, baked});
        return row;
    };
    enum { None, Plate, Robe, Trousers, Boots, Gloves, Belt, Cape, Tabard, Helm, Crown, Shoulders, Shirt = 15, Bracers };
    addTable(data, "CreatureDisplayInfoExtra",
        {dressed(1, 0, {Helm, Shoulders, Shirt, Plate, Belt, Trousers, Boots, Bracers, Gloves, Tabard, Cape}, ""),
         dressed(2, 1, {None, None, None, Robe, None, None, None, None, None, None, None}, "FakeBaked.blp")});
}

} // namespace

void addPeople(DataFolder& data) {
    addSkins(data);
    addModel(data, "Character\\Human\\Male\\HumanMale.m2", body(false));
    addModel(data, "Character\\Human\\Female\\HumanFemale.m2", body(true));
    addClothes(data);
    addPeopleTables(data);
}

} // namespace wowee::test
