#include "fake_interface.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace wowee::test {

namespace {

using glm::vec2;
using glm::vec3;

using Height = std::function<float(float, float)>;

/// A system message says which page to show.
constexpr const char* kLua = R"lua(
UIParent = CreateFrame("Frame", "UIParent")
UIParent:SetAllPoints()

local function box(page, kind, name, x, y, width, height)
    local back = CreateFrame("Frame", nil, page)
    back:SetPoint("TOPLEFT", UIParent, "TOPLEFT", x, -y)
    back:SetWidth(width)
    back:SetHeight(height)
    local colour = back:CreateTexture(nil, "BACKGROUND")
    colour:SetAllPoints()
    colour:SetTexture(0.25, 0.3, 0.4)
    local frame = CreateFrame(kind, name, back)
    frame:SetAllPoints()
    return frame
end

local function portrait(page, name, unit, x)
    local texture = box(page, "Frame", nil, x, 40, 160, 160):CreateTexture(name, "ARTWORK")
    texture:SetAllPoints()
    SetPortraitTexture(texture, unit)
end

-- The client draws a map of its own where it misses these two.
local pages = {
    units = CreateFrame("Frame", "MinimapCluster", UIParent),
    map = CreateFrame("Frame", "WorldMapFrame", UIParent),
}
for _, page in pairs(pages) do
    page:SetAllPoints()
    page:Hide()
end

-- Opened anew each time, on the map of where the player is.
pages.map:SetScript("OnShow", SetMapToCurrentZone)

portrait(pages.units, "PlayerPortrait", "player", 40)
portrait(pages.units, nil, "target", 220)
box(pages.units, "PlayerModel", "CharacterModelFrame", 40, 230, 300, 480)
box(pages.units, "PlayerModel", "CompanionModelFrame", 360, 230, 400, 300)
__WoweeSetModelCreature(CompanionModelFrame, 2)  -- who it is, the scene tells
local minimap = CreateFrame("Minimap", "Minimap", pages.units)
minimap:SetPoint("TOPRIGHT", UIParent, "TOPRIGHT", -40, -40)
minimap:SetWidth(280)
minimap:SetHeight(280)
box(pages.map, "Frame", "WorldMapDetailFrame", 20, 60, 1002, 668)

local listener = CreateFrame("Frame")
listener:RegisterEvent("CHAT_MSG_SYSTEM")
listener:SetScript("OnEvent", function(_, _, message)
    if not pages[message] then return end
    for _, page in pairs(pages) do page:Hide() end
    pages[message]:Show()
end)
)lua";

Blob plainText(const std::string& text) { return Blob().append(text.data(), text.size()); }

// ── Maps ─────────────────────────────────────────────────────

/// The land from above, with a line every five yards of height.
vec3 mapColour(float height) {
    if (height < 0) return glm::mix(vec3(90, 150, 200), vec3(30, 60, 130), std::min(-height / 14, 1.0f));
    const vec3 ground = height < 4 ? vec3(215, 195, 140) : height < 32 ? vec3(110, 160, 80) : vec3(140, 135, 130);
    return ground * (std::fmod(height, 5.0f) < 0.6f ? 0.7f : 1.0f);
}

void addMinimap(DataFolder& data, const Height& landHeight) {
    constexpr int kPixels = 128;
    std::string names = "dir: Azeroth\r\n";
    for (int column = 30; column <= 32; ++column) {
        for (int row = 30; row <= 32; ++row) {
            const std::string tile = std::to_string(column) + "_" + std::to_string(row);
            names += "Azeroth\\map" + tile + ".blp\tfake" + tile + ".blp\r\n";
            data.add("Textures\\Minimap\\fake" + tile + ".blp", textureFile(paint(kPixels, kPixels, [&](int px, int py) {
                const float x = (32.0f - float(row) - (float(py) + 0.5f) / kPixels) * kTileYards;
                const float y = (32.0f - float(column) - (float(px) + 0.5f) / kPixels) * kTileYards;
                return shade(mapColour(landHeight(x, y)), 1);
            }), TextureFormat::Dxt1));
        }
    }
    data.add("Textures\\Minimap\\md5translate.trs", plainText(names));
}

/// Twelve pictures, four to a row, of which the last ones are not seen whole.
/// `colour` goes by where in the visible part it is, 0 to 1 across and down.
void addMapPictures(DataFolder& data, const std::string& name, const std::function<vec3(vec2)>& colour) {
    constexpr int kPixels = 64;
    const vec2 visible = vec2(1002, 668) / 256.0f;
    for (int i = 0; i < 12; ++i) {
        data.add("Interface\\WorldMap\\" + name + "\\" + name + std::to_string(i + 1) + ".blp",
                 textureFile(paint(kPixels, kPixels, [&](int px, int py) {
                     return shade(colour((vec2(i % 4, i / 4) + (vec2(px, py) + 0.5f) / float(kPixels)) / visible), 1);
                 }), TextureFormat::Dxt1));
    }
}

/// What a map shows, in yards.
struct Area {
    float west, east, north, south;
    [[nodiscard]] vec2 at(vec2 place) const {
        return {glm::mix(north, south, place.y), glm::mix(west, east, place.x)};
    }
};

void addWorldMap(DataFolder& data, const Height& landHeight) {
    constexpr Area kContinent{1200, -600, 1000, -200}, kVillage{560, 110, 420, 120}, kCorner{230, -70, 533, 333};
    const auto land = [&](const Area& area) {
        return [&landHeight, area](vec2 place) {
            const vec2 at = area.at(place);
            return mapColour(landHeight(at.x, at.y));
        };
    };
    const auto disc = [](vec2 place, vec2 middle, vec2 size) {
        return glm::length((place - middle) / size) < 1.0f;
    };
    addMapPictures(data, "Azeroth", land(kContinent));
    addMapPictures(data, "FakeVillage", land(kVillage));
    addMapPictures(data, "FakeCorner", land(kCorner));
    addMapPictures(data, "World", [&](vec2 p) {
        const bool here = disc(p, {0.83f, 0.53f}, {0.12f, 0.36f}), there = disc(p, {0.22f, 0.56f}, {0.12f, 0.36f});
        return here ? vec3(110, 160, 80) : there ? vec3(190, 140, 90) : vec3(50, 90, 150);
    });
    addMapPictures(data, "Cosmic", [&](vec2 p) {
        const bool here = disc(p, {0.775f, 0.656f}, {0.17f, 0.255f}), there = disc(p, {0.274f, 0.374f}, {0.15f, 0.225f});
        return here ? vec3(80, 140, 190) : there ? vec3(190, 90, 60) : vec3(20, 15, 40);
    });
    // Lights up on the continent's map under the mouse, and shows on the
    // village's once somebody has been there.
    data.add("Interface\\WorldMap\\FakeVillage\\FakeVillageHighlight.blp", textureFile(paint(128, 64, [](int x, int y) {
        const bool edge = std::min({x, 127 - x, y, 63 - y}) < 4;
        return shade({255, 220, 100}, edge ? 1.0f : 0.3f);
    }), TextureFormat::Dxt1));
    data.add("Interface\\WorldMap\\FakeVillage\\FakePond1.blp", textureFile(paint(128, 128, [](int x, int y) {
        const float out = glm::length(vec2(float(x) - 63.5f, float(y) - 63.5f)) / 64.0f;
        return shade(out < 0.6f ? vec3(80, 140, 190) : vec3(225, 205, 150), 1, out < 0.9f ? 1.0f : 0.0f);
    }), TextureFormat::Dxt5));

    const auto zone = [](uint32_t id, uint32_t area, const char* name, const Area& a) {
        return Row{id, 0, area, name, a.west, a.east, a.north, a.south, 0, 0, 0};
    };
    addTable(data, "WorldMapArea", {zone(1, 0, "Azeroth", kContinent), zone(2, 1, "FakeVillage", kVillage),
                                    zone(3, 2, "FakeCorner", kCorner)});
    // Around the pond, 256 wide and high: where it is on the map, and where
    // the mouse finds it.
    addTable(data, "WorldMapOverlay", {{1, 2, 3, 0, 0, 0, 0, 0, "FakePond", 256, 256, 650, 70, 70, 650, 326, 906}});
    // Nine pictures for the states a place can be in, then where it is.
    const auto place = [](uint32_t id, uint32_t icon, float x, float y, const char* name) {
        return Row{id, 0, icon, 0, 0, 0, 0, 0, 0, 0, 0, 0, x, y, 0.0f, 0, name};
    };
    addTable(data, "AreaPOI", {place(1, 4, 270, 270, "Fake Village"), place(2, 6, 150, 420, "Fake Models")});
    // Which zone the mouse is over on the map of the continent.
    Blob grid;
    for (int row = 0; row < 128; ++row) {
        for (int column = 0; column < 128; ++column) {
            const vec2 at = kContinent.at((vec2(column, row) + 0.5f) / 128.0f);
            const auto within = [&](const Area& a) {
                return at.x < a.north && at.x > a.south && at.y < a.west && at.y > a.east;
            };
            grid.put(uint32_t(within(kVillage) ? 1 : within(kCorner) ? 2 : 0));
        }
    }
    data.add("Interface\\WorldMap\\azeroth.zmp", grid);
}

} // namespace

void addInterface(DataFolder& data, const Height& landHeight) {
    data.add("Interface\\FrameXML\\FrameXML.toc", plainText("## Interface: 30300\nFake.lua\n"));
    data.add("Interface\\FrameXML\\Fake.lua", plainText(kLua));
    addMinimap(data, landHeight);
    addWorldMap(data, landHeight);
}

} // namespace wowee::test
