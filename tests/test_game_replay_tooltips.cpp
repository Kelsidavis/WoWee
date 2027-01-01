// What an item's tooltip says of its gems and stats (#259). See game_replay.hpp.
//
// The two tables a gem is looked up in are written here, as small as they can be,
// so that the test needs none of the game's data.
#include <catch_amalgamated.hpp>

#include "game_replay.hpp"

#include "addons/lua_engine.hpp"
#include "pipeline/asset_manager.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

using replay::Session;

namespace {

constexpr uint32_t kBracers = 50651, kYellowGem = 40160, kBlueGem = 40119;
constexpr uint32_t kYellowGives = 3600, kBlueGives = 3601, kBonus = 3602;
constexpr uint32_t kRed = 2, kYellow = 4, kBlue = 8;
constexpr uint64_t kItemGuid = 0x4000000000000123ull;

/// A DBC of numbers, with one text column where `textField` says.
std::string dbc(uint32_t fields, uint32_t textField,
                const std::vector<std::pair<std::vector<std::pair<uint32_t, uint32_t>>, std::string>>& rows) {
    std::string strings(1, '\0'), records;
    const auto put = [](std::string& out, uint32_t v) {
        for (int i = 0; i < 4; ++i) out += static_cast<char>(v >> (8 * i));
    };
    for (const auto& [values, text] : rows) {
        std::vector<uint32_t> row(fields, 0);
        for (const auto& [field, value] : values) row[field] = value;
        if (!text.empty()) {
            row[textField] = static_cast<uint32_t>(strings.size());
            strings += text + '\0';
        }
        for (const uint32_t v : row) put(records, v);
    }
    std::string out = "WDBC";
    put(out, static_cast<uint32_t>(rows.size()));
    put(out, fields);
    put(out, fields * 4);
    put(out, static_cast<uint32_t>(strings.size()));
    return out + records + strings;
}

class GameTables {
public:
    GameTables() {
        static int made = 0;
        dir_ = std::filesystem::temp_directory_path() /
               ("wowee_tooltips_" + std::to_string(Catch::getSeed()) + "_" + std::to_string(++made));
        std::filesystem::create_directories(dir_);
        // ID, name and the gem it came out of.
        write("enchants.dbc", dbc(38, 14, {{{{0, kYellowGives}, {33, kYellowGem}}, "+10 Dodge Rating"},
                                           {{{0, kBlueGives}, {33, kBlueGem}}, "+30 Stamina"},
                                           {{{0, kBonus}}, "+5 Spell Power"}}));
        // ID, enchantment, two limits and the colours it matches.
        write("gems.dbc", dbc(5, 0, {{{{0, 1}, {1, kYellowGives}, {4, kRed | kYellow}}, ""},
                                     {{{0, 2}, {1, kBlueGives}, {4, kBlue}}, ""}}));
        write("manifest.json",
              R"({"version":1,"basePath":".","entries":{)"
              R"("dbfilesclient\\spellitemenchantment.dbc":{"p":"enchants.dbc","s":1,"h":"0"},)"
              R"("dbfilesclient\\gemproperties.dbc":{"p":"gems.dbc","s":1,"h":"0"}}})");
        REQUIRE(assets.initialize(dir_.string()));
    }
    ~GameTables() {
        std::error_code ignored;
        std::filesystem::remove_all(dir_, ignored);
    }
    GameTables(const GameTables&) = delete;
    GameTables& operator=(const GameTables&) = delete;

    wowee::pipeline::AssetManager assets;

private:
    void write(const char* name, const std::string& bytes) const {
        std::ofstream(dir_ / name, std::ios::binary) << bytes;
    }
    std::filesystem::path dir_;
};

/// A player whose client knows a pair of bracers and two gems.
struct Tooltips {
    Tooltips() {
        wowee::game::GameHandlerTestAccess::setAssets(s.handler(), &tables.assets);
        auto& bracers = learn(kBracers, "Bracers");
        bracers.inventoryType = 9;
        bracers.stamina = 69;
        bracers.socketColor = {kYellow, 0, 0};
        bracers.socketBonus = kBonus;
        bracers.extraStats = {{45, 97}, {32, 65}, {35, 40}};
        learn(kYellowGem, "Ametrine").gemProperties = 1;
        learn(kBlueGem, "Zircon").gemProperties = 2;
        REQUIRE(lua.initialize());
        lua.setGameHandler(&s.handler());
        // As globalstrings.lua has them.
        run("ITEM_MOD_SPELL_POWER = 'Increases spell power by %d.' "
            "ITEM_MOD_CRIT_RATING = 'Improves critical strike rating by %d.' "
            "ITEM_MOD_RESILIENCE_RATING = 'Improves your resilience rating by %d.' "
            "Tip = CreateFrame('GameTooltip', 'Tip', UIParent)");
    }

    wowee::game::ItemQueryResponseData& learn(uint32_t id, const char* name) {
        auto& item = s.handler().itemInfoCacheRef()[id];
        item.entry = id;
        item.name = name;
        item.quality = 4;
        item.valid = true;
        return item;
    }
    void run(const std::string& code) {
        const bool ok = lua.executeString(code);
        INFO(lua.lastError());
        REQUIRE(ok);
    }

    struct Line {
        std::string text;
        std::array<float, 3> color;
    };
    /// What is on the tooltip after `fill`.
    std::vector<Line> shown(const std::string& fill) {
        run("Tip:ClearLines() " + fill);
        std::vector<Line> lines;
        const auto* tip = lua.widgets().findByName("Tip");
        REQUIRE(tip);
        for (const auto& l : tip->tooltipLines) lines.push_back({l.left, {l.lc[0], l.lc[1], l.lc[2]}});
        return lines;
    }
    /// The line that holds `text`; fails without one.
    static const Line& line(const std::vector<Line>& lines, const std::string& text) {
        for (const Line& l : lines) if (l.text.find(text) != std::string::npos) return l;
        std::string all;
        for (const Line& l : lines) all += l.text + "\n";
        FAIL("no \"" << text << "\" in:\n" << all);
        return lines.front();
    }
    static bool has(const std::vector<Line>& lines, const std::string& text) {
        return std::ranges::any_of(lines, [&](const Line& l) { return l.text.find(text) != std::string::npos; });
    }

    GameTables tables;
    Session s;
    wowee::addons::LuaEngine lua;
};

constexpr std::array<float, 3> kGreen{0, 1, 0}, kWhite{1, 1, 1}, kGrey{0.5f, 0.5f, 0.5f};

std::string link(uint32_t gem) {
    return "Tip:SetHyperlink('item:" + std::to_string(kBracers) + ":0:" + std::to_string(gem) + ":0:0:0:0:0:80')";
}

}  // namespace

TEST_CASE("an empty socket is shown as one", "[replay][tooltip]") {
    Tooltips t;
    const auto lines = t.shown("Tip:SetHyperlink('item:" + std::to_string(kBracers) + "')");
    CHECK(t.line(lines, "Yellow Socket").color == kGrey);
    CHECK(t.line(lines, "UI-EmptySocket-Yellow").color == kGrey);
    CHECK(t.line(lines, "Socket Bonus: +5 Spell Power").color == kGrey);
}

TEST_CASE("a gem takes its socket's place, and earns the bonus if it fits", "[replay][tooltip]") {
    Tooltips t;
    const auto fits = t.shown(link(kYellowGives));
    CHECK(t.line(fits, "+10 Dodge Rating").color == kWhite);
    CHECK_FALSE(t.has(fits, "Yellow Socket"));
    CHECK(t.line(fits, "Socket Bonus").color == kGreen);

    const auto misfits = t.shown(link(kBlueGives));
    CHECK(t.line(misfits, "+30 Stamina").color == kWhite);
    CHECK(t.line(misfits, "Socket Bonus").color == kGrey);
}

TEST_CASE("the gems of a worn item are the item's own", "[replay][tooltip]") {
    Tooltips t;
    constexpr int kWrist = 9;  // as the interface counts
    t.s.handler().equipSlotGuidsRef()[kWrist - 1] = kItemGuid;
    auto& worn = t.s.handler().onlineItemsRef()[kItemGuid];
    worn.entry = kBracers;
    worn.socketEnchantIds = {kYellowGives, kBlueGives, 0};  // the second in a socket added to it
    const auto lines = t.shown("_WoweePopulateItemTooltip(Tip, " + std::to_string(kBracers) +
                               ", _GetEquippedItemGems(" + std::to_string(kWrist) + "))");
    CHECK(t.line(lines, "+10 Dodge Rating").color == kWhite);
    CHECK(t.line(lines, "+30 Stamina").color == kWhite);
    // A socket without a colour has no part in the bonus.
    CHECK(t.line(lines, "Socket Bonus").color == kGreen);
}

TEST_CASE("a gem's tooltip says what it gives", "[replay][tooltip]") {
    Tooltips t;
    const auto lines = t.shown("Tip:SetHyperlink('item:" + std::to_string(kYellowGem) + "')");
    CHECK(t.line(lines, "+10 Dodge Rating").color == kWhite);
}

TEST_CASE("stats read as the game writes them", "[replay][tooltip]") {
    Tooltips t;
    const auto lines = t.shown("Tip:SetHyperlink('item:" + std::to_string(kBracers) + "')");
    CHECK(t.line(lines, "+69 Stamina").color == kWhite);
    CHECK(t.line(lines, "Equip: Increases spell power by 97.").color == kGreen);
    CHECK(t.line(lines, "Equip: Improves critical strike rating by 65.").color == kGreen);
    // ITEM_MOD 35, once shown as spell power.
    CHECK(t.line(lines, "Equip: Improves your resilience rating by 40.").color == kGreen);
}
