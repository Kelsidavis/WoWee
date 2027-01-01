// The wire indices of the update fields, against an independent oracle.
//
// A field index is a slot number in the update block the server sends. Read
// the wrong slot and nothing fails: you get the value of whatever field sits
// there, which for a guid is usually zero, so the feature reads as "the server
// never sent it" rather than as a mistake.
//
// UNIT_FIELD_TARGET was 6 for WotLK, which is UNIT_FIELD_CHARM. Vanilla and
// TBC have it at 16 and those were right; WotLK inserts UNIT_FIELD_CRITTER
// among the earlier guid fields, which moves TARGET to 18. Unit frames, the
// target-of-target display and combat targeting all read it, and a charm guid
// is almost always zero, so they showed no target at all.
//
// The oracle is AzerothCore's UpdateFields.h, read once and recorded here.
// Comparing our whole table against it found that one field out of 75.
#include <catch_amalgamated.hpp>

#include <fstream>
#include <map>
#include <regex>
#include <sstream>
#include <string>

namespace {

#ifdef WOWEE_SOURCE_DIR
const std::string kRoot = std::string(WOWEE_SOURCE_DIR) + "/";
#else
const std::string kRoot;
#endif

std::map<std::string, int> declaredFields(const std::string& expansion) {
    std::ifstream in(kRoot + "Data/expansions/" + expansion + "/update_fields.json");
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string json = ss.str();
    std::map<std::string, int> out;
    const std::regex pair(R"RX("(\w+)"\s*:\s*(\d+))RX");
    for (std::sregex_iterator it(json.begin(), json.end(), pair), end; it != end; ++it) {
        out[(*it)[1].str()] = std::stoi((*it)[2].str());
    }
    return out;
}

}  // namespace

TEST_CASE("the WotLK field indices are what the server sends", "[update-fields]") {
    // Recorded from AzerothCore's UpdateFields.h. Every one of the 75 fields
    // in the table agreed once UNIT_FIELD_TARGET was corrected; these are the
    // ones whose being wrong would be felt.
    const std::map<std::string, int> oracle = {
        {"OBJECT_FIELD_ENTRY", 3},
        {"OBJECT_FIELD_SCALE_X", 4},
        {"UNIT_FIELD_TARGET_LO", 18},
        {"UNIT_FIELD_TARGET_HI", 19},
        {"UNIT_FIELD_HEALTH", 24},
        {"UNIT_FIELD_MAXHEALTH", 32},
        {"UNIT_FIELD_LEVEL", 54},
        {"UNIT_FIELD_BASE_MANA", 120},
        {"UNIT_FIELD_FACTIONTEMPLATE", 55},
        {"UNIT_FIELD_FLAGS", 59},
        {"UNIT_FIELD_DISPLAYID", 67},
        {"UNIT_FIELD_MOUNTDISPLAYID", 69},
        {"UNIT_FIELD_BYTES_1", 74},
        {"UNIT_FIELD_BYTES_2", 122},
        {"UNIT_NPC_FLAGS", 82},
        {"PLAYER_EXPLORED_ZONES_START", 1041},
        {"PLAYER_QUEST_LOG_START", 158},
        {"PLAYER_SKILL_INFO_START", 636},
    };

    const auto ours = declaredFields("wotlk");
    REQUIRE(ours.size() > 50);
    for (const auto& [name, index] : oracle) {
        INFO(name);
        const auto found = ours.find(name);
        REQUIRE(found != ours.end());
        CHECK(found->second == index);
    }
}

TEST_CASE("the target field moved between vanilla and WotLK",
          "[update-fields]") {
    // The difference that was missed. WotLK inserts UNIT_FIELD_CRITTER among
    // the guid fields before TARGET, so a value correct for one is wrong for
    // the other - and both are plausible slot numbers.
    for (const char* expansion : {"classic", "tbc", "turtle"}) {
        const auto fields = declaredFields(expansion);
        INFO(expansion);
        REQUIRE(fields.count("UNIT_FIELD_TARGET_LO") == 1);
        CHECK(fields.at("UNIT_FIELD_TARGET_LO") == 16);
        CHECK(fields.at("UNIT_FIELD_TARGET_HI") == 17);
    }

    const auto wotlk = declaredFields("wotlk");
    CHECK(wotlk.at("UNIT_FIELD_TARGET_LO") == 18);
    CHECK(wotlk.at("UNIT_FIELD_TARGET_HI") == 19);
}

TEST_CASE("a game object's state is read from its own field", "[update-fields]") {
    // GAMEOBJECT_STATE before WotLK, OBJECT_END + 0x08 in cmangos's
    // UpdateFields.h; WotLK packs it into GAMEOBJECT_BYTES_1 at + 0x0B, which is
    // GAMEOBJECT_POS_Z before. TBC had that one, so no door there ever moved.
    for (const char* expansion : {"classic", "tbc", "turtle"}) {
        INFO(expansion);
        CHECK(declaredFields(expansion).at("GAMEOBJECT_BYTES_1") == 14);
    }
    CHECK(declaredFields("wotlk").at("GAMEOBJECT_BYTES_1") == 17);
}

TEST_CASE("the two halves of a guid field are adjacent", "[update-fields]") {
    // A guid occupies two slots. Any pair that is not consecutive is reading
    // half of one field and half of another.
    for (const char* expansion : {"classic", "tbc", "wotlk", "turtle"}) {
        const auto fields = declaredFields(expansion);
        INFO(expansion);
        REQUIRE(fields.count("UNIT_FIELD_TARGET_LO") == 1);
        CHECK(fields.at("UNIT_FIELD_TARGET_HI") ==
              fields.at("UNIT_FIELD_TARGET_LO") + 1);
    }
}

TEST_CASE("the summoner field sits where the target field says it does",
          "[update-fields]") {
    // UNIT_FIELD_SUMMONEDBY was added from the server's own header, where it
    // is OBJECT_END + 0x08 with UNIT_FIELD_CREATEDBY between it and the target
    // field. That gap is the check: CREATEDBY takes two slots, so the summoner
    // is always four below the target, in every layout. Vanilla and WotLK
    // disagree about the absolute numbers - WotLK inserted UNIT_FIELD_CRITTER
    // ahead of both - and they agree about this distance.
    //
    // Worth pinning because the failure is silent. A slipped column reads as
    // zero for every unit, which is indistinguishable from "nobody summoned
    // it", and every pet in the world would quietly become an ordinary
    // creature.
    for (const char* expansion : {"classic", "tbc", "wotlk", "turtle"}) {
        const auto fields = declaredFields(expansion);
        INFO(expansion);
        REQUIRE(fields.count("UNIT_FIELD_SUMMONEDBY_LO") == 1);
        CHECK(fields.at("UNIT_FIELD_SUMMONEDBY_HI") ==
              fields.at("UNIT_FIELD_SUMMONEDBY_LO") + 1);
        CHECK(fields.at("UNIT_FIELD_SUMMONEDBY_LO") + 4 ==
              fields.at("UNIT_FIELD_TARGET_LO"));
    }

    // And the one absolute the server header states outright.
    const auto wotlk = declaredFields("wotlk");
    CHECK(wotlk.at("UNIT_FIELD_SUMMONEDBY_LO") == 14);
}
