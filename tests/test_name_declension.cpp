#include <catch_amalgamated.hpp>
#include "addons/lua_name_declension.hpp"

#include <memory>
extern "C" {
#include <lualib.h>
}

using namespace wowee::game;

TEST_CASE("12340 suggests forms in gender-specific order") {
    const NameCases inflected{"Янтариса", "Янтарису", "Янтариса", "Янтарисом", "Янтарисе"};
    const NameCases unchanged{"Янтарис", "Янтарис", "Янтарис", "Янтарис", "Янтарис"};
    CHECK(getNumDeclensionSets("Янтарис", 2) == 2);
    CHECK(declineName("яНТАРИС", 2, 1) == inflected);
    CHECK(declineName("Янтарис", 2, 2) == unchanged);
    CHECK(declineName("Янтарис", 3, 1) == unchanged);
    CHECK(declineName("Янтарис", 3, 2) == inflected);
    CHECK_FALSE(declineName("Янтарис", 2, 3));
}

TEST_CASE("12340 preserves even unexpected and duplicate suggestions") {
    REQUIRE(getNumDeclensionSets("Дмитрий", 2) == 3);
    CHECK(declineName("Дмитрий", 2, 1).value()[0] == "Дмитрего");
    CHECK(declineName("Дмитрий", 2, 2).value()[0] == "Дмитрия");
    CHECK(declineName("Дмитрий", 2, 3).value()[0] == "Дмитрого");
    REQUIRE(getNumDeclensionSets("Мирие", 3) == 3);
    CHECK(declineName("Мирие", 3, 2) == declineName("Мирие", 3, 3));
    CHECK(declineName("Ая", 2, 1).value()[0] == "Ой");
    CHECK(getNumDeclensionSets("Ек", 2) == 2);
    CHECK(getNumDeclensionSets("Ёк", 3) == 2);
}

TEST_CASE("Lua name API uses one-based sets and returns exactly five values") {
    std::unique_ptr<lua_State, decltype(&lua_close)> state(luaL_newstate(), lua_close);
    auto* L = state.get();
    REQUIRE(L);
    for (const lua_CFunction open : {luaopen_base, luaopen_table}) {
        lua_pushcfunction(L, open);
        lua_call(L, 0, 0);
    }
    lua_register(L, "GetNumDeclensionSets", [](lua_State* s) {
        return wowee::addons::getNumDeclensionSets(s, true);
    });
    lua_register(L, "DeclineName", [](lua_State* s) {
        return wowee::addons::declineName(s, true);
    });
    lua_register(L, "OtherCount", [](lua_State* s) {
        return wowee::addons::getNumDeclensionSets(s, false);
    });
    lua_register(L, "OtherDecline", [](lua_State* s) {
        return wowee::addons::declineName(s, false);
    });
    const auto status = luaL_dostring(L, R"lua(
        local function empty(...)
            assert(select("#", ...) == 5)
            for i=1,5 do assert(select(i, ...) == nil) end
        end
        assert(GetNumDeclensionSets("Янтарис") == 2)
        assert(table.concat({DeclineName("Янтарис", 2, "1")}, ",") ==
               "Янтариса,Янтарису,Янтариса,Янтарисом,Янтарисе")
        empty(DeclineName("Янтарис", 2, 0))
        empty(DeclineName("Янтарис", 2, 3))
        assert(OtherCount("Янтарис", 2) == 0)
        empty(OtherDecline("Янтарис", 2, 1))
        assert(not pcall(GetNumDeclensionSets, {}))
        assert(not pcall(DeclineName, "Янтарис", 2))
    )lua");
    if (status) FAIL(lua_tostring(L, -1));
}
