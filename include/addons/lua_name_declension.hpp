#pragma once

#include "game/name_declension.hpp"

extern "C" {
#include <lua.h>
#include <lauxlib.h>
}

namespace wowee::addons {

inline int nameGender(lua_State* L) {
    const auto gender = lua_tonumber(L, 2);
    return gender == 2 || gender == 3 ? static_cast<int>(gender) : 1;
}

inline int getNumDeclensionSets(lua_State* L, bool russian) {
    if (!lua_isstring(L, 1))
        return luaL_error(L, "Usage: GetNumDeclensionSets(\"name\", gender)");
    lua_pushinteger(L, russian ? game::getNumDeclensionSets(lua_tostring(L, 1), nameGender(L)) : 0);
    return 1;
}

inline int declineName(lua_State* L, bool russian) {
    if (!lua_isstring(L, 1) || !lua_isnumber(L, 3))
        return luaL_error(L, "Usage: DeclineName(\"name\", gender, declensionSet)");
    const auto index = lua_tonumber(L, 3);
    if (russian && index >= 1 && index < 4) {
        if (auto cases = game::declineName(lua_tostring(L, 1), nameGender(L), static_cast<int>(index))) {
            for (const auto& value : *cases) lua_pushlstring(L, value.data(), value.size());
            return 5;
        }
    }
    for (int i = 0; i < 5; ++i) lua_pushnil(L);
    return 5;
}

} // namespace wowee::addons
