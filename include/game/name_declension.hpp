#pragma once

#include <array>
#include <optional>
#include <string>
#include <string_view>

namespace wowee::game {

// Character creation suggestions, independent of server-supplied player forms.
// Lua gender: 2 male, 3 female, otherwise unspecified. Sets start at 1.
using NameCases = std::array<std::string, 5>; // genitive, dative, accusative, instrumental, prepositional
[[nodiscard]] int getNumDeclensionSets(std::string_view name, int gender);
[[nodiscard]] std::optional<NameCases> declineName(std::string_view name, int gender, int set);

} // namespace wowee::game
