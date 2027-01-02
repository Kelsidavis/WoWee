#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace wowee {
namespace game {

/// A channel ChatChannels.dbc defines: General, Trade and the rest.
///
/// A realm knows these by the row's id and by a name with the zone in it.
/// Asked for plain "General" with no id, it either refuses or makes a custom
/// channel of that name with nobody else in it.
struct ChatChannelDef {
    static constexpr uint32_t kCityOnly        = 0x00010;
    static constexpr uint32_t kLookingForGroup = 0x40000;

    uint32_t id = 0;
    uint32_t flags = 0;
    std::string pattern;  ///< "General - %s", or a whole name

    /// Trade and GuildRecruitment. LookingForGroup carries the flag too, but a
    /// realm can be set to allow it anywhere, so the realm is left to answer.
    [[nodiscard]] bool onlyInCities() const {
        return (flags & kCityOnly) != 0 && (flags & kLookingForGroup) == 0;
    }
    /// Whether the name changes from one zone to the next.
    [[nodiscard]] bool namedForZone() const {
        return pattern.find("%s") != std::string::npos && (flags & kCityOnly) == 0;
    }
    /// The full name in a zone, or empty when that zone's name is not known.
    /// Every city shares one channel, called "City".
    [[nodiscard]] std::string nameIn(const std::string& zoneName) const {
        const size_t at = pattern.find("%s");
        if (at == std::string::npos) return pattern;
        const std::string place = (flags & kCityOnly) != 0 ? "City" : zoneName;
        if (place.empty()) return {};
        return pattern.substr(0, at) + place + pattern.substr(at + 2);
    }
};

/// A channel's name without the zone after it, which is what the interface
/// lists and what a chat frame matches its channels against.
inline std::string shortChannelName(const std::string& name) {
    return name.substr(0, name.find(" - "));
}

/// 3.3.5's rows, for a client whose data has no ChatChannels.dbc.
inline const std::array<ChatChannelDef, 6>& defaultChatChannels() {
    static const std::array<ChatChannelDef, 6> channels = {{
        {1, 0x80003, "General - %s"},
        {2, 0x0003B, "Trade - %s"},
        {22, 0x10003, "LocalDefense - %s"},
        {23, 0x10004, "WorldDefense"},
        {25, 0x20032, "GuildRecruitment - %s"},
        {26, 0x40039, "LookingForGroup"},
    }};
    return channels;
}

} // namespace game
} // namespace wowee
