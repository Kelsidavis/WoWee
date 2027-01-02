#pragma once

#include <cctype>
#include <cstddef>
#include <string_view>

namespace wowee::core {

/// Whether two names are the same but for the case of their ASCII letters.
inline bool sameIgnoringCase(std::string_view a, std::string_view b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

} // namespace wowee::core
