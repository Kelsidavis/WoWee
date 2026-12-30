#pragma once

#include "game/name_declension.hpp"
#include <cstdint>
#include <unordered_map>

namespace wowee::game {

// Current realm only. A hyperlink's visible label, not its target, selects
// the forms. Keep GUID ownership so a rename cannot invalidate a new owner.
class PlayerNameForms {
    struct Entry { uint64_t guid; NameCases cases; };
    std::unordered_map<std::string, Entry> entries_;
public:
    void clear() { entries_.clear(); }
    void forget(uint64_t guid, const std::string& name) {
        auto it = entries_.find(name);
        if (it != entries_.end() && it->second.guid == guid) entries_.erase(it);
    }
    void remember(uint64_t guid, const std::string& name, const NameCases& cases) {
        entries_.insert_or_assign(name, Entry{guid, cases});
    }
    [[nodiscard]] const NameCases* find(const std::string& name) const {
        auto it = entries_.find(name);
        return it == entries_.end() ? nullptr : &it->second.cases;
    }
};

} // namespace wowee::game
