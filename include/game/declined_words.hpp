#pragma once

#include <array>
#include <memory>
#include <string_view>
#include <unordered_map>

#include "game/character.hpp"
#include "pipeline/dbc_loader.hpp"

namespace wowee::game {

// Both the keys and the forms point into the DBC string blocks.
// Keep those blocks alive for exactly as long as their index is in use.
class DeclinedWords {
    using File = std::shared_ptr<const pipeline::DBCFile>;
    File words_, cases_;
    std::unordered_map<std::string_view, std::array<std::string_view, 10>> forms_;

public:
    DeclinedWords(File words, File cases) : words_(words), cases_(cases) {
        if (!words || !cases || words->getFieldCount() != 2 || cases->getFieldCount() != 4)
            return;
        std::unordered_map<uint32_t, std::string_view> names;
        names.reserve(words->getRecordCount());
        for (uint32_t i = 0; i < words->getRecordCount(); ++i)
            names.emplace(words->getUInt32(i, 0), words->getStringView(i, 1));
        forms_.reserve(names.size());
        for (uint32_t i = 0; i < cases->getRecordCount(); ++i) {
            const auto word = names.find(cases->getUInt32(i, 1));
            const auto index = cases->getUInt32(i, 2);
            if (word == names.end() || word->second.empty() || index < 1 || index > 10)
                continue;
            const auto form = cases->getStringView(i, 3);
            if (!form.empty()) forms_[word->second][index - 1] = form;
        }
    }

    // Build 12340 stores general, female and male locstrings, each 17 fields
    // wide. DBC slots differ from the UI language enum.
    [[nodiscard]] static unsigned localeSlot(std::string_view locale) {
        constexpr std::string_view slots[] = {
            "enUS", "koKR", "frFR", "deDE", "zhCN", "zhTW", "esES", "esMX", "ruRU"
        };
        if (locale == "enGB") return 0;
        for (unsigned i = 0; i < 9; ++i)
            if (slots[i] == locale) return i;
        return 16; // Unknown locale, keep the caller's fallback.
    }

    [[nodiscard]] static std::string_view characterName(const File& file, uint32_t id, Gender gender,
                                          uint32_t base, unsigned slot) {
        if (!file || slot >= 16 || base >= file->getFieldCount() || file->getFieldCount() - base < 51) return {};
        const auto row = file->findRecordById(id);
        if (row < 0) return {};
        if (gender == Gender::FEMALE || gender == Gender::MALE) {
            auto specific = file->getStringView(row, base + slot + (gender == Gender::FEMALE ? 17 : 34));
            if (!specific.empty()) return specific;
        }
        return file->getStringView(row, base + slot);
    }

    [[nodiscard]] bool matches(const File& words, const File& cases) const {
        return words_ == words && cases_ == cases;
    }

    [[nodiscard]] std::string_view lookup(std::string_view word, unsigned index) const {
        auto it = forms_.find(word);
        if (it == forms_.end() || index < 1 || index > 10) return {};
        return it->second[index - 1];
    }
};

} // namespace wowee::game
