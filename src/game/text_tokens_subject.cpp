#include "game/text_tokens.hpp"

#include "game/game_handler.hpp"
#include "game/declined_words.hpp"
#include "game/expansion_profile.hpp"
#include "pipeline/asset_manager.hpp"

namespace wowee {
namespace game {

// The half that needs a client. Kept out of text_tokens.cpp so the substitution
// itself links against nothing and can be exercised on its own.

TextSubject textSubjectFor(GameHandler& gameHandler) {
    TextSubject subject;
    if (const auto* character = gameHandler.getActiveCharacter()) {
        subject.gender = character->gender;
        if (!character->name.empty()) subject.name = character->name;
        subject.className = getClassName(character->characterClass);
        subject.raceName = getRaceName(character->race);

        const auto& services = gameHandler.services();
        const auto* profile = services.expansionRegistry ? services.expansionRegistry->getActive() : nullptr;
        auto* assets = services.assetManager;
        if (profile && profile->build == 12340 && profile->locale == "ruRU") {
            subject.playerForms = &gameHandler.playerForms();
            subject.suggestOwnForms = true;
        }
        if (!profile || profile->build != 12340 ||
            !assets || !assets->isInitialized()) return subject;

        const unsigned slot = DeclinedWords::localeSlot(profile->locale);
        if (slot >= 16) return subject;
        const auto cls = DeclinedWords::characterName(assets->loadDBCOptional("ChrClasses.dbc"),
            static_cast<uint32_t>(character->characterClass), subject.gender, 4, slot);
        const auto race = DeclinedWords::characterName(assets->loadDBCOptional("ChrRaces.dbc"),
            static_cast<uint32_t>(character->race), subject.gender, 14, slot);
        if (!cls.empty()) {
            subject.englishClass = subject.className;
            subject.className = cls;
        }
        if (!race.empty()) {
            subject.englishRace = subject.raceName;
            subject.raceName = race;
        }

        // A plain $N or $C must not load the two large declension tables.
        // Borrow assets for the duration of formatting, like playerForms.
        subject.lookupForm = [assets](std::string_view word, unsigned index) {
            const auto words = assets->loadDBCOptional("DeclinedWord.dbc");
            const auto cases = assets->loadDBCOptional("DeclinedWordCases.dbc");
            if (!words || !cases) return std::string{};

            static thread_local std::shared_ptr<const DeclinedWords> cache;
            if (!cache || !cache->matches(words, cases))
                cache = std::make_shared<DeclinedWords>(words, cases);
            return std::string(cache->lookup(word, index));
        };
    }
    return subject;
}

std::string resolveTextTokens(const std::string& text, GameHandler& gameHandler) {
    if (text.find('$') == std::string::npos && !hasGrammarEscape(text))
        return text;
    return resolveTextTokens(text, textSubjectFor(gameHandler));
}

}  // namespace game
}  // namespace wowee
