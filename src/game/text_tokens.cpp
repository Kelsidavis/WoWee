#include "game/text_tokens.hpp"

#include "game/character.hpp"
#include "game/declined_words.hpp"
#include "game/player_name_forms.hpp"

#include <string>
#include <vector>

namespace wowee {
namespace game {

// Unicode Hangul syllables are arranged in groups of 28 final consonants.
// A zero offset means the syllable ends in a vowel.
static int hangulFinal(std::string_view before) {
    while (before.ends_with("|r") || before.ends_with("|h")) before.remove_suffix(2);
    if (before.size() < 3) return -1;
    const auto* p = reinterpret_cast<const unsigned char*>(before.data() + before.size() - 3);
    if ((p[0] & 0xf0) != 0xe0 || (p[1] & 0xc0) != 0x80 || (p[2] & 0xc0) != 0x80) return -1;
    const int cp = ((p[0] & 15) << 12) | ((p[1] & 63) << 6) | (p[2] & 63);
    return cp >= 0xac00 && cp <= 0xd7a3 ? (cp - 0xac00) % 28 : -1;
}

static bool startsWithVowel(std::string_view word) {
    constexpr std::string_view vowels = "aeiouAEIOUàâäéèêëîïôöùûüœæÀÂÄÉÈÊËÎÏÔÖÙÛÜŒÆ";
    const auto lead = static_cast<unsigned char>(word.front());
    const size_t width = lead < 128 ? 1 : (lead & 0xe0) == 0xc0 ? 2 : 0;
    return width && word.size() >= width && vowels.find(word.substr(0, width)) != vowels.npos;
}

// The escape selects the rule, independent of the OS language.
// Apply after player substitutions, before display markup is consumed.
// Skip quoted pipes and leave malformed markers untouched.
static std::string caseOf(std::string_view word, unsigned index, const TextSubject& subject) {
    if (index <= 5 && subject.playerForms) {
        if (const auto* forms = subject.playerForms->find(std::string(word)))
            return (*forms)[index - 1];
        if (subject.suggestOwnForms && word == subject.name &&
            (word.starts_with("\xd0") || word.starts_with("\xd1"))) {
            const int gender = subject.gender == Gender::FEMALE ? 3 : 2;
            if (auto generated = declineName(word, gender, 1)) return (*generated)[index - 1];
        }
    }
    if (word == subject.englishClass) word = subject.className;
    else if (word == subject.englishRace) word = subject.raceName;
    const auto form = subject.declinedWords
        ? subject.declinedWords->lookup(word, index) : std::string_view{};
    return std::string(form.empty() ? word : form);
}

std::string resolveDisplayGrammar(const std::string& text, const TextSubject& subject) {
    std::string out;
    out.reserve(text.size());
    for (size_t i = 0; i < text.size();) {
        if (text.compare(i, 2, "||") == 0) {
            out += "||";
            i += 2;
            continue;
        }
        if (text.compare(i, 2, "|H") == 0 || text.compare(i, 2, "|T") == 0) {
            const auto end = text.find(text[i+1] == 'H' ? "|h" : "|t", i+2);
            if (end == text.npos) { out.append(text, i); break; }
            out.append(text, i, end+2-i);
            i = end+2;
            continue;
        }
        if (text.compare(i, 2, "|1") == 0) {
            const auto a = text.find_first_of(";|\r\n", i+2);
            const auto b = a == text.npos ? a : text.find_first_of(";|\r\n", a+1);
            const int final = hangulFinal(out);
            if (final >= 0 && b != text.npos && text[a] == ';' && text[b] == ';') {
                if (final) out.append(text, i+2, a-i-2);
                else out.append(text, a+1, b-a-1);
                i = b+1;
                continue;
            }
        }
        if (text.compare(i, 2, "|2") == 0) {
            const auto start = text.find_first_not_of(' ', i+2);
            if (start != text.npos && text[start] != '|' && text[start] != '\n' && text[start] != '\r') {
                out += startsWithVowel(std::string_view(text).substr(start)) ? "d'" : "de ";
                i = start;
                continue;
            }
        }
        if (text.compare(i, 3, "|3-") != 0 || i + 5 >= text.size() ||
            text[i+3] < '1' || text[i+3] > '9') {
            out += text[i++];
            continue;
        }
        unsigned index = text[i+3] - '0';
        size_t open = i + 4;
        if (index == 1 && text[open] == '0') { index = 10; ++open; }
        if (text[open] != '(') { out += text[i++]; continue; }
        // A 12340 player link keeps its address, even when its label is
        // another player's name. Only the text between brackets is inflected.
        const bool link = text.compare(open + 1, 9, "|Hplayer:") == 0;
        size_t start = open + 1;
        if (link) {
            const auto delim = text.find_first_of("|\r\n", start + 9);
            if (delim == text.npos || text.compare(delim, 3, "|h[") != 0) {
                out += text[i++];
                continue;
            }
            start = delim + 3;
        }
        // GetColoredName can wrap just the player name in a class colour.
        const bool colored = link && text.compare(start, 2, "|c") == 0 &&
            text.size() - start >= 10 &&
            std::string_view(text).substr(start + 2, 8).find_first_not_of("0123456789abcdefABCDEF") == text.npos;
        if (colored) start += 10;
        const auto end = text.find_first_of(link ? "[]()|\r\n" : "()|\r\n", start);
        if (end == text.npos || end == start ||
            (colored ? text.compare(end, 6, "|r]|h)") != 0 :
             link ? text.compare(end, 4, "]|h)") != 0 : text[end] != ')')) {
            out += text[i++];
            continue;
        }
        if (link) out.append(text, open + 1, start - open - 1);
        out += caseOf(std::string_view(text).substr(start, end - start), index, subject);
        if (link) {
            out += colored ? "|r]|h" : "]|h";
            i = end + (colored ? 6 : 4);
            continue;
        }
        i = end + 1;
    }
    return out;
}

std::string resolveTextTokens(const std::string& text, const TextSubject& subject) {
    // Fast path: the vast majority of chat messages contain no $ tokens, so
    // skip the gender/character lookup, the vector allocations below, and the
    // unconditional string copy. Returning `text` still constructs the result,
    // but the caller's by-value receiver was going to do that either way.
    if (text.find('$') == std::string::npos) {
        return !hasGrammarEscape(text) ? text : resolveDisplayGrammar(text, subject);
    }

    const Gender gender = subject.gender;
    const std::string& playerName = subject.name;
    const Pronouns pronouns = Pronouns::forGender(gender);

    std::string result = text;

    // Helper to trim whitespace
    auto trimStr = [](std::string& s) {
        const char* ws = " \t\n\r";
        size_t start = s.find_first_not_of(ws);
        if (start == std::string::npos) { s.clear(); return; }
        size_t end = s.find_last_not_of(ws);
        s = s.substr(start, end - start + 1);
    };

    // Replace $g/$G placeholders first.
    size_t pos = 0;
    while ((pos = result.find('$', pos)) != std::string::npos) {
        if (pos + 1 >= result.length()) break;
        char marker = result[pos + 1];
        if (marker != 'g' && marker != 'G') { pos++; continue; }

        size_t endPos = result.find(';', pos);
        if (endPos == std::string::npos) { pos += 2; continue; }

        std::string placeholder = result.substr(pos + 2, endPos - pos - 2);

        // Split by colons
        std::vector<std::string> parts;
        size_t start = 0;
        size_t colonPos;
        while ((colonPos = placeholder.find(':', start)) != std::string::npos) {
            std::string part = placeholder.substr(start, colonPos - start);
            trimStr(part);
            parts.push_back(part);
            start = colonPos + 1;
        }
        // Add the last part
        std::string lastPart = placeholder.substr(start);
        trimStr(lastPart);
        parts.push_back(lastPart);

        // Select appropriate text based on gender
        std::string replacement;
        if (parts.size() >= 3) {
            switch (gender) {
                case Gender::MALE:      replacement = parts[0]; break;
                case Gender::FEMALE:    replacement = parts[1]; break;
                case Gender::NONBINARY: replacement = parts[2]; break;
            }
        } else if (parts.size() >= 2) {
            switch (gender) {
                case Gender::MALE:   replacement = parts[0]; break;
                case Gender::FEMALE: replacement = parts[1]; break;
                case Gender::NONBINARY:
                    replacement = parts[0].length() <= parts[1].length() ? parts[0] : parts[1];
                    break;
            }
        } else {
            pos = endPos + 1;
            continue;
        }

        result.replace(pos, endPos - pos + 1, replacement);
        pos += replacement.length();
    }

    const std::string& className = subject.className;
    const std::string& raceName = subject.raceName;

    // Replace simple placeholders.
    // $n/$N = player name, $c/$C = class name, $r/$R = race name
    // $p = subject pronoun (he/she/they)
    // $o = object pronoun (him/her/them)
    // $s = possessive adjective (his/her/their)
    // $S = possessive pronoun (his/hers/theirs)
    // $b/$B = line break
    pos = 0;
    while ((pos = result.find('$', pos)) != std::string::npos) {
        if (pos + 1 >= result.length()) break;

        char code = result[pos + 1];
        std::string replacement;
        switch (code) {
            case 'n': case 'N': replacement = playerName; break;
            case 'c': case 'C': replacement = className; break;
            case 'r': case 'R': replacement = raceName; break;
            case 'p': replacement = pronouns.subject; break;
            case 'o': replacement = pronouns.object; break;
            case 's': replacement = pronouns.possessive; break;
            case 'S': replacement = pronouns.possessiveP; break;
            case 'b': case 'B': replacement = "\n"; break;
            case 'g': case 'G': pos++; continue;
            default: pos++; continue;
        }

        result.replace(pos, 2, replacement);
        pos += replacement.length();
    }

    // WoW markup linebreak token.
    pos = 0;
    while ((pos = result.find("|n", pos)) != std::string::npos) {
        result.replace(pos, 2, "\n");
        pos += 1;
    }
    pos = 0;
    while ((pos = result.find("|N", pos)) != std::string::npos) {
        result.replace(pos, 2, "\n");
        pos += 1;
    }

    if (!hasGrammarEscape(result)) return result;
    return resolveDisplayGrammar(result, subject);
}

}  // namespace game
}  // namespace wowee
