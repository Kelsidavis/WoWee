#include "ui/plural_escape.hpp"

#include <algorithm>
#include <cctype>
#include <string_view>

namespace wowee::ui {

std::string resolvePluralEscapes(const std::string& in) {
    if (in.find("|4") == std::string::npos) return in;
    std::string out;
    out.reserve(in.size());
    const std::string_view text(in);
    int lastTwo = -1;
    bool exactlyOne = false;
    for (size_t i = 0; i < in.size();) {
        // The last run of digits anywhere before the escape, not merely the
        // one touching it. The strings put whole words in between -
        // "%d more daily |4quest:quests;", "<%d Combo |4Point:Points;",
        // "have %s friend |4request:requests;" - so a scan that skipped only
        // spaces found no number in any of those and always answered plural,
        // including for one.
        if (in[i] >= '0' && in[i] <= '9') {
            const size_t start = i;
            lastTwo = 0;
            while (i < in.size() && in[i] >= '0' && in[i] <= '9') {
                lastTwo = (lastTwo * 10 + in[i] - '0') % 100;
                ++i;
            }
            // For a two-form escape, only the single digit 1 is singular.
            // Neither 21 nor 01 qualifies. Three forms use lastTwo below.
            exactlyOne = i == start + 1 && lastTwo == 1;
            out.append(in, start, i - start);
            continue;
        }
        if (in[i] != '|' || i + 1 == in.size()) { out += in[i++]; continue; }
        const char tag = in[i+1];
        // Preserve the wire text, but never count digits in metadata.
        size_t skip = 0;
        // Leave the grammar escapes for the next pass. The 1 in |1은;는;
        // and the 2 in |2avion must not replace the count before them.
        if (tag == '|' || tag == '1' || tag == '2') skip = 2;
        if ((tag == 'c' || tag == 'C') && i + 10 <= in.size() &&
            std::all_of(in.begin()+i+2, in.begin()+i+10,
                        [](unsigned char ch) { return std::isxdigit(ch); })) skip = 10;
        if (tag == 'H' || tag == 'T') {
            const size_t end = text.find('|', i+2);
            if (end != text.npos && end+1 < text.size() &&
                text[end+1] == (tag == 'H' ? 'h' : 't')) skip = end+2-i;
            else if (tag == 'H') {
                // A payload can itself contain a pipe. Keep it opaque.
                const size_t close = text.find("|h", i+2);
                if (close == text.npos) { out.append(in, i); break; }
                skip = close+2-i;
            }
        }
        if (tag == '3' && text.substr(i, 3) == "|3-") {
            size_t j = i + 3;
            while (j < text.size() && text[j] >= '0' && text[j] <= '9') ++j;
            if (j < text.size() && text[j] == '(') skip = j + 1 - i;
        }
        if (skip) { out.append(in, i, skip); i += skip; continue; }
        if (tag != '4') { out += in[i++]; continue; }
        // Leave a literal "|4" with no body alone so a malformed string
        // still shows what it says.
        const size_t end = text.find_first_of(";|\r\n", i+2);
        if (end == text.npos || in[end] != ';') { out += in[i++]; continue; }
        const auto body = text.substr(i+2, end-i-2);
        const size_t first = body.find(':');
        const size_t second = first == body.npos ? body.npos : body.find(':', first+1);
        if (first == body.npos || (second != body.npos && body.find(':', second+1) != body.npos)) {
            out.append(in, i, end+1-i);
        } else if (second == body.npos) {
            out += exactlyOne ? body.substr(0, first) : body.substr(first+1);
        } else {
            // WotLK ruRU has three forms. 11-14 always use the third.
            const int units = lastTwo % 10;
            if (units == 1 && lastTwo != 11) out += body.substr(0, first);
            else if (units >= 2 && units <= 4 && (lastTwo < 12 || lastTwo > 14))
                out += body.substr(first+1, second-first-1);
            else out += body.substr(second+1);
        }
        i = end+1;
    }
    return out;
}

} // namespace wowee::ui
