#pragma once

#include <string>

namespace wowee {
namespace ui {

/// Resolve WoW's `|4singular:plural;` escape against the number before it.
///
/// The interface writes counted things as one string and leaves the ending to
/// the client: SECONDS is "|4Second:Seconds;" and CAMP_TIMER is
/// "%d %s until logout", so without this the logout prompt reads
/// "5 |4Second:Seconds; until logout" verbatim. Seventy-five strings in this
/// interface use the escape.
///
/// The number is the last one in the text *before* the escape, which is how
/// WoW decides: "1 second", "2 seconds". With no number before it the plural
/// is the safer reading - a bare SECONDS is a column heading, not a count.
///
/// Count visible digits only. A spell ID, a texture size or the digits in a
/// colour code between the count and the word must not change the ending.
/// With three forms, as in `|4день:дня:дней;`, the last two digits matter.
/// Compare 1, 2 and 5 with 21, 22 and 25. Counts ending in 11 through 14
/// always take the third form. Without a count, use the last form.
///
/// Only `|4` is handled here. Leave Korean particles (`|1`), French
/// elision (`|2`) and Russian grammatical cases (`|3`) to the grammar
/// pass. For example, `|3-2(Воин)` uses the Russian dictionary to
/// produce "воину". Player names can use the forms saved on the realm.
std::string resolvePluralEscapes(const std::string& text);

}  // namespace ui
}  // namespace wowee
