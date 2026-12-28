// WoW's |4singular:plural; escape.
//
// The interface writes a counted thing as one string and leaves the ending to
// the client: SECONDS is "|4Second:Seconds;" and CAMP_TIMER is
// "%d %s until logout". Nothing resolved it, so the logout prompt showed
// "5 |4Second:Seconds; until logout" exactly as written. Seventy-five strings
// in this interface use it, so the same was true of every countdown, every
// "N players", every "N quests".
//
// The rule is inferred rather than documented here, which is why it is pinned:
// the ending is chosen by the last number *before* the escape.

#include <catch_amalgamated.hpp>

#include <string>

#include "ui/plural_escape.hpp"

using wowee::ui::resolvePluralEscapes;

TEST_CASE("one takes the singular, anything else the plural", "[plural]") {
    CHECK(resolvePluralEscapes("1 |4second:seconds;") == "1 second");
    CHECK(resolvePluralEscapes("2 |4second:seconds;") == "2 seconds");
    CHECK(resolvePluralEscapes("0 |4second:seconds;") == "0 seconds");
    CHECK(resolvePluralEscapes("21 |4second:seconds;") == "21 seconds");
}

TEST_CASE("the number is the one before the escape, not the first", "[plural]") {
    // "You have 1 of 5 |4quest:quests;" - the count that governs is the 5.
    // Words may sit between the number and the escape, which the interface's
    // own strings do constantly: "%d more daily |4quest:quests;".
    CHECK(resolvePluralEscapes("1 of 5 |4quest:quests;") == "1 of 5 quests");
    CHECK(resolvePluralEscapes("5 of 1 |4quest:quests;") == "5 of 1 quest");
}

TEST_CASE("two escapes in one string are decided separately", "[plural]") {
    CHECK(resolvePluralEscapes("1 |4day:days; and 3 |4hour:hours;") ==
          "1 day and 3 hours");
}

TEST_CASE("no number before it takes the plural", "[plural]") {
    // A bare SECONDS is a column heading rather than a count, and the plural
    // is what a heading wants.
    CHECK(resolvePluralEscapes("|4Second:Seconds;") == "Seconds");
    CHECK(resolvePluralEscapes("Time: |4Second:Seconds;") == "Time: Seconds");
}

TEST_CASE("the whole string around it survives", "[plural]") {
    CHECK(resolvePluralEscapes("You will be logged out in 20 |4second:seconds;.") ==
          "You will be logged out in 20 seconds.");
    CHECK(resolvePluralEscapes("no escape here") == "no escape here");
    CHECK(resolvePluralEscapes("") == "");
}

TEST_CASE("a malformed escape is left as it was written", "[plural]") {
    // Eating it would lose text the string meant to show, and a half-written
    // escape is a data fault worth seeing rather than hiding.
    CHECK(resolvePluralEscapes("5 |4second") == "5 |4second");
    CHECK(resolvePluralEscapes("5 |4second;") == "5 |4second;");
    CHECK(resolvePluralEscapes("|4") == "|4");
}

TEST_CASE("an empty half is honoured rather than skipped", "[plural]") {
    // "1 |4:s;" is how a string says "add nothing, or an s".
    CHECK(resolvePluralEscapes("1 item|4:s;") == "1 item");
    CHECK(resolvePluralEscapes("4 item|4:s;") == "4 items");
}

TEST_CASE("digits touching the escape still count", "[plural]") {
    // No space between the number and the escape.
    CHECK(resolvePluralEscapes("1|4 second: seconds;") == "1 second");
    // And words in between, which is the commoner shape in the real strings.
    CHECK(resolvePluralEscapes("1 more daily |4quest:quests;") ==
          "1 more daily quest");
    CHECK(resolvePluralEscapes("3 more daily |4quest:quests;") ==
          "3 more daily quests");
}

TEST_CASE("other bar escapes are left alone", "[plural]") {
    // |1, |2 and |3 belong to the grammar pass. The plural
    // pass must leave them intact even when the caller uses it on its own.
    CHECK(resolvePluralEscapes("|1a:b;") == "|1a:b;");
    CHECK(resolvePluralEscapes("|cffffffff1 |4gem:gems;|r") ==
          "|cffffffff1 gem|r");
}

TEST_CASE("three forms follow the last two digits of the integer", "[plural]") {
    for (int n : {0, 1, 2, 4, 5, 10, 11, 12, 14, 20, 21, 22, 25, 101, 111, 112, 114, 121}) {
        const auto count = std::to_string(n) + " ";
        const char* word = n == 1 || n == 21 || n == 101 || n == 121 ? "день" :
                           n == 2 || n == 4 || n == 22 ? "дня" : "дней";
        CHECK(resolvePluralEscapes(count + "|4день:дня:дней;") == count + word);
    }
    CHECK(resolvePluralEscapes("21 |4day:days;") == "21 days");
    CHECK(resolvePluralEscapes("1 |4час:часа:часов; 22 |4минуту:минуты:минут;") == "1 час 22 минуты");
    CHECK(resolvePluralEscapes("5 |4a:b:c:d;") == "5 |4a:b:c:d;");
    CHECK(resolvePluralEscapes("1 ||4a:b;") == "1 ||4a:b;");
}

TEST_CASE("grammar escapes keep the preceding count", "[plural]") {
    CHECK(resolvePluralEscapes("2 나|1은;는; |4one:many;") == "2 나|1은;는; many");
    CHECK(resolvePluralEscapes("1 |2avion |4one:many;") == "1 |2avion one");
    CHECK(resolvePluralEscapes("22 |3-6(Воин) |4день:дня:дней;") == "22 |3-6(Воин) дня");
    CHECK(resolvePluralEscapes("나|1은;는; |4one:many;") == "나|1은;는; many");
    CHECK(resolvePluralEscapes("2 ||1 |4one:many;") == "2 ||1 one");
    CHECK(resolvePluralEscapes("1 |2avion 2 |4one:many;") == "1 |2avion 2 many");
}

TEST_CASE("metadata is not a displayed count", "[plural]") {
    CHECK(resolvePluralEscapes("2 |cffff0000|4день:дня:дней;|r") == "2 |cffff0000дня|r");
    CHECK(resolvePluralEscapes("1 |Ticon:16:16|t |4gem:gems;") == "1 |Ticon:16:16|t gem");
    CHECK(resolvePluralEscapes("1 |Hspell:123|h[Test]|h |4cast:casts;") ==
                               "1 |Hspell:123|h[Test]|h cast");
    CHECK(resolvePluralEscapes("1 |Hitem:2:|4x:y;|h[test]|h") == "1 |Hitem:2:|4x:y;|h[test]|h");
}
