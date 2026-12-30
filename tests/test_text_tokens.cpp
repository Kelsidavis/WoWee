// The $-tokens WoW's server text is written with, and what fills them in.
//
// The server sends a quest, a gossip line or a monster's say with the player
// left as a blank - "$N, you have done well" - and the client writes the name
// in. Until this was wired into the chat handler, every scripted NPC in the
// game addressed the player as "$N".
#include <catch_amalgamated.hpp>

#include "game/text_tokens.hpp"
#include "game/player_name_forms.hpp"

using namespace wowee;

namespace {
game::TextSubject nightElfHuntress() {
    game::TextSubject s;
    s.name = "Shandris";
    s.className = "Hunter";
    s.raceName = "Night Elf";
    s.gender = game::Gender::FEMALE;
    return s;
}
}  // namespace

TEST_CASE("the player's own details", "[text][tokens]") {
    const auto s = nightElfHuntress();
    CHECK(game::resolveTextTokens("$N, you have done well.", s) ==
          "Shandris, you have done well.");
    CHECK(game::resolveTextTokens("Well met, $n.", s) == "Well met, Shandris.");
    CHECK(game::resolveTextTokens("A $r $c stands before me.", s) ==
          "A Night Elf Hunter stands before me.");

    SECTION("a line with no token comes back untouched") {
        CHECK(game::resolveTextTokens("Hail, traveller.", s) == "Hail, traveller.");
    }

    SECTION("$b is a line break") {
        CHECK(game::resolveTextTokens("One.$bTwo.", s) == "One.\nTwo.");
    }
}

TEST_CASE("$g chooses by gender", "[text][tokens]") {
    const auto her = nightElfHuntress();
    game::TextSubject him = her;
    him.name = "Jarod";
    him.gender = game::Gender::MALE;

    CHECK(game::resolveTextTokens("Well met, $gsir:madam;.", him) == "Well met, sir.");
    CHECK(game::resolveTextTokens("Well met, $gsir:madam;.", her) == "Well met, madam.");

    SECTION("a third branch is taken when the text offers one") {
        game::TextSubject them = her;
        them.gender = game::Gender::NONBINARY;
        CHECK(game::resolveTextTokens("$gsir:madam:friend;", them) == "friend");
    }

    SECTION("with only two branches, neither of which fits, the shorter is used") {
        game::TextSubject them = her;
        them.gender = game::Gender::NONBINARY;
        CHECK(game::resolveTextTokens("$gbrother:sister;", them) == "sister");
    }

    SECTION("an unterminated $g is left alone rather than eating the rest") {
        // No semicolon: the switch runs to the end of the line, and swallowing
        // it would delete the sentence.
        const std::string open = "Well met, $gsir:madam";
        CHECK(game::resolveTextTokens(open, her) == open);
    }
}

TEST_CASE("pronouns follow the same gender", "[text][tokens]") {
    const auto her = nightElfHuntress();
    CHECK(game::resolveTextTokens("$p went home.", her) == "she went home.");
    CHECK(game::resolveTextTokens("I saw $o.", her) == "I saw her.");
    CHECK(game::resolveTextTokens("That is $s sword.", her) == "That is her sword.");
}

TEST_CASE("a character we know nothing about still reads as a sentence", "[text][tokens]") {
    // Before the character list arrives there is no name to write in, and the
    // line still has to be printable.
    const game::TextSubject unknown;
    CHECK(game::resolveTextTokens("Greetings, $N.", unknown) == "Greetings, Adventurer.");
}

TEST_CASE("a dollar that means nothing in particular is kept", "[text][tokens]") {
    const auto s = nightElfHuntress();
    CHECK(game::resolveTextTokens("It costs $5 and change.", s) == "It costs $5 and change.");
    CHECK(game::resolveTextTokens("Ends with a $", s) == "Ends with a $");
}

TEST_CASE("declension wrappers keep readable text without the dictionary", "[text][tokens]") {
    auto s = nightElfHuntress();
    s.className = "Воин";
    s.englishClass = "Warrior";
    CHECK(game::resolveTextTokens("Приветствую тебя, |3-6($c).", s) == "Приветствую тебя, Воин.");
    CHECK(game::resolveTextTokens("|3-6(Warrior)", s) == "Воин");
    CHECK(game::resolveTextTokens("|3-2($N) |3-10(Незнакомец)", s) == "Shandris Незнакомец");
    CHECK(game::resolveTextTokens("|3-6(А) |3-7(Б)", s) == "А Б");
    CHECK(game::resolveTextTokens("|cffffcc00|3-2($R)|r", s) == "|cffffcc00Night Elf|r");
    for (const std::string text : {"||3-6(x)", "|3-6(", "|3-1()", "|3-0(x)", "|3-11(x)",
                                   "|3-9(x", "|3-x(name)", "|3-6(a(b))", "|3-10("})
        CHECK(game::resolveTextTokens(text, s) == text);
}

TEST_CASE("postpositions follow the final syllable after substitution", "[text][grammar]") {
    auto s = nightElfHuntress();
    s.name = "라면";
    CHECK(game::resolveTextTokens("$N|1을;를;", s) == "라면을");
    CHECK(game::resolveTextTokens("나무|1을;를;", s) == "나무를");
    CHECK(game::resolveTextTokens("|cffffffff라면|r|1은;는;", s) == "|cffffffff라면|r은");
    CHECK(game::resolveTextTokens("나무|1을;를", s) == "나무|1을;를");
    CHECK(game::resolveTextTokens("A|1a;b;", s) == "A|1a;b;");
}

TEST_CASE("contractions respect spacing and quoted pipes", "[text][grammar]") {
    auto s = nightElfHuntress();
    s.name = "Éric";
    CHECK(game::resolveTextTokens("|2 fraise |2avion |2   $N", s) == "de fraise d'avion d'Éric");
    CHECK(game::resolveTextTokens("||2 avion ||1a;b; |2 ", s) == "||2 avion ||1a;b; |2 ");
    CHECK(game::resolveTextTokens("|Hfoo:|2 avion|h|2 avion|h", s) == "|Hfoo:|2 avion|hd'avion|h");
}


TEST_CASE("12340 saved player forms win on the next render without changing DeclineName") {
    game::PlayerNameForms names;
    game::TextSubject s;
    s.name = "Янтарис";
    s.gender = game::Gender::MALE;
    s.playerForms = &names;
    s.suggestOwnForms = true;
    const auto first = game::resolveTextTokens("Письмо |3-2($N)", s);
    CHECK(first == "Письмо Янтарису");
    game::NameCases unchanged;
    unchanged.fill(s.name);
    names.remember(2, s.name, unchanged);
    CHECK(game::resolveTextTokens("Письмо |3-2($N)", s) == "Письмо Янтарис");
    CHECK(game::declineName(s.name, 2, 1).value()[1] == "Янтарису");
    CHECK(first == "Письмо Янтарису");
    const game::NameCases other{"Зунара","Зунару","Зунара","Зунаром","Зунаре"};
    names.remember(3, "Зунар", other);
    for (unsigned i = 0; i < other.size(); ++i) {
        const auto prefix = "|3-" + std::to_string(i + 1) + "(";
        CHECK(game::resolveDisplayGrammar(prefix + "Зунар)", s) == other[i]);
        CHECK(game::resolveDisplayGrammar(prefix + "|Hplayer:Янтарис:9:WHISPER:Янтарис|h[Зунар]|h)", s)
              == "|Hplayer:Янтарис:9:WHISPER:Янтарис|h[" + other[i] + "]|h");
    }
    CHECK(game::resolveDisplayGrammar("Шепнуть |3-2(Зунар): $N", s) == "Шепнуть Зунару: $N");
    CHECK(game::resolveDisplayGrammar("Зунар ||3-2(Зунар) |3-6(Зунар)", s) == "Зунар ||3-2(Зунар) Зунар");
    CHECK(game::resolveDisplayGrammar("|3-2(|Hplayer:Зунар|h[Zondaff]|h)", s) == "|Hplayer:Зунар|h[Zondaff]|h");
    CHECK(game::resolveDisplayGrammar("|3-2(|Hplayer:Зунар|h[Зунар]", s) == "|3-2(|Hplayer:Зунар|h[Зунар]");
    CHECK(game::resolveDisplayGrammar("Вы шепчете |3-2(|Hplayer:Зунар:9|h[|cffABC123Зунар|r]|h):", s)
          == "Вы шепчете |Hplayer:Зунар:9|h[|cffABC123Зунару|r]|h:");
    names.forget(2, "Зунар");
    REQUIRE(names.find("Зунар"));
    names.forget(3, "Зунар");
    CHECK(game::resolveDisplayGrammar("|3-2(Зунар)", s) == "Зунар");
    names.clear();
    CHECK(names.find("Янтарис") == nullptr);
}

TEST_CASE("word forms are looked up only when the rendered text needs them", "[text][grammar]") {
    auto s = nightElfHuntress();
    int calls = 0;
    s.lookupForm = [&](std::string_view word, unsigned index) {
        ++calls;
        CHECK(word == "Hunter");
        CHECK(index == 6);
        return std::string("hunter");
    };

    CHECK(game::resolveTextTokens("$N, $C", s) == "Shandris, Hunter");
    CHECK(game::resolveTextTokens("$g|3-6($C):hello;", s) == "hello");
    CHECK(game::resolveDisplayGrammar("||3-6(Hunter)", s) == "||3-6(Hunter)");
    CHECK(game::resolveDisplayGrammar("|2 avion", s) == "d'avion");
    CHECK(calls == 0);

    CHECK(game::resolveTextTokens("|3-6($C)", s) == "hunter");
    CHECK(calls == 1);
    s.name = "|3-6(Hunter)";
    CHECK(game::resolveTextTokens("$N", s) == "hunter");
    CHECK(calls == 2);
    CHECK(game::resolveDisplayGrammar("|3-6(Hunter)", s) == "hunter");
    CHECK(calls == 3);
}
