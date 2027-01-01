// Where the window ends up when it takes a new size (#260).
#include <catch_amalgamated.hpp>

#include "core/window_placement.hpp"

using wowee::core::placeResizedWindow;
using wowee::core::WindowBorders;
using wowee::core::WindowRect;

namespace {

// A 4K display with a 48 pixel taskbar, and a title bar of 31.
constexpr WindowRect kUsable{.x = 0, .y = 0, .w = 3840, .h = 2112};
constexpr WindowBorders kBorders{.top = 31, .left = 1, .bottom = 1, .right = 1};
// How the client opens: 1280x720 in the middle.
constexpr WindowRect kOpened{.x = 1280, .y = 720, .w = 1280, .h = 720};

void checkOnScreen(const WindowRect& w, const WindowRect& usable, const WindowBorders& b) {
    CHECK(w.x - b.left >= usable.x);
    CHECK(w.y - b.top >= usable.y);
    CHECK(w.x + w.w + b.right <= usable.x + usable.w);
    CHECK(w.y + w.h + b.bottom <= usable.y + usable.h);
}

}  // namespace

TEST_CASE("A window as large as the display fills it from the corner", "[window]") {
    const WindowRect w = placeResizedWindow(kOpened, 3840, 2160, kUsable, kBorders);
    checkOnScreen(w, kUsable, kBorders);
    CHECK(w.x == 1);
    CHECK(w.y == 31);
    CHECK(w.w == 3838);
    CHECK(w.h == 2080);
}

TEST_CASE("A window that fits grows around its middle", "[window]") {
    const WindowRect w = placeResizedWindow(kOpened, 1920, 1080, kUsable, kBorders);
    CHECK(w.w == 1920);
    CHECK(w.h == 1080);
    CHECK(w.x == 960);
    CHECK(w.y == 540);
}

TEST_CASE("The size it already has leaves a window where it is", "[window]") {
    const WindowRect w = placeResizedWindow(kOpened, 1280, 720, kUsable, kBorders);
    CHECK(w.x == kOpened.x);
    CHECK(w.y == kOpened.y);
}

TEST_CASE("A window near an edge is moved back onto the display", "[window]") {
    const WindowRect corner{.x = 3000, .y = 1500, .w = 800, .h = 600};
    const WindowRect w = placeResizedWindow(corner, 2560, 1440, kUsable, kBorders);
    checkOnScreen(w, kUsable, kBorders);
    CHECK(w.w == 2560);
    CHECK(w.h == 1440);
}

TEST_CASE("A window stays on the second display", "[window]") {
    // To the left of the first, where the coordinates are negative.
    const WindowRect second{.x = -1920, .y = 200, .w = 1920, .h = 1040};
    const WindowRect now{.x = -1600, .y = 360, .w = 1280, .h = 720};
    const WindowRect w = placeResizedWindow(now, 3840, 2160, second, kBorders);
    checkOnScreen(w, second, kBorders);
}
