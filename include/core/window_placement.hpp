#pragma once

#include <algorithm>

// Where a window goes when it is given a new size. Plain numbers and no SDL, so
// that it can be tested without a display.

namespace wowee {
namespace core {

struct WindowRect {
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
};

/// What the title bar and the edges add around a window.
struct WindowBorders {
    int top = 0;
    int left = 0;
    int bottom = 0;
    int right = 0;
};

/// The window at the size asked for, kept around its old middle and moved back
/// onto the display where it would stick out.
///
/// Resizing leaves the top left corner where it is. The client opens in the
/// middle of the screen at 1280x720 and takes the saved size afterwards, so a
/// 4K window began a third of the way in and ran off the screen (#260).
///
/// `now` and the answer are the window without its borders, which is how SDL
/// measures one. `usable` is the display less its taskbar or menu bar, and the
/// borders have to fit in it too. Where not everything fits, the top left
/// corner does: the title bar is what the window is moved by.
inline WindowRect placeResizedWindow(const WindowRect& now, int wantW, int wantH,
                                     const WindowRect& usable, const WindowBorders& borders) {
    const int left = usable.x + borders.left;
    const int top = usable.y + borders.top;
    const int roomW = std::max(1, usable.w - borders.left - borders.right);
    const int roomH = std::max(1, usable.h - borders.top - borders.bottom);

    WindowRect placed;
    placed.w = std::min(wantW, roomW);
    placed.h = std::min(wantH, roomH);
    placed.x = std::clamp(now.x + (now.w - placed.w) / 2, left, left + roomW - placed.w);
    placed.y = std::clamp(now.y + (now.h - placed.h) / 2, top, top + roomH - placed.h);
    return placed;
}

} // namespace core
} // namespace wowee
