#pragma once

// A small world of our own, for picture tests that need no game data. It has one
// of everything the renderer treats specially; fake_world.cpp says where.

#include <filesystem>

namespace wowee::test {

/// Write it as an extracted game's data folder, over whatever is there.
void writeFakeWorld(const std::filesystem::path& into);

} // namespace wowee::test
