#pragma once

// The fake world's interface: a few frames with the names by which the client
// knows where its portraits, minimap and world map go, and the maps for them.

#include <functional>

#include "world_files.hpp"

namespace wowee::test {

/// `landHeight` is what the maps are painted from: yards north and west.
void addInterface(DataFolder& data, const std::function<float(float x, float y)>& landHeight);

} // namespace wowee::test
