#pragma once

// Things in the fake world that the client draws in a way of its own because
// of their names, or the names of their textures.

#include <functional>
#include <vector>

#include "world_files.hpp"

namespace wowee::test {

/// Adds the files, and to `placed` where they stand on ground of this height.
void addNamed(DataFolder& data, std::vector<Placed>& placed, const std::function<float(float x, float y)>& height);

} // namespace wowee::test
