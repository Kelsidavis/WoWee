#pragma once

// What a WotLK server would send for a scene, so that what stands in a picture
// went the same way through the client as what a player sees.

#include <cstdint>
#include <string>
#include <vector>

#include "core/scene_file.hpp"
#include "network/packet.hpp"

namespace wowee::core {

/// The one character there is to log in with: the player.
network::Packet characterList(const Scene& scene);

/// The player coming into the world, where the first view is.
network::Packet arrival(const Scene& scene);

/// Everything the scene puts into the world, all doors shut, and the player.
std::vector<network::Packet> packetsForThings(const Scene& scene);

/// The hour, the weather and which doors are open in this view.
std::vector<network::Packet> packetsForView(const Scene& scene, const SceneView& view);

/// What happens in this view once time starts. Throws std::invalid_argument
/// where the scene names a packet or a field that does not exist.
std::vector<network::Packet> packetsDuringView(const Scene& scene, const SceneView& view);

/// The guid the packets give to the thing of this name, or 0 for "".
uint64_t sceneGuid(const Scene& scene, const std::string& name);

} // namespace wowee::core
