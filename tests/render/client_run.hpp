#pragma once

// One start of the client: it draws the views of a scene by itself, with no
// server, window or graphics card (include/core/scene_run.hpp), and quits.

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace wowee::test {

struct ClientRun {
    std::filesystem::path client;
    std::filesystem::path driver;   ///< from findSoftwareDriver()
    std::filesystem::path scene;
    std::filesystem::path data;     ///< a data folder the client may write into
    std::filesystem::path out;      ///< emptied, then pictures, log and settings
    std::filesystem::path shaderCache;  ///< shared between runs
    std::map<std::string, std::string> settings;  ///< settings.cfg
    std::vector<std::string> switches;  ///< environment variables set to 1
};

/// "" when every picture was written, or else why not.
std::string runClient(const ClientRun& run);

/// The description of Mesa's software Vulkan driver, which draws the same
/// picture on every run.
std::optional<std::filesystem::path> findSoftwareDriver();

/// The extracted WotLK data an installed client uses, or WOW_DATA_PATH's.
std::optional<std::filesystem::path> findGameData(const std::filesystem::path& client);

/// A data folder of links to the game data, for the client to write into.
///
/// Two things are not linked. The client's own tables, the *.json files: it
/// writes them there when they are missing or differ, and a test may not change
/// the folder an installed client uses. And upgraded textures and models, because
/// the expected numbers are of the game's own.
void linkGameData(const std::filesystem::path& data, const std::filesystem::path& into);

} // namespace wowee::test
