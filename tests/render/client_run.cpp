#include "client_run.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string_view>
#include <thread>

#include <fcntl.h>
#include <spawn.h>
#include <sys/utsname.h>
#include <sys/wait.h>
#include <unistd.h>

#include "core/data_paths.hpp"

extern char** environ;

namespace fs = std::filesystem;

namespace wowee::test {

namespace {

constexpr auto kRunLimit = std::chrono::minutes(15);

/// The caller's environment without anything that could change a picture, and
/// without what runClient() sets: of two values the client would see the first.
std::vector<std::string> cleanEnvironment() {
    constexpr std::string_view kDropped[] = {
        "WOWEE_", "WOW_DATA_PATH=", "HOME=", "XDG_", "SDL_", "DISPLAY=", "WAYLAND_DISPLAY=",
        "PULSE_", "PIPEWIRE_", "VK_", "MESA_", "GALLIUM_", "LP_",
    };
    std::vector<std::string> kept;
    for (char** entry = environ; *entry; ++entry) {
        const std::string_view text = *entry;
        const auto begins = [&](std::string_view prefix) { return text.starts_with(prefix); };
        if (std::ranges::none_of(kDropped, begins)) kept.emplace_back(text);
    }
    return kept;
}

/// The last things the client complained about.
std::string complaints(const fs::path& log) {
    std::ifstream file(log);
    std::vector<std::string> found;
    for (std::string line; std::getline(file, line);) {
        const bool failed = line.find("ERROR") != std::string::npos ||
                            line.find("FATAL") != std::string::npos;
        if (failed) found.push_back(line);
    }
    std::string text;
    for (size_t i = found.size() - std::min<size_t>(found.size(), 5); i < found.size(); ++i) {
        text += "\n    " + found[i];
    }
    return text;
}

} // namespace

std::string runClient(const ClientRun& run) {
    fs::remove_all(run.out);
    const fs::path config = run.out / "config";
    fs::create_directories(config);
    fs::create_directories(run.shaderCache);
    {
        std::ofstream file(config / "settings.cfg");
        for (const auto& [key, value] : run.settings) file << key << '=' << value << '\n';
    }

    std::vector<std::string> environment = cleanEnvironment();
    const auto set = [&](const std::string& name, const std::string& value) {
        environment.push_back(name + '=' + value);
    };
    set("HOME", run.out.string());
    set("XDG_RUNTIME_DIR", run.out.string());
    set("WOWEE_CONFIG_ROOT", config.string());
    set("WOW_DATA_PATH", run.data.string());
    set("SDL_VIDEO_DRIVER", "offscreen");
    set("PULSE_SERVER", "/nonexistent");
    set("PIPEWIRE_REMOTE", "/nonexistent");
    set("VK_DRIVER_FILES", run.driver.string());
    // Compiling the shaders is a third of a short run, with the same result every
    // time.
    set("MESA_SHADER_CACHE_DIR", run.shaderCache.string());
    // Frame counters and such, drawn over the picture.
    set("VK_LOADER_LAYERS_DISABLE", "~implicit~");
    // Not over the log of the last game.
    set("WOWEE_LOG_FILE", "render-" + run.scene.stem().string() + ".log");
    set("WOWEE_SCENE", run.scene.string());
    set("WOWEE_SCENE_OUT", run.out.string());
    for (const std::string& name : run.switches) set(name, "1");

    std::vector<char*> envp;
    for (std::string& entry : environment) envp.push_back(entry.data());
    envp.push_back(nullptr);
    std::string program = run.client.string();
    char* argv[] = {program.data(), nullptr};

    const fs::path log = run.out / "client.log";
    posix_spawn_file_actions_t files;
    posix_spawn_file_actions_init(&files);
    posix_spawn_file_actions_addopen(&files, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
    posix_spawn_file_actions_addopen(&files, STDOUT_FILENO, log.c_str(),
                                     O_WRONLY | O_CREAT | O_TRUNC, 0644);
    posix_spawn_file_actions_adddup2(&files, STDOUT_FILENO, STDERR_FILENO);
    pid_t child = 0;
    const int error = posix_spawn(&child, program.c_str(), &files, nullptr, argv, envp.data());
    posix_spawn_file_actions_destroy(&files);
    if (error != 0) return "the client does not start: " + std::string(std::strerror(error));

    const auto started = std::chrono::steady_clock::now();
    int status = 0;
    pid_t ended = 0;
    while ((ended = waitpid(child, &status, WNOHANG)) == 0) {
        if (std::chrono::steady_clock::now() - started > kRunLimit) {
            kill(child, SIGKILL);
            waitpid(child, &status, 0);
            return "the client was still running after " + std::to_string(kRunLimit.count()) +
                   " minutes, see " + log.string();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (ended < 0) return "how the client ended is unknown: " + std::string(std::strerror(errno));
    if (WIFEXITED(status) && WEXITSTATUS(status) == 0) return "";
    const std::string how = WIFSIGNALED(status) ? "on signal " + std::to_string(WTERMSIG(status))
                                                : "with " + std::to_string(WEXITSTATUS(status));
    return "the client ended " + how + ", see " + log.string() + complaints(log);
}

std::optional<fs::path> findSoftwareDriver() {
    utsname machine{};
    uname(&machine);
    for (const char* folder : {"/usr/share/vulkan/icd.d", "/usr/local/share/vulkan/icd.d",
                               "/etc/vulkan/icd.d"}) {
        // A 32-bit driver may lie beside the one the client can load.
        for (const std::string& name :
             {"lvp_icd." + std::string(machine.machine) + ".json", std::string("lvp_icd.json")}) {
            if (fs::is_regular_file(fs::path(folder) / name)) return fs::path(folder) / name;
        }
    }
    return std::nullopt;
}

std::optional<fs::path> findGameData(const fs::path& client) {
    std::vector<fs::path> places = {core::recordedDataRoot(), core::userDataRoot(), client.parent_path() / "Data"};
    if (const char* given = std::getenv("WOW_DATA_PATH"); given && *given) places = {given};
    for (const fs::path& place : places) {
        const fs::path wotlk = place / "expansions/wotlk";
        // Written last by the extractor: without it the extraction is not whole.
        if (fs::is_regular_file(wotlk / "manifest.json")) return fs::canonical(wotlk);
    }
    return std::nullopt;
}

void linkGameData(const fs::path& data, const fs::path& into) {
    const fs::path folder = into / "expansions/wotlk";
    fs::create_directories(folder);
    for (const auto& entry : fs::directory_iterator(data)) {
        const fs::path name = entry.path().filename();
        if (name == "override" || (name.extension() == ".json" && name != "manifest.json")) continue;
        fs::create_symlink(entry.path(), folder / name);
    }
}

} // namespace wowee::test
