#pragma once

#include "core/env_flag.hpp"

#include <cctype>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace wowee::rendering {

/// What choosing a device needs to know of it. No Vulkan types, so the choice
/// can be tested without a GPU.
struct GpuInfo {
    std::string name;
    uint32_t vendorId = 0;
    uint32_t deviceId = 0;
};

/// `vendor:device` in hex, like `10de:2486`: the form MESA_VK_DEVICE_SELECT
/// takes and the log prints, to be pasted into WOWEE_GPU.
[[nodiscard]] inline std::string gpuIdString(uint32_t vendorId, uint32_t deviceId) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04x:%04x", static_cast<unsigned>(vendorId),
                  static_cast<unsigned>(deviceId));
    return buf;
}

/// `NVIDIA GeForce RTX 3060 Ti (10de:2486)`
[[nodiscard]] inline std::string describeGpu(const GpuInfo& gpu) {
    return gpu.name + " (" + gpuIdString(gpu.vendorId, gpu.deviceId) + ")";
}

[[nodiscard]] inline std::string describeGpus(const std::vector<GpuInfo>& gpus) {
    std::string out;
    for (const GpuInfo& gpu : gpus) {
        if (!out.empty()) out += ", ";
        out += describeGpu(gpu);
    }
    return out;
}

/// The kinds of device that ranking tells apart.
enum class GpuKind {
    Discrete,  ///< a GPU of its own
    OtherGpu,  ///< integrated, virtual, or of no stated type
    Cpu,       ///< software Vulkan: lavapipe, SwiftShader
};

/// Preference for a device, higher is better. By weight:
///  - any GPU over software Vulkan, whatever version each reports;
///  - the Vulkan version the client is written for over an older one, which
///    lacks what the client takes from it (synchronization2, dynamic rendering);
///  - a discrete GPU over any other.
[[nodiscard]] constexpr int gpuRank(GpuKind kind, bool hasWantedApiVersion) {
    return (kind != GpuKind::Cpu ? 4 : 0) + (hasWantedApiVersion ? 2 : 0) +
           (kind == GpuKind::Discrete ? 1 : 0);
}

namespace gpu_select_detail {

inline std::string_view trim(std::string_view s) {
    const auto space = [](char c) { return std::isspace(static_cast<unsigned char>(c)) != 0; };
    while (!s.empty() && space(s.front())) s.remove_prefix(1);
    while (!s.empty() && space(s.back())) s.remove_suffix(1);
    return s;
}

/// Optional `0x`, then 1 to 8 hex digits. Unlike strtoul, no signs or blanks.
inline std::optional<uint32_t> parseHexId(std::string_view s) {
    if (s.starts_with("0x") || s.starts_with("0X")) s.remove_prefix(2);
    if (s.size() > 8) return std::nullopt;
    const char* const first = s.data();
    const char* const last = first + s.size();
    uint32_t value = 0;
    const auto [parsedEnd, error] = std::from_chars(first, last, value, 16);
    if (error != std::errc{} || parsedEnd != last) return std::nullopt;
    return value;
}

/// WOWEE_GPU without surrounding blanks, one pair of double quotes (kept by
/// cmd.exe's `set WOWEE_GPU="..."`) and one trailing `!` (from
/// MESA_VK_DEVICE_SELECT).
inline std::string_view unmarked(std::string_view want) {
    want = trim(want);
    if (want.size() >= 2 && want.starts_with('"') && want.ends_with('"')) {
        want = trim(want.substr(1, want.size() - 2));
    }
    if (want.ends_with('!')) want = trim(want.substr(0, want.size() - 1));
    return want;
}

/// `0`, `off`, `false` or `no`, in any case: what core::envValueEnables reads
/// as off.
inline bool isOff(std::string_view want) {
    return !core::envValueEnables(std::string(want), true);
}

/// The ID from a device as the log prints it, `name (vendor:device)`; anything
/// else unchanged. The last brackets must end the value with no colon before
/// them, so two entries pasted together are not read as the second.
inline std::string_view idInLogEntry(std::string_view want) {
    if (!want.ends_with(')')) return want;
    const size_t open = want.rfind('(');
    if (open == std::string_view::npos || want.find(':') < open) return want;
    return trim(want.substr(open + 1, want.size() - open - 2));
}

}  // namespace gpu_select_detail

/// True if `want`, the value of WOWEE_GPU, is the `vendor:device` ID of `gpu`:
///  - in hex, as the log prints it (`10de:2486`; `0x` optional, any case);
///  - or in a device pasted whole from the log, `name (vendor:device)`, whose
///    name is not read.
/// Nothing else matches: not a name or part of one (`nvidia`), not a bare
/// number (`10de`, `1050`; there is no vendor-only form), not an off value (see
/// isOff). What unmarked() strips is ignored.
[[nodiscard]] inline bool matchesGpuOverride(const GpuInfo& gpu, std::string_view want) {
    using namespace gpu_select_detail;

    want = idInLogEntry(unmarked(want));
    const size_t colon = want.find(':');
    return colon != std::string_view::npos && parseHexId(want.substr(0, colon)) == gpu.vendorId &&
           parseHexId(want.substr(colon + 1)) == gpu.deviceId;
}

enum class GpuPickSource {
    Default,          ///< WOWEE_GPU unset, blank, or off (`0`, `off`, `false`, `no`)
    Override,         ///< WOWEE_GPU is the ID of a device
    OverrideNoMatch,  ///< WOWEE_GPU set, but not the ID of any device
};

struct GpuPick {
    size_t index = 0;
    GpuPickSource source = GpuPickSource::Default;
};

/// The device to use from `devices`, which is best first: the first match of
/// WOWEE_GPU (`want`, nullptr if unset), or the first device if there is none.
/// For an empty `devices` the index is 0 and means nothing.
[[nodiscard]] inline GpuPick pickGpu(const std::vector<GpuInfo>& devices, const char* want) {
    using namespace gpu_select_detail;
    if (want == nullptr || trim(want).empty() || isOff(unmarked(want))) return {};

    for (size_t i = 0; i < devices.size(); ++i) {
        if (matchesGpuOverride(devices[i], want)) {
            return {.index = i, .source = GpuPickSource::Override};
        }
    }
    return {.index = 0, .source = GpuPickSource::OverrideNoMatch};
}

/// What the log says about WOWEE_GPU after `pick`: the device whose ID it is,
/// or that it is no device's, with the IDs to choose from. Both say that it takes
/// a vendor:device ID. Empty if WOWEE_GPU made no choice (GpuPickSource::Default).
[[nodiscard]] inline std::string describeGpuOverride(const std::vector<GpuInfo>& devices,
                                                     const GpuPick& pick, const char* want) {
    switch (pick.source) {
        case GpuPickSource::Override:
            return "Vulkan device selected by its vendor:device ID in WOWEE_GPU: " +
                   describeGpu(devices[pick.index]);
        case GpuPickSource::OverrideNoMatch:
            return std::string("WOWEE_GPU=") + (want != nullptr ? want : "") +
                   " is not the vendor:device ID of any available Vulkan device, so the client "
                   "chooses as usual. Available devices, each with its ID: " +
                   describeGpus(devices);
        case GpuPickSource::Default:
            break;
    }
    return {};
}

/// What the log says when start-up fails on `devices[pick.index]`: the
/// WOWEE_GPU value that tries another device, or that there is no other. A device
/// with the failed one's ID is no other: WOWEE_GPU cannot tell the two apart.
[[nodiscard]] inline std::string gpuOverrideAdvice(const std::vector<GpuInfo>& devices,
                                                   const GpuPick& pick, const char* want) {
    std::string advice;
    if (pick.source == GpuPickSource::Override && want != nullptr) {
        advice = std::string("It was chosen by WOWEE_GPU=") + want + ". ";
    }

    const GpuInfo& failed = devices[pick.index];
    std::vector<GpuInfo> others;
    for (const GpuInfo& gpu : devices) {
        if (gpu.vendorId != failed.vendorId || gpu.deviceId != failed.deviceId) {
            others.push_back(gpu);
        }
    }
    if (others.empty()) {
        return advice +
               "No Vulkan device with another vendor:device ID can draw and present to this "
               "window, so WOWEE_GPU has no other to choose";
    }
    return advice + "To try another device, start with WOWEE_GPU set to its vendor:device ID: " +
           describeGpus(others) + "; for example WOWEE_GPU=" +
           gpuIdString(others.front().vendorId, others.front().deviceId);
}

}  // namespace wowee::rendering
