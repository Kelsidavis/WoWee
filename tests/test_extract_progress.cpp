/// The extractor's progress reporting.
///
/// Extraction is the long stage of a build - minutes on a real game - and the
/// window counted whole stages, so its bar sat still throughout and read as a
/// hang. Options::onProgress is what moves it. This builds a real archive,
/// extracts it, and checks the reports arrive, climb, and finish on the total.
///
/// The install may also be one the user cannot write to: a read-only mount, or
/// another account's. Extracting from it has to work, and work a second time.

#include <catch_amalgamated.hpp>

#include <StormLib.h>

#include <array>
#include <bit>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "tools/asset_extract/extractor.hpp"
#include "tools/asset_extract/path_mapper.hpp"
#include "tools/asset_manager/model_import.hpp"

namespace fs = std::filesystem;

namespace {

/// Enough files that the reporter's own interval is crossed several times;
/// it reports every 128, so this is a handful of updates plus the last one.
constexpr int kFileCount = 400;

/// An install in game/ and what is extracted from it in out/, deleted afterwards.
/// Named for this run, so two at once do not share it.
struct Sandbox {
    fs::path root;
    explicit Sandbox(const std::string& name) {
        const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
        root = fs::temp_directory_path() / ("wowee_extract_" + name + "_" + std::to_string(now));
        fs::create_directories(root / "game" / "Data");
    }
    ~Sandbox() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    fs::path archive() const { return root / "game" / "Data" / "lichking.MPQ"; }
    wowee::tools::Extractor::Options options() const {
        wowee::tools::Extractor::Options opts;
        opts.mpqDir = archive().parent_path().string();
        opts.outputDir = (root / "out").string();
        opts.expansion = "wotlk";
        return opts;
    }
};

std::string readFile(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

/// The words MPQ's name hashing and table encryption draw on, built as StormLib
/// builds them.
const std::array<std::uint32_t, 0x500>& mpqCryptTable() {
    static const std::array<std::uint32_t, 0x500> table = [] {
        std::array<std::uint32_t, 0x500> words{};
        std::uint32_t seed = 0x00100001;
        for (std::uint32_t i = 0; i < 0x100; ++i) {
            for (std::uint32_t j = i; j < 0x500; j += 0x100) {
                seed = (seed * 125 + 3) % 0x2AAAAB;
                const std::uint32_t high = (seed & 0xFFFF) << 16;
                seed = (seed * 125 + 3) % 0x2AAAAB;
                words[j] = high | (seed & 0xFFFF);
            }
        }
        return words;
    }();
    return table;
}

// Hash kinds: the name's hash table slot, and the two checks stored in it.
constexpr std::uint32_t kHashSlot = 0x000;
constexpr std::uint32_t kHashNameA = 0x100;
constexpr std::uint32_t kHashNameB = 0x200;

std::uint32_t mpqHash(const std::string& name, std::uint32_t kind) {
    std::uint32_t seed1 = 0x7FED7FED;
    std::uint32_t seed2 = 0xEEEEEEEE;
    for (const unsigned char c : name) {
        // Case-blind, as StormLib hashes a name.
        std::uint32_t ch = c;
        if (ch >= 'a' && ch <= 'z') ch -= 'a' - 'A';
        seed1 = mpqCryptTable()[kind + ch] ^ (seed1 + seed2);
        seed2 = ch + seed1 + seed2 + (seed2 << 5) + 3;
    }
    return seed1;
}

void mpqEncrypt(std::vector<std::uint32_t>& words, std::uint32_t key) {
    std::uint32_t seed = 0xEEEEEEEE;
    for (std::uint32_t& word : words) {
        seed += mpqCryptTable()[0x400 + (key & 0xFF)];
        const std::uint32_t plain = word;
        word = plain ^ (key + seed);
        key = ((~key << 0x15) + 0x11111111) | (key >> 0x0B);
        seed = plain + seed + (seed << 5) + 3;
    }
}

using NamedFiles = std::vector<std::pair<std::string, std::string>>;

/// A real version 1 MPQ, each file stored uncompressed: the point is to drive
/// the extractor's own threading, which decides whether the reports come out in
/// order.
///
/// Written by hand because StormLib's writer, though not its reader, aborts in
/// the arm64 build of 9.22 that Debian and Ubuntu 24.04 package, and a test cannot
/// catch that. Its libtomcrypt's hash_state is larger than the buffer StormLib
/// reserves for it:
///
///   SFileAddFile.cpp:103: Assertion `sizeof(hf->hctx) >= sizeof(hash_state)`
bool writeArchive(const fs::path& path, NamedFiles files) {
    std::string listfile;
    for (const auto& [name, contents] : files) listfile += name + "\r\n";
    files.emplace_back(LISTFILE_NAME, listfile);

    // The files follow the header. A block is offset, stored size, size, flags; a
    // slot is the name's two checks, locale and platform (0, neutral), block. An
    // unused slot is all ones, and one always has to be left to end a lookup.
    std::string body;
    std::vector<std::uint32_t> blocks;
    const std::uint32_t slotCount = std::bit_ceil(static_cast<std::uint32_t>(files.size()) + 1);
    std::vector<std::uint32_t> slots(slotCount * 4, HASH_ENTRY_FREE);
    for (const auto& [name, contents] : files) {
        std::uint32_t slot = mpqHash(name, kHashSlot) % slotCount;
        while (slots[slot * 4 + 3] != HASH_ENTRY_FREE) slot = (slot + 1) % slotCount;
        slots[slot * 4 + 0] = mpqHash(name, kHashNameA);
        slots[slot * 4 + 1] = mpqHash(name, kHashNameB);
        slots[slot * 4 + 2] = 0;
        slots[slot * 4 + 3] = static_cast<std::uint32_t>(blocks.size() / 4);

        const auto size = static_cast<std::uint32_t>(contents.size());
        blocks.insert(blocks.end(), {MPQ_HEADER_SIZE_V1 + static_cast<std::uint32_t>(body.size()),
                                     size, size, MPQ_FILE_EXISTS});
        body += contents;
    }
    mpqEncrypt(slots, MPQ_KEY_HASH_TABLE);
    mpqEncrypt(blocks, MPQ_KEY_BLOCK_TABLE);

    const auto hashTablePos = MPQ_HEADER_SIZE_V1 + static_cast<std::uint32_t>(body.size());
    const auto blockTablePos = hashTablePos + static_cast<std::uint32_t>(slots.size() * 4);
    const auto archiveSize = blockTablePos + static_cast<std::uint32_t>(blocks.size() * 4);
    const std::vector<std::uint32_t> header = {
        ID_MPQ, MPQ_HEADER_SIZE_V1, archiveSize,
        3u << 16 | MPQ_FORMAT_VERSION_1,  // sectors of 512 << 3 bytes
        hashTablePos, blockTablePos, slotCount, static_cast<std::uint32_t>(files.size())};

    std::ofstream out(path, std::ios::binary);
    const auto put = [&out](const std::vector<std::uint32_t>& words) {
        out.write(reinterpret_cast<const char*>(words.data()),
                  static_cast<std::streamsize>(words.size() * sizeof(std::uint32_t)));
    };
    put(header);
    out.write(body.data(), static_cast<std::streamsize>(body.size()));
    put(slots);
    put(blocks);
    out.close();
    return static_cast<bool>(out);
}

}  // namespace

TEST_CASE("extraction reports progress as it goes", "[extract][progress]") {
    const Sandbox box("progress");
    NamedFiles files;
    for (int i = 0; i < kFileCount; ++i) {
        files.emplace_back("World\\Maps\\tile" + std::to_string(i) + ".wdt",
                           "tile " + std::to_string(i) + " contents");
    }
    REQUIRE(writeArchive(box.archive(), std::move(files)));

    // What the callback saw, in the order it saw it.
    std::mutex mutex;
    std::vector<std::pair<std::size_t, std::size_t>> reports;

    wowee::tools::Extractor::Options opts = box.options();
    opts.onProgress = [&](std::size_t done, std::size_t total) {
        std::lock_guard<std::mutex> lock(mutex);
        reports.emplace_back(done, total);
    };

    REQUIRE(wowee::tools::Extractor::run(opts));

    std::lock_guard<std::mutex> lock(mutex);

    // It said something at all. Before onProgress existed the only sign of
    // life during this stage was a line of stdout nothing displays.
    REQUIRE_FALSE(reports.empty());

    // More than once, so a bar has something to animate rather than one jump
    // at the end that is indistinguishable from no reporting.
    CHECK(reports.size() > 1);

    for (const auto& [done, total] : reports) {
        CHECK(total == static_cast<std::size_t>(kFileCount));
        CHECK(done <= total);
    }

    // And it arrives at the end. The reporter counts in steps of 128, so
    // without a final report a bar stops a little short of full and stays
    // there - which reads as a build that did not finish.
    CHECK(reports.back().first == static_cast<std::size_t>(kFileCount));
}

TEST_CASE("an archive the user may not write to is read", "[extract]") {
    const Sandbox box("read_only");
    const fs::path archive = box.archive();
    REQUIRE(writeArchive(archive, {{"World\\Maps\\tile.wdt", "tile contents"}}));
    fs::permissions(archive, fs::perms::owner_read);

    // Root may write to it all the same, so nothing here could fail.
    if (std::ofstream(archive, std::ios::binary | std::ios::app).is_open()) {
        SKIP("a file without write permission still opens for writing (running as root?)");
    }

    const bool extracted = wowee::tools::Extractor::run(box.options());
    std::string error;
    const auto source = wowee::assets::mpqSource(box.options().mpqDir, "wotlk", &error);

    // Writable again before the checks: Windows will not delete it otherwise.
    fs::permissions(archive, fs::perms::owner_write, fs::perm_options::add);

    CHECK(extracted);
    CHECK(readFile(box.root / "out" /
                   wowee::tools::PathMapper::mapPath("World\\Maps\\tile.wdt")) == "tile contents");

    // The asset manager opens the archives itself.
    INFO(error);
    REQUIRE(source != nullptr);
    const std::vector<std::uint8_t> tile = source->read("World/Maps/tile.wdt");
    CHECK(std::string(tile.begin(), tile.end()) == "tile contents");
}

TEST_CASE("a second extraction replaces what it cached from a read-only install", "[extract]") {
    const Sandbox box("cached");
    REQUIRE(writeArchive(box.archive(), {{"World\\Maps\\tile.wdt", "tile contents"}}));

    for (const std::string version : {"old client", "new client"}) {
        for (const char* name : {"WoW.exe", "fmod.dll"}) {
            const fs::path installed = box.root / "game" / name;
            std::ofstream(installed, std::ios::binary) << version;
            fs::permissions(installed, fs::perms::owner_read);
        }
        REQUIRE(wowee::tools::Extractor::run(box.options()));
        for (const char* name : {"WoW.exe", "fmod.dll"}) {
            CHECK(readFile(box.root / "out" / "misc" / name) == version);
            fs::permissions(box.root / "game" / name, fs::perms::owner_write, fs::perm_options::add);
        }
    }
}
