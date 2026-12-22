#pragma once

#include <vector>
#include <cstdint>
#include <string>
#include <unordered_map>

namespace wowee {
namespace game {

/**
 * Provides WoW.exe PE memory image for Warden MEM_CHECK responses.
 * Parses PE headers to build a flat virtual memory image, then serves
 * readMemory() calls with real bytes. Also mocks KUSER_SHARED_DATA.
 */
class WardenMemory {
public:
    WardenMemory();
    ~WardenMemory();

    /** Search standard candidate dirs for WoW.exe and load it.
     *  @param build Client build number (e.g. 5875 for Classic 1.12.1) to select the right exe.
     *  @param isTurtle If true, prefer the Turtle WoW custom exe (different code bytes).
     *  @param expansionId The active expansion; its Data/expansions/<id>/misc is looked in first. */
    bool load(uint16_t build = 0, bool isTurtle = false, const std::string& expansionId = {});

    /** Load PE image from a specific file path. */
    bool loadFromFile(const std::string& exePath);

    /**
     * The build number an executable says it is, from the VS_FIXEDFILEINFO
     * in its version resource (the low word of the file version), or 0 when
     * it carries none. A WoW.exe of another build answers every memory check
     * from the wrong bytes, and nothing else about the file says so.
     */
    static uint16_t fileBuildOf(const uint8_t* data, size_t size);

    /**
     * Read bytes from virtual address space.
     * Handles PE sections + KUSER_SHARED_DATA mock.
     */
    bool readMemory(uint32_t va, uint8_t length, uint8_t* outBuf) const;

    [[nodiscard]] bool isLoaded() const { return loaded_; }

    /**
     * Whether a code scan (FIND_CODE_BY_HASH, FIND_MEM_IMAGE_CODE_BY_HASH)
     * finds its pattern in this image: `patternLen` bytes whose
     * HMAC-SHA1 under `seed` is `expectedHash`, at `offset` from the start of
     * a section. The client hashes that one place in each executable segment;
     * it does not search for the pattern.
     */
    bool searchCodePattern(const uint8_t seed[4], const uint8_t expectedHash[20],
                           uint8_t patternLen, uint32_t offset) const;

    /** Write a little-endian uint32 at the given virtual address in the PE image. */
    void writeLE32(uint32_t va, uint32_t value);

private:
    bool loaded_ = false;
    uint32_t imageBase_ = 0;
    uint32_t imageSize_ = 0;
    uint16_t fileBuild_ = 0;   // what the loaded executable says it is; 0 if unknown
    std::vector<uint8_t> image_;

    // KUSER_SHARED_DATA mock (0x7FFE0000 - 0x7FFE0FFF)
    static constexpr uint32_t KUSER_BASE = 0x7FFE0000;
    static constexpr uint32_t KUSER_SIZE = 0x1000;
    uint8_t kuserData_[KUSER_SIZE] = {};

    bool parsePE(const std::vector<uint8_t>& fileData);
    void initKuserSharedData();
    void patchRuntimeGlobals();
    void patchTurtleWowBinary();
    void verifyWardenScanEntries();
    bool isTurtle_ = false;
    [[nodiscard]] std::string findWowExe(uint16_t build, const std::string& expansionId) const;
    static uint32_t expectedImageSizeForBuild(uint16_t build, bool isTurtle);

    /// Where each section starts, as an offset into image_.
    std::vector<uint32_t> sectionStarts_;

    // What searchCodePattern has already answered, so a scan a server repeats
    // is not hashed again. Key: seed(4) + hash(20) + patLen(1) + offset(4).
    mutable std::unordered_map<std::string, bool> codePatternCache_;
};

} // namespace game
} // namespace wowee
