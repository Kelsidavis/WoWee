#pragma once

#include <vector>
#include <cstdint>
#include <string>
#include <memory>
#include <functional>
#include <unordered_map>
#include <map>

namespace wowee {
namespace game {

// Forward declarations
class WardenEmulator;
class WardenCrypto;

/**
 * Represents Warden callback functions exported by loaded module
 *
 * Real modules expose these 4 functions after loading.
 * For now, these are stubs for future native code execution.
 */
struct WardenFuncList {
    using GenerateRC4KeysFunc = std::function<void(const uint8_t* data, size_t length)>;
    using UnloadFunc = std::function<void(uint8_t* rc4Keys)>;
    using PacketHandlerFunc = std::function<void(uint8_t* data, size_t length)>;
    using TickFunc = std::function<uint32_t(uint32_t deltaMs)>;

    GenerateRC4KeysFunc generateRC4Keys;  // Initial cipher state, from the session key
    UnloadFunc unload;                     // Cleanup, save RC4 state
    PacketHandlerFunc packetHandler;       // Process check requests (0x02, 0x04, etc.)
    TickFunc tick;                         // Periodic execution
};

/**
 * Warden module loader and executor
 *
 * IMPLEMENTATION STATUS:
 * ✅ Module metadata parsing and validation
 * ✅ RC4 decryption (WardenCrypto)
 * ✅ RSA-2048 signature verification (OpenSSL EVP - real Blizzard modulus)
 * ✅ zlib decompression
 * ✅ Custom executable format parsing (3 pair-format variants)
 * ✅ Address relocation (delta-encoded fixups)
 * ✅ x86 emulation via Unicorn Engine (cross-platform)
 * ✅ Client callbacks (sendPacket, validateModule, generateRC4)
 * ✅ API binding / IAT patching (parses import table, auto-stubs unknown APIs)
 * ✅ RSA modulus verified (Blizzard key, same across 1.12.1/2.4.3/3.3.5a)
 *
 * Non-fatal verification: RSA mismatch logs warning but continues loading,
 * so private-server modules signed with custom keys still work.
 */
/// Where an absolute relocation entry points, and whether that target admits
/// the four-byte write the relocation makes.
///
/// Free functions because both were wrong inside the loop that used them and
/// neither needs a module to be true. The first kept the form flag in the
/// value, so every absolute entry landed at or above 0x80000000 and the second
/// rejected all of them. The second added four to a uint32 target taken
/// straight from module bytes, so FF FF FF FF wrapped to 3, passed, and wrote
/// at image + 0xFFFFFFFF. Both are reachable from a hostile server.
inline constexpr uint32_t wardenAbsoluteRelocTarget(uint8_t first, uint8_t b1,
                                                    uint8_t b2, uint8_t b3) {
    return (static_cast<uint32_t>(first & 0x7Fu) << 24) |
           (static_cast<uint32_t>(b1) << 16) |
           (static_cast<uint32_t>(b2) << 8) | b3;
}

inline constexpr bool wardenRelocTargetFits(uint32_t target, size_t moduleSize) {
    return static_cast<size_t>(target) + 4u <= moduleSize;
}

class WardenModule {
public:
    WardenModule();
    ~WardenModule();

    /**
     * Load module from encrypted module data
     *
     * Steps:
     * 1. Verify MD5 hash against expected identifier
     * 2. RC4 decrypt using session key
     * 3. Verify RSA signature
     * 4. zlib decompress
     * 5. Parse custom executable format
     * 6. Apply relocations
     * 7. Bind API functions
     * 8. Initialize module and get WardenFuncList
     *
     * @param moduleData Encrypted module bytes from SMSG_WARDEN_DATA
     * @param md5Hash Expected MD5 hash (module identifier)
     * @param rc4Key RC4 decryption key from seed
     * @return true if module loaded successfully
     */
    bool load(const std::vector<uint8_t>& moduleData,
              const std::vector<uint8_t>& md5Hash,
              const std::vector<uint8_t>& rc4Key);

    /**
     * Check if module is loaded and ready
     */
    [[nodiscard]] bool isLoaded() const { return loaded_; }

    /**
     * Get module MD5 identifier
     */
    [[nodiscard]] const std::vector<uint8_t>& getMD5Hash() const { return md5Hash_; }

    /// The cipher state a module hands over through SetRC4Data: two RC4
    /// states, client->server then server->client, each [256 S-box][i][j].
    static constexpr size_t kWardenRc4PairSize = 2 * 258;

    /**
     * Answer HASH_REQUEST by running the module's own handler on the seed.
     *
     * The module is keyed from the session key, given the request encrypted
     * as the server sends it, and its encrypted reply is read back; then it
     * is unloaded, which is when it hands the client the cipher state the
     * exchange switches to. The reply and the keys are the module's own, so
     * no `.cr` record is needed. The module is spent afterwards: a server
     * asks this once per session.
     *
     * False when the module is not running, or did not both reply and hand
     * over new keys.
     *
     * @param seed The 16-byte seed from the request
     * @param sessionKey The 40-byte session key the Warden cipher starts from
     * @param replyOut The 20-byte HASH_RESULT payload
     * @param rc4StateOut kWardenRc4PairSize bytes of RC4 state
     */
    bool answerHashRequest(const uint8_t seed[16], const std::vector<uint8_t>& sessionKey,
                           uint8_t replyOut[20], std::vector<uint8_t>& rc4StateOut);

    /**
     * Periodic tick for module state updates
     *
     * @param deltaMs Milliseconds since last tick
     * @return Next tick interval in ms (0 = no more ticks needed)
     */
    uint32_t tick(uint32_t deltaMs);

    /**
     * Unload module and cleanup
     */
    void unload();

    /// The RSA public key this module's signature is checked against.
    ///
    /// Must be 256 bytes; anything else is ignored and Blizzard's own key is
    /// used, which is what a server running a genuine module wants. A server
    /// that builds its own module signs it with its own key and names that
    /// key in its expansion profile.
    void setRsaModulus(std::vector<uint8_t> modulus);

    [[nodiscard]] const void* getModuleMemory() const { return moduleMemory_; }
    [[nodiscard]] size_t getModuleSize() const { return moduleSize_; }
    [[nodiscard]] const std::vector<uint8_t>& getDecompressedData() const { return decompressedData_; }

    // Inject dependencies for module callbacks (sendPacket, generateRC4).
    // Must be called before initializeModule() so callbacks can reach the
    // network layer and crypto state.
    using SendPacketFunc = std::function<void(const uint8_t*, size_t)>;
    void setCallbackDependencies(WardenCrypto* crypto, SendPacketFunc sendFunc);

private:
    std::vector<uint8_t> rsaModulus_;              // Empty or 256 bytes; see setRsaModulus
    bool loaded_ = false;                          // Module successfully loaded
    // False when the module did not unpack into a real code image - typically because
    // the server sent something other than a genuine Blizzard Warden module, which is
    // normal on private servers. Running the emulator over that image just executes
    // garbage, so we go straight to the stub callbacks instead.
    bool moduleImageUsable_ = false;
    // What the emulated module handed the client services: packets it sent,
    // and the RC4 state it last installed.
    std::vector<std::vector<uint8_t>> emulatedSends_;
    std::vector<uint8_t> emulatedRc4Data_;
    std::vector<uint8_t> md5Hash_;         // Module identifier
    std::vector<uint8_t> moduleData_;      // Raw encrypted data
    std::vector<uint8_t> decryptedData_;   // RC4 decrypted data
    std::vector<uint8_t> decompressedData_; // zlib decompressed data

    // Module execution context
    void* moduleMemory_ = nullptr;                   // Allocated executable memory region
    size_t moduleSize_ = 0;                // Size of loaded code
    // 0x400000 is the default PE image base for 32-bit Windows executables.
    // Warden modules are loaded as if they were PE DLLs at this base address.
    uint32_t moduleBase_ = 0x400000;       // Module base address (for emulator)
    // Native Warden-image header fields. Private-server modules place these
    // tables inside the mapped image rather than after the copy stream.
    uint32_t relocOffset_ = 0;
    uint32_t relocCount_ = 0;
    uint32_t exportTableOffset_ = 0;
    uint32_t exportCount_ = 0;
    uint32_t exportBaseIndex_ = 0;
    uint32_t importTableOffset_ = 0;
    uint32_t importCount_ = 0;
    uint32_t sectionCount_ = 0;
    size_t relocDataOffset_ = 0;           // Offset into decompressedData_ where relocation data starts
    WardenFuncList funcList_;              // Callback functions
    std::unique_ptr<WardenEmulator> emulator_; // Cross-platform x86 emulator

    // Dependencies injected via setCallbackDependencies() for module callbacks.
    // These are NOT owned - the handler owns the crypto and socket lifetime.
    WardenCrypto* callbackCrypto_ = nullptr;
    SendPacketFunc callbackSendPacket_;

    // Validation and loading steps
    bool verifyMD5(const std::vector<uint8_t>& data,
                   const std::vector<uint8_t>& expectedHash);
    bool decryptRC4(const std::vector<uint8_t>& encrypted,
                    const std::vector<uint8_t>& key,
                    std::vector<uint8_t>& decryptedOut);
    /// Whether the module's signature actually matched Blizzard's key.
    ///
    /// verifyRSASignature answers true either way on purpose, so a private
    /// server's module - signed with a key that is not Blizzard's, or not
    /// signed at all - still gets a chance to run. This records what it really
    /// found, because a module that did not verify and then fails to execute
    /// has failed exactly as expected, and saying so at error level makes a
    /// working client look broken.
    bool signatureVerified_ = false;

    bool verifyRSASignature(const std::vector<uint8_t>& data);
    bool decompressZlib(const std::vector<uint8_t>& compressed,
                        std::vector<uint8_t>& decompressedOut);
    bool parseExecutableFormat(const std::vector<uint8_t>& exeData);
    bool applyRelocations();
    bool bindAPIs();
    bool initializeModule();
    [[nodiscard]] uint32_t resolveExport(uint32_t ordinal) const;
};


} // namespace game
} // namespace wowee
