#pragma once

// The header in front of every packet a world server sends.
//
// Normal: size (2 bytes, big-endian), opcode (2 bytes, little-endian).
// Large:  size (3 bytes, big-endian, top bit of the first byte set as the
//         marker), opcode (2 bytes, little-endian).
//
// The size counts the opcode. 3.3.5a servers use the large form for any size
// over 0x7FFF; classic and TBC servers have no such form.

#include <cstddef>
#include <cstdint>

namespace wowee {
namespace network {

inline constexpr size_t kWorldHeaderBytes = 4;
inline constexpr size_t kLargeWorldHeaderBytes = 5;

struct WorldPacketHeader {
    size_t headerBytes = kWorldHeaderBytes;
    uint32_t size = 0;
    uint16_t opcode = 0;
};

/// Length of the header whose first decrypted byte is @p firstByte.
[[nodiscard]] constexpr size_t worldHeaderLength(uint8_t firstByte, bool largeHeadersPossible) {
    return (largeHeadersPossible && (firstByte & 0x80)) ? kLargeWorldHeaderBytes
                                                        : kWorldHeaderBytes;
}

/// Decode a decrypted header. @p data must hold worldHeaderLength() bytes.
[[nodiscard]] constexpr WorldPacketHeader decodeWorldHeader(const uint8_t* data,
                                                            bool largeHeadersPossible) {
    WorldPacketHeader header;
    header.headerBytes = worldHeaderLength(data[0], largeHeadersPossible);
    size_t pos = 0;
    if (header.headerBytes == kLargeWorldHeaderBytes) {
        header.size = static_cast<uint32_t>(data[pos++] & 0x7F) << 16;
    }
    header.size |= static_cast<uint32_t>(data[pos]) << 8;
    header.size |= static_cast<uint32_t>(data[pos + 1]);
    header.opcode = static_cast<uint16_t>(data[pos + 2] | (data[pos + 3] << 8));
    return header;
}

} // namespace network
} // namespace wowee
