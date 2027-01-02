#pragma once

// A picture the client wrote, and how two of them, or a picture and stored
// numbers, are compared.

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace wowee::test {

using Colour = std::array<uint8_t, 3>;

/// The average colour in every cell of a grid over a picture. The repository
/// keeps these, because the picture itself may be the game's artwork.
struct Cells {
    static constexpr int kColumns = 32;
    static constexpr int kRows = 18;
    /// How far a cell's average may be off, of 255.
    static constexpr int kTolerance = 5;

    std::array<Colour, kColumns * kRows> colours{};

    /// One line a row, "rrggbb rrggbb ...", which is how they are stored.
    [[nodiscard]] std::vector<std::string> toText() const;
    static std::optional<Cells> fromText(const std::vector<std::string>& rows);

    /// What is off, for a person to read; "" when nothing is.
    [[nodiscard]] std::string differenceFrom(const Cells& expected) const;
};

class Picture {
public:
    /// Throws when there is no picture in the file.
    explicit Picture(const std::filesystem::path& png);
    Picture(int width, int height, std::vector<uint8_t> rgb);

    [[nodiscard]] Cells cells() const;

    /// How many pixels are clearly another colour in the other picture, beyond
    /// what an optimisation may round differently.
    [[nodiscard]] size_t changedPixels(const Picture& other) const { return changes(other).size(); }

    /// A black picture with those pixels white.
    void writeChanges(const Picture& other, const std::filesystem::path& png) const;

private:
    [[nodiscard]] std::vector<size_t> changes(const Picture& other) const;

    int width_ = 0;
    int height_ = 0;
    std::vector<uint8_t> rgb_;
};

} // namespace wowee::test
