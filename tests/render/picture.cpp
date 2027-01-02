#include "picture.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#include "stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

namespace wowee::test {

namespace {

constexpr int kStep = 16;  // of 255

int distance(const uint8_t* a, const uint8_t* b) {
    return std::max({std::abs(a[0] - b[0]), std::abs(a[1] - b[1]), std::abs(a[2] - b[2])});
}

std::string hex(const Colour& colour) {
    char text[7];
    std::snprintf(text, sizeof text, "%02x%02x%02x", colour[0], colour[1], colour[2]);
    return text;
}

} // namespace

std::vector<std::string> Cells::toText() const {
    std::vector<std::string> rows(kRows);
    for (size_t i = 0; i < colours.size(); ++i) {
        std::string& row = rows[i / kColumns];
        if (!row.empty()) row += ' ';
        row += hex(colours[i]);
    }
    return rows;
}

std::optional<Cells> Cells::fromText(const std::vector<std::string>& rows) {
    constexpr size_t kCell = 7;  // six digits and a space
    if (rows.size() != kRows) return std::nullopt;
    Cells cells;
    for (int y = 0; y < kRows; ++y) {
        if (rows[y].size() != kColumns * kCell - 1) return std::nullopt;
        for (int x = 0; x < kColumns; ++x) {
            const std::string digits = rows[y].substr(x * kCell, kCell - 1);
            if (digits.find_first_not_of("0123456789abcdef") != std::string::npos) return std::nullopt;
            const unsigned long value = std::stoul(digits, nullptr, 16);
            cells.colours[y * kColumns + x] = {static_cast<uint8_t>(value >> 16),
                                               static_cast<uint8_t>(value >> 8),
                                               static_cast<uint8_t>(value)};
        }
    }
    return cells;
}

std::string Cells::differenceFrom(const Cells& expected) const {
    size_t off = 0, worst = 0;
    int most = kTolerance;
    for (size_t i = 0; i < colours.size(); ++i) {
        const int distance = test::distance(colours[i].data(), expected.colours[i].data());
        if (distance <= kTolerance) continue;
        ++off;
        if (distance > most) {
            most = distance;
            worst = i;
        }
    }
    if (off == 0) return "";
    return std::to_string(off) + " of " + std::to_string(colours.size()) +
           " cells are off, the most at column " + std::to_string(worst % kColumns + 1) + ", row " +
           std::to_string(worst / kColumns + 1) + ": colour " + hex(colours[worst]) + ", expected " +
           hex(expected.colours[worst]);
}

Picture::Picture(const std::filesystem::path& png) {
    int channels = 0;
    const std::unique_ptr<uint8_t, void (*)(void*)> pixels(
        stbi_load(png.string().c_str(), &width_, &height_, &channels, 3), stbi_image_free);
    if (!pixels) throw std::runtime_error("no picture in " + png.string());
    rgb_.assign(pixels.get(), pixels.get() + size_t(width_) * height_ * 3);
}

Picture::Picture(int width, int height, std::vector<uint8_t> rgb)
    : width_(width), height_(height), rgb_(std::move(rgb)) {}

Cells Picture::cells() const {
    Cells cells;
    for (int row = 0; row < Cells::kRows; ++row) {
        const int top = height_ * row / Cells::kRows, bottom = height_ * (row + 1) / Cells::kRows;
        for (int column = 0; column < Cells::kColumns; ++column) {
            const int left = width_ * column / Cells::kColumns;
            const int right = width_ * (column + 1) / Cells::kColumns;
            std::array<uint64_t, 3> sum{};
            for (int y = top; y < bottom; ++y) {
                for (int x = left; x < right; ++x) {
                    for (int c = 0; c < 3; ++c) sum[c] += rgb_[(size_t(y) * width_ + x) * 3 + c];
                }
            }
            const uint64_t count = std::max(1, (bottom - top) * (right - left));
            for (int c = 0; c < 3; ++c) {
                cells.colours[row * Cells::kColumns + column][c] =
                    static_cast<uint8_t>((sum[c] + count / 2) / count);
            }
        }
    }
    return cells;
}

std::vector<size_t> Picture::changes(const Picture& other) const {
    if (width_ != other.width_ || height_ != other.height_) {
        throw std::runtime_error("two pictures of one view have different sizes");
    }
    std::vector<size_t> found;
    for (size_t i = 0; i < rgb_.size() / 3; ++i) {
        if (distance(&rgb_[i * 3], &other.rgb_[i * 3]) > kStep) found.push_back(i);
    }
    return found;
}

void Picture::writeChanges(const Picture& other, const std::filesystem::path& png) const {
    std::vector<uint8_t> mask(rgb_.size() / 3, 0);
    for (const size_t i : changes(other)) mask[i] = 255;
    stbi_write_png(png.string().c_str(), width_, height_, 1, mask.data(), width_);
}

} // namespace wowee::test
