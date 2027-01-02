#include "world_files.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>

#include <glm/gtc/constants.hpp>
#include <nlohmann/json.hpp>

#include "stb_image_write.h"  // its code is in picture.cpp

namespace fs = std::filesystem;

namespace wowee::test {

namespace {

/// The games' chunks: a name spelled backwards, a length and the content.
Blob chunk(const char* name, const Blob& content) {
    Blob out;
    out.put(name[3], name[2], name[1], name[0], static_cast<uint32_t>(content.size()));
    return out.append(content);
}

uint32_t bgra(Rgba c) { return c.b | c.g << 8 | c.r << 16 | uint32_t(c.a) << 24; }

std::string lowerCase(std::string text) {
    std::ranges::transform(text, text.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return text;
}

/// Names one after another, and where each begins.
struct Names {
    uint32_t add(const std::string& name) {
        const auto [entry, isNew] = at.emplace(name, static_cast<uint32_t>(text.size()));
        if (isNew) text.text(name);
        return entry->second;
    }
    Blob text;
    std::map<std::string, uint32_t> at;
};

} // namespace

// ── Bytes and files ──────────────────────────────────────────

Blob& Blob::append(const void* data, size_t size) {
    const auto* from = static_cast<const uint8_t*>(data);
    bytes_.insert(bytes_.end(), from, from + size);
    return *this;
}

Blob& Blob::zeros(size_t count) {
    bytes_.resize(bytes_.size() + count);
    return *this;
}

void Blob::overwrite(size_t at, const void* data, size_t size) {
    if (at + size > bytes_.size()) throw std::out_of_range("Blob::set past the end");
    std::memcpy(&bytes_[at], data, size);
}

DataFolder::DataFolder(fs::path into) : folder_(into / "expansions/wotlk") {
    fs::remove_all(into);
    // The client takes a folder for the game's when all of these are in it.
    for (const char* name : {"character", "creature", "dbfilesclient", "interface", "world"}) {
        fs::create_directories(folder_ / name);
    }
}

void DataFolder::add(const std::string& name, const Blob& content) {
    std::string path = lowerCase(name);
    std::ranges::replace(path, '\\', '/');
    fs::create_directories((folder_ / path).parent_path());
    std::ofstream file(folder_ / path, std::ios::binary);
    file.write(reinterpret_cast<const char*>(content.bytes().data()),
               static_cast<std::streamsize>(content.size()));
    if (!file) throw std::runtime_error("cannot write " + (folder_ / path).string());
    sizes_[path] = content.size();
}

void DataFolder::finish() const {
    nlohmann::json entries = nlohmann::json::object();
    for (const auto& [path, size] : sizes_) {
        std::string name = path;
        std::ranges::replace(name, '/', '\\');
        entries[name] = {{"p", path}, {"s", size}, {"h", "0"}};
    }
    std::ofstream(folder_ / "manifest.json")
        << nlohmann::json{{"version", 1}, {"basePath", "."}, {"fileCount", sizes_.size()},
                          {"entries", entries}};
}

// ── Textures ─────────────────────────────────────────────────

Image paint(int width, int height, const std::function<Rgba(int, int)>& colour) {
    Image image{width, height, {}};
    image.pixels.reserve(size_t(width) * height);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) image.pixels.push_back(colour(x, y));
    }
    return image;
}

float speckle(int x, int y, int kind) {
    uint32_t n = uint32_t(x) * 73856093u ^ uint32_t(y) * 19349663u ^ uint32_t(kind) * 83492791u;
    n = (n ^ n >> 13) * 1274126177u;
    return float((n ^ n >> 16) & 0xff) / 255.0f;
}

Rgba shade(glm::vec3 colour, float light, float alpha) {
    return Rgba(glm::clamp(glm::vec4(colour * light, 255.0f * alpha), 0.0f, 255.0f));
}

namespace {

Image halved(const Image& image) {
    return paint(std::max(image.width / 2, 1), std::max(image.height / 2, 1), [&](int x, int y) {
        glm::uvec4 sum(2);  // rounds to the nearest
        for (const int dy : {0, 1}) {
            for (const int dx : {0, 1}) {
                sum += image.pixels[std::min(y * 2 + dy, image.height - 1) * image.width +
                                    std::min(x * 2 + dx, image.width - 1)];
            }
        }
        return Rgba(sum / 4u);
    });
}

/// At most 256 colours for a picture of any number, by leaving out as many of
/// the last bits as it takes.
struct Palette {
    explicit Palette(const Image& image) {
        for (;; ++dropped) {
            index.clear();
            for (const Rgba c : image.pixels) index.emplace(rounded(c), 0);
            if (index.size() <= 256) break;
        }
        uint8_t next = 0;
        for (auto& [colour, at] : index) at = next++;
    }
    [[nodiscard]] uint32_t rounded(Rgba c) const {
        const uint8_t mask = uint8_t(0xff << dropped);
        return bgra(Rgba(c.r & mask, c.g & mask, c.b & mask, 0));
    }
    int dropped = 0;
    std::map<uint32_t, uint8_t> index;
};

/// The palette file has one size only: the smaller ones would need colours
/// the palette has not got.
Blob paletteLevel(const Image& image, const Palette& palette) {
    Blob out;
    for (const Rgba c : image.pixels) out.put(palette.index.at(palette.rounded(c)));
    for (const Rgba c : image.pixels) out.put(c.a);
    return out;
}

/// Four by four pixels in eight bytes: two colours and, for each pixel, which
/// of the four steps between them is nearest.
void colourBlock(Blob& out, const std::array<Rgba, 16>& pixels) {
    const auto light = [](Rgba c) { return c.r * 2 + c.g * 5 + c.b; };
    const auto pack = [](Rgba c) {
        return static_cast<uint16_t>((c.r >> 3) << 11 | (c.g >> 2) << 5 | c.b >> 3);
    };
    const auto [dark, bright] = std::ranges::minmax_element(pixels, {}, light);
    const uint16_t first = pack(*bright), second = pack(*dark);
    // The first has to be the larger number, or the block means something else.
    const bool swapped = first < second;
    const Rgba from = swapped ? *dark : *bright, to = swapped ? *bright : *dark;
    out.put(std::max(first, second), std::min(first, second));

    const glm::vec3 line = glm::vec3(to) - glm::vec3(from);
    const float length = glm::dot(line, line);
    uint32_t bits = 0;
    for (int i = 0; i < 16 && first != second; ++i) {
        const float t = glm::dot(glm::vec3(pixels[i]) - glm::vec3(from), line) / length;
        constexpr uint32_t kCode[4] = {0, 2, 3, 1};  // from the first colour to the second
        bits |= kCode[std::clamp(int(std::lround(t * 3.0f)), 0, 3)] << (i * 2);
    }
    out.put(bits);
}

/// The same for transparency, with eight steps.
void alphaBlock(Blob& out, const std::array<Rgba, 16>& pixels) {
    uint8_t low = 255, high = 0;
    for (const Rgba c : pixels) {
        low = std::min(low, c.a);
        high = std::max(high, c.a);
    }
    out.put(high, low);
    uint64_t bits = 0;
    for (int i = 0; i < 16 && high != low; ++i) {
        const int step = ((high - pixels[i].a) * 7 + (high - low) / 2) / (high - low);
        const uint64_t code = step == 0 ? 0 : step == 7 ? 1 : step + 1;
        bits |= code << (i * 3);
    }
    out.append(&bits, 6);
}

Blob blockLevel(const Image& image, bool alpha) {
    Blob out;
    for (int y = 0; y < image.height; y += 4) {
        for (int x = 0; x < image.width; x += 4) {
            std::array<Rgba, 16> pixels;
            for (int i = 0; i < 16; ++i) {
                // The smallest sizes are less than a block.
                const int px = std::min(x + i % 4, image.width - 1);
                const int py = std::min(y + i / 4, image.height - 1);
                pixels[i] = image.pixels[py * image.width + px];
            }
            if (alpha) alphaBlock(out, pixels);
            colourBlock(out, pixels);
        }
    }
    return out;
}

} // namespace

Blob textureFile(const Image& image, TextureFormat format) {
    constexpr size_t kHeader = 148, kPalette = 256;
    const bool palette = format == TextureFormat::Palette;
    const Palette colours(palette ? image : Image{});
    const bool alpha = format != TextureFormat::Dxt1;

    std::array<uint32_t, 16> offsets{}, sizes{};
    Blob levels;
    Image level = image;
    for (size_t i = 0; i < offsets.size(); ++i) {
        const Blob bytes = palette ? paletteLevel(level, colours) : blockLevel(level, alpha);
        offsets[i] = static_cast<uint32_t>(kHeader + kPalette * 4 + levels.size());
        sizes[i] = static_cast<uint32_t>(bytes.size());
        levels.append(bytes);
        if (palette || level.pixels.size() == 1) break;
        level = halved(level);
    }

    Blob file;
    file.append("BLP2", 4).put(uint32_t{1});
    file.put(uint8_t(palette ? 1 : 2), uint8_t(alpha ? 8 : 0),
             uint8_t(format == TextureFormat::Dxt5 ? 7 : 0), uint8_t(!palette));
    file.put(image.width, image.height, offsets, sizes);
    for (const auto& [colour, at] : colours.index) file.put(colour);
    return file.zeros((kPalette - colours.index.size()) * 4).append(levels);
}

Blob ddsFile(const Image& image) {
    Blob levels;
    uint32_t count = 0, first = 0;
    for (Image level = image;; level = halved(level)) {
        levels.append(blockLevel(level, true));
        if (count++ == 0) first = static_cast<uint32_t>(levels.size());
        if (level.pixels.size() == 1) break;
    }
    constexpr uint32_t kHeader = 124, kFormat = 32, kFourCC = 0x4;
    constexpr uint32_t kFlags = 0xa1007;    // size, format, bytes and count of levels are given
    constexpr uint32_t kCaps = 0x401008;    // a texture with levels
    Blob file;
    file.append("DDS ", 4).put(kHeader, kFlags, image.height, image.width, first, 0u, count).zeros(11 * 4);
    file.put(kFormat, kFourCC).append("DXT5", 4).zeros(5 * 4).put(kCaps).zeros(4 * 4);
    return file.append(levels);
}

Blob pngFile(const Image& image) {
    Blob file;
    const auto write = [](void* to, void* data, int size) {
        static_cast<Blob*>(to)->append(data, static_cast<size_t>(size));
    };
    stbi_write_png_to_func(write, &file, image.width, image.height, 4, image.pixels.data(), 0);
    return file;
}

// ── Tables ───────────────────────────────────────────────────

void addTable(DataFolder& data, const std::string& name, std::vector<Row> rows) {
    size_t columns = 0;
    for (const Row& row : rows) columns = std::max(columns, row.size());
    Names names;
    names.add("");
    Blob cells;
    for (Row& row : rows) {
        row.resize(columns, Cell(0));
        for (const Cell& cell : row) cells.put(cell.text ? names.add(*cell.text) : cell.number);
    }
    Blob file;
    file.append("WDBC", 4);
    file.put(uint32_t(rows.size()), uint32_t(columns), uint32_t(columns * 4), uint32_t(names.text.size()));
    data.add("DBFilesClient\\" + name + ".dbc", file.append(cells).append(names.text));
}

// ── Shapes ───────────────────────────────────────────────────

Mesh& Mesh::part(int material) {
    parts.push_back({material, uint32_t(indices.size()), 0, uint32_t(vertices.size()), 0});
    return *this;
}

void Mesh::triangle(size_t a, size_t b, size_t c) {
    if (parts.empty()) part(0);
    for (const size_t i : {a, b, c}) indices.push_back(static_cast<uint16_t>(i));
    parts.back().indexCount = uint32_t(indices.size()) - parts.back().firstIndex;
    parts.back().vertexCount = uint32_t(vertices.size()) - parts.back().firstVertex;
}

Mesh& Mesh::quad(glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d, glm::vec2 repeat) {
    const size_t first = vertices.size();
    const glm::vec3 normal = glm::normalize(glm::cross(b - a, d - a));
    const glm::vec2 uvs[] = {{0, repeat.y}, repeat, {repeat.x, 0}, {0, 0}};
    int i = 0;
    for (const glm::vec3 at : {a, b, c, d}) vertices.push_back({at, normal, uvs[i++], colour_, bone_});
    triangle(first, first + 1, first + 2);
    triangle(first, first + 2, first + 3);
    return *this;
}

Mesh& Mesh::box(glm::vec3 l, glm::vec3 h, float yards) {
    const glm::vec3 size = (h - l) / yards;
    quad({h.x, l.y, l.z}, {h.x, h.y, l.z}, {h.x, h.y, h.z}, {h.x, l.y, h.z}, {size.y, size.z});
    quad({l.x, h.y, l.z}, {l.x, l.y, l.z}, {l.x, l.y, h.z}, {l.x, h.y, h.z}, {size.y, size.z});
    quad({h.x, h.y, l.z}, {l.x, h.y, l.z}, {l.x, h.y, h.z}, {h.x, h.y, h.z}, {size.x, size.z});
    quad({l.x, l.y, l.z}, {h.x, l.y, l.z}, {h.x, l.y, h.z}, {l.x, l.y, h.z}, {size.x, size.z});
    quad({l.x, l.y, h.z}, {h.x, l.y, h.z}, {h.x, h.y, h.z}, {l.x, h.y, h.z}, {size.x, size.y});
    quad({l.x, h.y, l.z}, {h.x, h.y, l.z}, {h.x, l.y, l.z}, {l.x, l.y, l.z}, {size.x, size.y});
    return *this;
}

Mesh& Mesh::cone(glm::vec3 base, float height, float bottomRadius, float topRadius) {
    constexpr int kSides = 8;
    const auto around = [&](int i, float radius, float z) {
        const float angle = glm::two_pi<float>() * float(i) / float(kSides);
        return base + glm::vec3(std::cos(angle) * radius, std::sin(angle) * radius, z);
    };
    for (int i = 0; i < kSides; ++i) {
        quad(around(i, bottomRadius, 0), around(i + 1, bottomRadius, 0), around(i + 1, topRadius, height),
             around(i, topRadius, height));
    }
    return *this;
}

Mesh& Mesh::ball(glm::vec3 centre, float radius, bool inside, int rings) {
    const int around = rings * 2;
    const size_t first = vertices.size();
    for (int ring = 0; ring <= rings; ++ring) {
        for (int i = 0; i <= around; ++i) {
            const float down = glm::pi<float>() * float(ring) / float(rings);
            const float turn = glm::two_pi<float>() * float(i) / float(around);
            const glm::vec3 out(std::sin(down) * std::cos(turn), std::sin(down) * std::sin(turn),
                                std::cos(down));
            vertices.push_back({centre + out * radius, inside ? -out : out,
                                {float(i) / float(around), float(ring) / float(rings)}, colour_, bone_});
        }
    }
    for (int ring = 0; ring < rings; ++ring) {
        for (int i = 0; i < around; ++i) {
            const size_t a = first + size_t(ring) * (around + 1) + i, b = a + around + 1;
            if (inside) {
                triangle(a, a + 1, b);
                triangle(a + 1, b + 1, b);
            } else {
                triangle(a, b, a + 1);
                triangle(a + 1, b, b + 1);
            }
        }
    }
    return *this;
}

glm::vec3 Mesh::low() const {
    glm::vec3 low = vertices.empty() ? glm::vec3(0.0f) : vertices.front().at;
    for (const Vertex& v : vertices) low = glm::min(low, v.at);
    return low;
}

glm::vec3 Mesh::high() const {
    glm::vec3 high = vertices.empty() ? glm::vec3(0.0f) : vertices.front().at;
    for (const Vertex& v : vertices) high = glm::max(high, v.at);
    return high;
}

// ── Models ───────────────────────────────────────────────────

glm::quat around(glm::vec3 axis, float degrees) { return glm::angleAxis(glm::radians(degrees), axis); }

std::vector<Track<glm::quat>::Key> swing(uint32_t ms, glm::vec3 axis, const std::vector<float>& degrees) {
    std::vector<Track<glm::quat>::Key> keys;
    const size_t steps = std::max<size_t>(degrees.size() - 1, 1);
    for (size_t i = 0; i < degrees.size(); ++i) {
        keys.push_back({static_cast<uint32_t>(ms * i / steps), around(axis, degrees[i])});
    }
    return keys;
}

namespace {

/// A file whose parts point at each other by their place in it.
class PointedFile {
public:
    explicit PointedFile(size_t header, size_t sequences = 1) : sequences_(sequences) { file_.zeros(header); }

    /// Puts something at the end and says where that is.
    uint32_t place(const Blob& content) {
        file_.align(16);
        const auto at = static_cast<uint32_t>(file_.size());
        file_.append(content);
        return at;
    }
    /// "So many of them, over there", as every list is pointed at.
    Blob list(size_t count, const Blob& content) {
        return Blob().put(uint32_t(count), count ? place(content) : 0u);
    }
    template <typename Value>
    Blob list(const std::vector<Value>& values) {
        return list(values.size(), Blob().append(values.data(), values.size() * sizeof(Value)));
    }

    [[nodiscard]] size_t sequences() const { return sequences_; }
    Blob& file() { return file_; }

private:
    Blob file_;
    size_t sequences_;
};

int16_t fixed(float value) { return static_cast<int16_t>(std::lround(value * 32767.0f)); }

template <typename Value>
void putValue(Blob& out, const Value& value) { out.put(value); }
struct Fixed { float value; };
void putValue(Blob& out, Fixed value) { out.put(fixed(value.value)); }
void putValue(Blob& out, const glm::quat& q) {
    // Shifted by half the range: -1 is stored as 0 and 0 as the largest number.
    for (const float part : {q.x, q.y, q.z, q.w}) {
        const long value = std::lround(part * 32767.0f);
        out.put(static_cast<int16_t>(value >= 0 ? value - 32768 : value + 32767));
    }
}

template <typename Stored, typename Value>
Blob track(PointedFile& file, const Track<Value>& track) {
    // Most without a clock of their own have a list for each sequence.
    const size_t lists = track.sequences.empty() ? 0 : track.clock || track.once ? 1 : file.sequences();
    Blob times, values;
    for (size_t i = 0; i < lists; ++i) {
        const auto& keys = track.sequences[std::min(i, track.sequences.size() - 1)];
        Blob keyTimes, keyValues;
        for (const auto& key : keys) {
            keyTimes.put(key.ms);
            putValue(keyValues, Stored{key.value});
        }
        times.append(file.list(keys.size(), keyTimes));
        values.append(file.list(keys.size(), keyValues));
    }
    constexpr uint16_t kLinear = 1;
    Blob out;
    out.put(kLinear, static_cast<int16_t>(track.clock ? *track.clock : -1));
    return out.append(file.list(lists, times)).append(file.list(lists, values));
}

/// A value over a particle's life, at its beginning, middle and end.
template <typename Value>
Blob lifeTrack(PointedFile& file, const std::vector<Value>& values) {
    const std::vector<uint16_t> times = {0, 16384, 32767};
    return Blob().append(file.list(times)).append(file.list(values));
}

Blob particles(PointedFile& file, const Model::Particles& p) {
    Blob out;
    out.zeros(476);
    const auto always = [&](size_t at, float value) { out.set(at, track<float>(file, Track<float>(value))); };
    out.set(0x00, int32_t{-1});
    out.set(0x04, p.flags);
    out.set(0x08, p.at);
    out.set(0x14, p.bone);
    out.set(0x16, p.texture);
    out.set(0x28, p.blend);
    out.set(0x29, uint8_t(p.shape));
    out.set(0x30, p.rows);
    out.set(0x32, p.columns);
    always(0x34, p.speed);
    always(0x48, p.speedVariation);
    always(0x5C, p.vertical);
    always(0x70, p.horizontal);
    always(0x84, p.gravity);
    always(0x98, p.lifetime);
    always(0xB0, p.perSecond);
    always(0xC8, p.area.x);
    always(0xDC, p.area.y);
    always(0xF0, 0.0f);
    out.set(0x104, lifeTrack(file, std::vector<glm::vec3>{p.colours[0], p.colours[1], p.colours[2]}));
    out.set(0x114, lifeTrack(file, std::vector<int16_t>{fixed(p.alphas[0]), fixed(p.alphas[1]),
                                                        fixed(p.alphas[2])}));
    out.set(0x124, lifeTrack(file, std::vector<glm::vec2>{glm::vec2(p.sizes[0]), glm::vec2(p.sizes[1]),
                                                          glm::vec2(p.sizes[2])}));
    return out;
}

Blob ribbon(PointedFile& file, const Model::Ribbon& r) {
    Blob out;
    out.put(int32_t{-1}, r.bone, r.at);
    out.append(file.list(std::vector<uint16_t>{r.texture}));
    out.append(file.list(std::vector<uint16_t>{r.surface}));
    out.append(track<glm::vec3>(file, Track<glm::vec3>(r.colour)));
    out.append(track<Fixed>(file, Track<float>(1.0f)));  // not see-through
    out.append(track<float>(file, Track<float>(r.above)));
    out.append(track<float>(file, Track<float>(r.below)));
    out.put(r.edgesPerSecond, r.lifetime, 0.0f, uint16_t{1}, uint16_t{1});
    out.append(track<uint8_t>(file, Track<uint8_t>()));  // which picture of the texture
    out.append(track<uint8_t>(file, Track<uint8_t>(1)));  // whether it shows
    return out.zeros(172 - out.size());
}

} // namespace

void addModel(DataFolder& data, const std::string& name, const Model& model) {
    const bool joins = std::ranges::any_of(model.surfaces, [](const auto& s) { return s.join.has_value(); });
    PointedFile file(joins ? 312 : 304, model.sequences.size());
    const Mesh& mesh = model.mesh;
    const glm::vec3 low = mesh.low(), high = mesh.high();
    const float radius = glm::length(high - low) / 2.0f;

    // ── The model itself ──
    Blob sequences;
    for (const auto& s : model.sequences) {
        constexpr uint32_t kInThisFile = 0x20;
        sequences.put(s.id, uint16_t{0}, s.ms, 0.0f, kInThisFile, int16_t{0x7fff}, uint16_t{0});
        sequences.put(0u, 0u, 150u, low, high, radius, int16_t{-1}, uint16_t{0});
    }
    Blob bones;
    for (const auto& b : model.bones) {
        bones.put(b.key, b.flags, b.parent, uint16_t{0}, 0u);
        bones.append(track<glm::vec3>(file, b.move)).append(track<glm::quat>(file, b.turn));
        bones.append(track<glm::vec3>(file, b.scale)).put(b.pivot);
    }
    Blob vertices;
    for (const auto& v : mesh.vertices) {
        vertices.put(v.at, uint8_t{255}, uint8_t{0}, uint8_t{0}, uint8_t{0});
        vertices.put(v.bone, uint8_t{0}, uint8_t{0}, uint8_t{0}, v.normal, v.uv, v.uv);
    }
    Blob fades;
    for (const auto& f : model.fades) {
        fades.append(track<glm::vec3>(file, f.colour)).append(track<Fixed>(file, f.alpha));
    }
    Blob textures;
    for (const auto& t : model.textures) {
        textures.put(t.type, uint32_t(t.wrapX | t.wrapY << 1), uint32_t(t.path.size() + 1),
                     file.place(Blob().text(t.path)));
    }
    Blob opacities;
    for (const auto& o : model.opacities) opacities.append(track<Fixed>(file, o));
    if (model.opacities.empty()) opacities.append(track<Fixed>(file, Track<float>(1.0f)));
    Blob scrolls;
    for (const auto& s : model.scrolls) {
        scrolls.append(track<glm::vec3>(file, s.move)).append(track<glm::quat>(file, s.turn));
        scrolls.append(track<glm::vec3>(file, s.scale));
    }
    Blob attachments;
    std::vector<uint16_t> attachmentLookup;
    for (size_t i = 0; i < model.attachments.size(); ++i) {
        const auto& a = model.attachments[i];
        attachmentLookup.resize(std::max(attachmentLookup.size(), size_t{a.id} + 1), uint16_t{0xffff});
        attachmentLookup[a.id] = uint16_t(i);
        attachments.put(a.id, uint32_t(a.bone), a.at);
        attachments.append(track<uint8_t>(file, Track<uint8_t>(1)));
    }
    Blob ribbons, emitters;
    for (const auto& r : model.ribbons) ribbons.append(ribbon(file, r));
    for (const auto& p : model.particles) emitters.append(particles(file, p));

    // Each surface has its own row in every list the skin looks things up in.
    Blob materials;
    std::vector<uint16_t> textureLookup, coordinates, joinLookup, opacityLookup, scrollLookup, boneLookup;
    for (const auto& s : model.surfaces) {
        constexpr uint16_t kNone = 0xffff;
        materials.put(s.flags, uint16_t(s.blend));
        textureLookup.push_back(uint16_t(s.texture));
        textureLookup.push_back(uint16_t(s.secondTexture < 0 ? s.texture : s.secondTexture));
        coordinates.push_back(s.mirror ? kNone : uint16_t{0});
        coordinates.push_back(s.mirrorSecond ? kNone : uint16_t{0});
        joinLookup.push_back(0);  // the first texture's own, which the client does not read
        joinLookup.push_back(uint16_t(s.join.value_or(Model::JoinMod)));
        opacityLookup.push_back(uint16_t(std::max(s.opacity, 0)));
        for (const int scroll : {s.scroll, s.secondScroll}) {
            scrollLookup.push_back(scroll < 0 ? kNone : uint16_t(scroll));
        }
    }
    for (size_t i = 0; i < model.bones.size(); ++i) boneLookup.push_back(uint16_t(i));

    Blob head;
    head.append("MD20", 4).put(uint32_t{264}).append(file.list(name.size() + 1, Blob().text(name)));
    constexpr uint32_t kJoins = 0x08;
    head.put(joins ? kJoins : 0u).append(file.list(model.clocks)).append(file.list(model.sequences.size(), sequences));
    head.append(file.list(0, {})).append(file.list(model.bones.size(), bones)).append(file.list(0, {}));
    head.append(file.list(mesh.vertices.size(), vertices)).put(1u);
    head.append(file.list(model.fades.size(), fades)).append(file.list(model.textures.size(), textures));
    head.append(file.list(std::max<size_t>(model.opacities.size(), 1), opacities));
    head.append(file.list(model.scrolls.size(), scrolls)).append(file.list(0, {}));
    head.append(file.list(model.surfaces.size(), materials)).append(file.list(boneLookup));
    head.append(file.list(textureLookup)).append(file.list(coordinates));
    head.append(file.list(opacityLookup)).append(file.list(scrollLookup));
    head.put(low, high, radius, low, high, radius);
    for (int i = 0; i < 3; ++i) head.append(file.list(0, {}));  // nothing to walk into
    head.append(file.list(model.attachments.size(), attachments)).append(file.list(attachmentLookup));
    for (int i = 0; i < 4; ++i) head.append(file.list(0, {}));  // events, lights, cameras
    head.append(file.list(model.ribbons.size(), ribbons));
    head.append(file.list(model.particles.size(), emitters));
    if (joins) head.append(file.list(joinLookup));
    file.file().set(0, head);
    data.add(name, file.file());

    // ── The skin: what is drawn how ──
    PointedFile skin(48);
    std::vector<uint16_t> everyVertex(mesh.vertices.size());
    for (size_t i = 0; i < everyVertex.size(); ++i) everyVertex[i] = uint16_t(i);
    Blob vertexBones, sections, batches;
    for (const auto& v : mesh.vertices) vertexBones.put(v.bone, uint8_t{0}, uint8_t{0}, uint8_t{0});
    for (size_t i = 0; i < mesh.parts.size(); ++i) {
        const auto& part = mesh.parts[i];
        const auto& s = model.surfaces.at(part.material);
        sections.put(s.geoset, uint16_t{0}, uint16_t(part.firstVertex), uint16_t(part.vertexCount));
        sections.put(uint16_t(part.firstIndex), uint16_t(part.indexCount), uint16_t(boneLookup.size()));
        sections.put(uint16_t{0}, uint16_t{1}, uint16_t{0}, (low + high) / 2.0f, (low + high) / 2.0f, radius);
        batches.put(uint8_t{0}, s.priority, uint16_t(joins ? part.material * 2 : 0), uint16_t(i), uint16_t(i), int16_t(s.fade));
        batches.put(uint16_t(part.material), uint16_t{0}, uint16_t(s.secondTexture < 0 ? 1 : 2));
        batches.put(uint16_t(part.material * 2), uint16_t(part.material * 2), uint16_t(part.material),
                    uint16_t(part.material * 2));
    }
    Blob skinHead;
    skinHead.append("SKIN", 4).append(skin.list(everyVertex)).append(skin.list(mesh.indices));
    skinHead.append(skin.list(mesh.vertices.size(), vertexBones));
    skinHead.append(skin.list(mesh.parts.size(), sections)).append(skin.list(mesh.parts.size(), batches));
    skinHead.put(uint32_t(boneLookup.size()));
    skin.file().set(0, skinHead);
    data.add(name.substr(0, name.size() - 3) + "00.skin", skin.file());
}

// ── Buildings ────────────────────────────────────────────────

namespace {

Blob groupLiquid(const Building::Liquid& liquid) {
    const int columns = liquid.tilesX + 1, rows = liquid.tilesY + 1;
    Blob out;
    out.put(columns, rows, liquid.tilesX, liquid.tilesY, liquid.corner, uint16_t{0});
    for (int i = 0; i < columns * rows; ++i) out.put(0u, liquid.corner.z);
    for (int i = 0; i < liquid.tilesX * liquid.tilesY; ++i) out.put(uint8_t{0});
    return out;
}

} // namespace

void addBuilding(DataFolder& data, const std::string& name, const Building& building) {
    const Blob version = chunk("MVER", Blob().put(uint32_t{17}));

    glm::vec3 low = building.groups.front().mesh.low(), high = building.groups.front().mesh.high();
    Names textures, groupNames, modelNames;
    groupNames.add("");
    Blob groupInfo;
    for (const auto& g : building.groups) {
        low = glm::min(low, g.mesh.low());
        high = glm::max(high, g.mesh.high());
        groupInfo.put(g.flags, g.mesh.low(), g.mesh.high(), groupNames.add(g.name));
    }
    Blob materials;
    for (const auto& m : building.materials) {
        materials.put(m.flags, 0u, uint32_t(m.blend), textures.add(m.texture));
        materials.zeros(64 - 16);
    }
    Blob furniture;
    for (const auto& f : building.furniture) {
        const glm::quat turn = glm::angleAxis(glm::radians(f.facingDeg), glm::vec3(0, 0, 1));
        furniture.put(modelNames.add(f.model), f.at, turn.x, turn.y, turn.z, turn.w, f.scale, bgra(f.colour));
    }
    // Every group lists the portals out of it, one after the other.
    Blob corners, portals, references;
    std::vector<uint16_t> firstReference, referenceCount;
    uint16_t cornerCount = 0;
    for (const auto& p : building.portals) {
        const glm::vec3 normal = glm::normalize(glm::cross(p.corners[1] - p.corners[0],
                                                           p.corners[2] - p.corners[0]));
        portals.put(cornerCount, uint16_t(p.corners.size()), normal, -glm::dot(normal, p.corners[0]));
        for (const glm::vec3 corner : p.corners) corners.put(corner);
        cornerCount += uint16_t(p.corners.size());
    }
    uint16_t referencesSoFar = 0;
    for (int g = 0; g < int(building.groups.size()); ++g) {
        firstReference.push_back(referencesSoFar);
        for (size_t i = 0; i < building.portals.size(); ++i) {
            const auto& p = building.portals[i];
            if (p.from != g && p.to != g) continue;
            references.put(uint16_t(i), uint16_t(p.from == g ? p.to : p.from),
                           int16_t(p.from == g ? 1 : -1), uint16_t{0});
            ++referencesSoFar;
        }
        referenceCount.push_back(uint16_t(referencesSoFar - firstReference.back()));
    }
    Blob set;
    set.append("Set_$DefaultGlobal\0", 20).put(0u, uint32_t(building.furniture.size()), 0u);

    const Rgba ambient(80, 80, 80, 255);
    Blob head;
    head.put(uint32_t(building.materials.size()), uint32_t(building.groups.size()),
             uint32_t(building.portals.size()), 0u, uint32_t(modelNames.at.size()),
             uint32_t(building.furniture.size()), 1u, bgra(ambient), 1u, low, high, 0u);
    Blob root = version;
    root.append(chunk("MOHD", head)).append(chunk("MOTX", textures.text)).append(chunk("MOMT", materials));
    root.append(chunk("MOGN", groupNames.text)).append(chunk("MOGI", groupInfo));
    root.append(chunk("MOPV", corners)).append(chunk("MOPT", portals)).append(chunk("MOPR", references));
    root.append(chunk("MODS", set)).append(chunk("MODN", modelNames.text)).append(chunk("MODD", furniture));
    data.add(name, root);

    for (size_t i = 0; i < building.groups.size(); ++i) {
        const auto& g = building.groups[i];
        const Mesh& mesh = g.mesh;
        Blob triangles, points, normals, coordinates, colours, batches;
        for (const auto& v : mesh.vertices) {
            points.put(v.at);
            normals.put(v.normal);
            coordinates.put(v.uv);
            colours.put(bgra(v.colour));
        }
        for (const auto& part : mesh.parts) {
            constexpr uint8_t kDrawn = 0x20;
            for (uint32_t t = 0; t < part.indexCount / 3; ++t) triangles.put(kDrawn, uint8_t(part.material));
            batches.put(glm::i16vec3(glm::floor(mesh.low())), glm::i16vec3(glm::ceil(mesh.high())));
            batches.put(part.firstIndex, uint16_t(part.indexCount), uint16_t(part.firstVertex),
                        uint16_t(part.firstVertex + part.vertexCount - 1), uint8_t{0}, uint8_t(part.material));
        }
        const auto batchCount = uint16_t(mesh.parts.size());
        const bool indoor = g.flags & Building::Indoor;
        Blob body;
        body.put(groupNames.add(g.name), 0u, g.flags, mesh.low(), mesh.high());
        body.put(firstReference[i], referenceCount[i], uint16_t{0}, uint16_t(indoor ? batchCount : 0),
                 uint16_t(indoor ? 0 : batchCount), uint16_t{0}, 0u);
        body.put(g.liquid ? g.liquid->type : 0u, uint32_t(i), 0u, 0u);
        body.append(chunk("MOPY", triangles));
        body.append(chunk("MOVI", Blob().append(mesh.indices.data(), mesh.indices.size() * 2)));
        body.append(chunk("MOVT", points)).append(chunk("MONR", normals)).append(chunk("MOTV", coordinates));
        body.append(chunk("MOBA", batches));
        if (indoor) body.append(chunk("MOCV", colours));
        if (g.liquid) body.append(chunk("MLIQ", groupLiquid(*g.liquid)));

        char number[16];
        std::snprintf(number, sizeof number, "_%03d.wmo", int(i));
        data.add(name.substr(0, name.size() - 4) + number, Blob(version).append(chunk("MOGP", body)));
    }
}

// ── Land ─────────────────────────────────────────────────────

namespace {

/// Where things are placed in a map's own files: from its north-west corner,
/// with y up. Facings there count from the south.
glm::vec3 fromCorner(glm::vec3 at) {
    return {32.0f * kTileYards - at.y, at.z, 32.0f * kTileYards - at.x};
}

Blob buildingPlacement(uint32_t nameIndex, uint32_t id, const Placed& p) {
    Blob out;
    out.put(nameIndex, id, fromCorner(p.at), 0.0f, p.facingDeg + 180.0f, 0.0f, glm::vec3(0.0f), glm::vec3(0.0f));
    return out.put(uint16_t{0}, uint16_t{0}, uint16_t{0}, uint16_t(std::lround(p.scale * 1024.0f)));
}

/// The amounts of a layer from north-west to south-east, 0 to 255.
std::array<uint8_t, 4096> amounts(const Land::Layer& layer, glm::vec2 corner) {
    std::array<uint8_t, 4096> out;
    for (int i = 0; i < 4096; ++i) {
        const float step = kChunkYards / 64.0f;
        const float amount = layer.amount(corner.x - (float(i / 64) + 0.5f) * step,
                                          corner.y - (float(i % 64) + 0.5f) * step);
        out[i] = static_cast<uint8_t>(std::lround(std::clamp(amount, 0.0f, 1.0f) * 255.0f));
    }
    return out;
}

/// Runs of the same value, each row by itself.
void putPacked(Blob& out, const std::array<uint8_t, 4096>& values) {
    for (int row = 0; row < 64; ++row) {
        for (int at = 0; at < 64;) {
            const uint8_t value = values[row * 64 + at];
            int length = 1;
            while (at + length < 64 && values[row * 64 + at + length] == value) ++length;
            out.put(uint8_t(0x80 | length), value);
            at += length;
        }
    }
}

void putHalfBytes(Blob& out, const std::array<uint8_t, 4096>& values) {
    for (int i = 0; i < 4096; i += 2) {
        out.put(uint8_t((values[i] + 8) / 17 | (values[i + 1] + 8) / 17 << 4));
    }
}

/// Nine rows of nine points with eight between, starting in the north-west.
constexpr int kPoints = 145;
glm::vec2 pointOf(int i, glm::vec2 corner) {
    const int row = i / 17, rest = i % 17;
    const bool between = rest >= 9;
    const float step = kChunkYards / 8.0f, half = between ? 0.5f : 0.0f;
    return corner - glm::vec2(float(row) + half, float(between ? rest - 9 : rest) + half) * step;
}

Blob landChunk(const Land& land, const Land::Chunk& chunk, int column, int row, glm::vec2 corner) {
    Blob heights, normals;
    for (int i = 0; i < kPoints; ++i) {
        const glm::vec2 at = pointOf(i, corner);
        heights.put(land.height(at.x, at.y));
        const glm::vec3 normal = glm::normalize(
            glm::vec3(land.height(at.x - 0.5f, at.y) - land.height(at.x + 0.5f, at.y),
                      land.height(at.x, at.y - 0.5f) - land.height(at.x, at.y + 0.5f), 1.0f));
        normals.put(glm::i8vec3(glm::round(normal * 127.0f)));
    }
    normals.zeros(13);

    Blob layers, alpha;
    for (size_t i = 0; i < chunk.layers.size(); ++i) {
        const Land::Layer& layer = chunk.layers[i];
        constexpr uint32_t kHasAmounts = 0x100, kPacked = 0x200;
        const uint32_t flags = i == 0 ? 0 : kHasAmounts | (chunk.packed ? kPacked : 0);
        layers.put(layer.texture, flags, uint32_t(alpha.size()), layer.clutter);
        if (i == 0) continue;
        const auto values = amounts(layer, corner);
        chunk.packed ? putPacked(alpha, values) : putHalfBytes(alpha, values);
    }

    uint32_t flags = 0;
    Blob liquid;
    if (chunk.liquid && !chunk.liquidInOneList) {
        flags = 0x4u << int(*chunk.liquid);
        liquid.put(chunk.liquidHeight, chunk.liquidHeight);
        for (int i = 0; i < 81; ++i) liquid.put(0u, chunk.liquidHeight);
        for (int i = 0; i < 64; ++i) liquid.put(uint8_t{4});
    }

    Blob head;
    head.zeros(128);
    Blob body;
    const auto add = [&](const char* name, const Blob& content, size_t placeAt) {
        head.set(placeAt, uint32_t(head.size() + body.size()));
        body.append(test::chunk(name, content));
    };
    add("MCVT", heights, 20);
    add("MCNR", normals, 24);
    add("MCLY", layers, 28);
    add("MCAL", alpha, 36);
    head.set(40, uint32_t(alpha.size() + 8));
    if (liquid.size() > 0) {
        add("MCLQ", liquid, 0x60);
        head.set(0x64, uint32_t(liquid.size() + 8));
    }
    head.set(0, flags);
    head.set(4, column);
    head.set(8, row);
    head.set(12, uint32_t(chunk.layers.size()));
    head.set(52, chunk.area);
    head.set(60, chunk.holes);
    head.set(80, chunk.bare);
    head.set(104, glm::vec3(corner, 0.0f));
    return test::chunk("MCNK", head.append(body));
}

/// The third version's list of liquids: one for the whole tile.
Blob liquidList(const std::vector<Land::Chunk>& chunks) {
    constexpr size_t kHeads = 256 * 12;
    Blob heads, bodies;
    for (const Land::Chunk& chunk : chunks) {
        if (!chunk.liquid || !chunk.liquidInOneList) {
            heads.zeros(12);
            continue;
        }
        const auto at = uint32_t(kHeads + bodies.size());
        heads.put(at, 1u, 0u);
        bodies.put(uint16_t(int(*chunk.liquid) + 1), uint16_t{0}, chunk.liquidHeight, chunk.liquidHeight);
        bodies.put(uint8_t{0}, uint8_t{0}, uint8_t{8}, uint8_t{8}, 0u, at + 24);
        for (int i = 0; i < 81; ++i) bodies.put(chunk.liquidHeight);
    }
    return bodies.size() > 0 ? chunk("MH2O", heads.append(bodies)) : Blob();
}

bool isOnTile(const Placed& p, glm::vec2 corner) {
    return p.at.x <= corner.x && p.at.x > corner.x - kTileYards && p.at.y <= corner.y &&
           p.at.y > corner.y - kTileYards;
}

std::string mapFile(const std::string& map, const std::string& rest) {
    return "World\\Maps\\" + map + "\\" + map + rest;
}

} // namespace

void addLand(DataFolder& data, const std::string& map, const Land& land, int firstTile, int lastTile) {
    const Blob version = chunk("MVER", Blob().put(uint32_t{18}));
    Blob tiles;
    for (int y = 0; y < 64; ++y) {
        for (int x = 0; x < 64; ++x) {
            const bool there = std::min(x, y) >= firstTile && std::max(x, y) <= lastTile;
            tiles.put(uint32_t(there), 0u);
        }
    }
    data.add(mapFile(map, ".wdt"),
             Blob(version).append(chunk("MPHD", Blob().zeros(32))).append(chunk("MAIN", tiles)));

    uint32_t id = 1;
    for (int tileY = firstTile; tileY <= lastTile; ++tileY) {
        for (int tileX = firstTile; tileX <= lastTile; ++tileX) {
            const glm::vec2 corner(float(32 - tileY) * kTileYards, float(32 - tileX) * kTileYards);
            Blob textures;
            for (const std::string& name : land.textures) textures.text(name);

            // A name may be there once for each that stands there.
            Blob modelNames, models, buildingNames, buildings;
            uint32_t modelCount = 0, buildingCount = 0;
            for (const Placed& p : land.models) {
                if (!isOnTile(p, corner)) continue;
                modelNames.text(p.name);
                models.put(modelCount++, id++, fromCorner(p.at), 0.0f, p.facingDeg + 180.0f, 0.0f,
                           uint16_t(std::lround(p.scale * 1024.0f)), uint16_t{0});
            }
            for (const Placed& p : land.buildings) {
                if (!isOnTile(p, corner)) continue;
                buildingNames.text(p.name);
                buildings.append(buildingPlacement(buildingCount++, id++, p));
            }

            std::vector<Land::Chunk> chunks;
            Blob drawn;
            for (int i = 0; i < 256; ++i) {
                const glm::vec2 at = corner - glm::vec2(float(i / 16), float(i % 16)) * kChunkYards;
                chunks.push_back(land.chunk(at.x - kChunkYards / 2, at.y - kChunkYards / 2));
                drawn.append(landChunk(land, chunks.back(), i % 16, i / 16, at));
            }

            Blob file = version;
            file.append(chunk("MTEX", textures)).append(chunk("MMDX", modelNames));
            file.append(chunk("MWMO", buildingNames)).append(chunk("MDDF", models));
            file.append(chunk("MODF", buildings)).append(liquidList(chunks)).append(drawn);
            data.add(mapFile(map, "_" + std::to_string(tileX) + "_" + std::to_string(tileY) + ".adt"), file);
        }
    }
}

void addIndoorMap(DataFolder& data, const std::string& map, const Placed& building) {
    constexpr uint32_t kIsOneBuilding = 1;
    Blob file = chunk("MVER", Blob().put(uint32_t{18}));
    file.append(chunk("MPHD", Blob().put(kIsOneBuilding).zeros(28)));
    file.append(chunk("MAIN", Blob().zeros(64 * 64 * 8)));
    file.append(chunk("MWMO", Blob().text(building.name)));
    file.append(chunk("MODF", buildingPlacement(0, 1, building)));
    data.add(mapFile(map, ".wdt"), file);
}

} // namespace wowee::test
