#pragma once

// Writers for the game's file formats, as much of each as the client reads.
//
// Nothing in the game's formats is free to ship, so what the fake_* scenes show
// is described in fake_world.cpp and written to a folder when a test runs.
// Positions are x north, y west, z up, as the server counts them, and models
// and buildings are described around their own origin with x forward.

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace wowee::test {

using Rgba = glm::u8vec4;

/// Bytes in the making, little end first like everything in these formats.
class Blob {
public:
    template <typename... Values>
    Blob& put(const Values&... values) {
        (append(&values, sizeof values), ...);
        return *this;
    }
    Blob& append(const void* data, size_t size);
    Blob& append(const Blob& other) { return append(other.bytes_.data(), other.size()); }
    /// With the zero that ends it.
    Blob& text(const std::string& value) { return append(value.c_str(), value.size() + 1); }
    Blob& zeros(size_t count);
    Blob& align(size_t to) { return zeros((to - size() % to) % to); }

    template <typename Value>
    void set(size_t at, const Value& value) { overwrite(at, &value, sizeof value); }
    void set(size_t at, const Blob& part) { overwrite(at, part.bytes_.data(), part.size()); }

    [[nodiscard]] size_t size() const { return bytes_.size(); }
    [[nodiscard]] const std::vector<uint8_t>& bytes() const { return bytes_; }

private:
    void overwrite(size_t at, const void* data, size_t size);
    std::vector<uint8_t> bytes_;
};

/// The folder an extracted game would be in.
class DataFolder {
public:
    explicit DataFolder(std::filesystem::path into);
    /// `name` as the game says it, with backslashes.
    void add(const std::string& name, const Blob& content);
    /// The list of all files. Last: without it the client sees no data here.
    void finish() const;

private:
    std::filesystem::path folder_;
    std::map<std::string, size_t> sizes_;
};

// ── Textures ─────────────────────────────────────────────────

struct Image {
    int width = 0, height = 0;  ///< powers of two
    std::vector<Rgba> pixels;
};
Image paint(int width, int height, const std::function<Rgba(int x, int y)>& colour);

/// 0 to 1, the same for the same place, and nothing like its neighbours'.
float speckle(int x, int y, int kind = 1);
Rgba shade(glm::vec3 colour, float light, float alpha = 1.0f);

enum class TextureFormat { Palette, Dxt1, Dxt5 };  // Dxt1 without transparency
/// With all smaller sizes, except in a palette's colours.
Blob textureFile(const Image& image, TextureFormat format);
/// Upgraded textures, which lie beside the game's own: Dxt5 with all smaller
/// sizes, and a PNG.
Blob ddsFile(const Image& image);
Blob pngFile(const Image& image);

// ── Tables ───────────────────────────────────────────────────

struct Cell {
    template <typename Number, std::enable_if_t<std::is_arithmetic_v<Number> || std::is_enum_v<Number>, int> = 0>
    Cell(Number value) {
        if constexpr (std::is_floating_point_v<Number>) {
            number = glm::floatBitsToUint(static_cast<float>(value));
        } else {
            number = static_cast<uint32_t>(value);
        }
    }
    Cell(const char* value) : text(value) {}
    Cell(std::string value) : text(std::move(value)) {}
    uint32_t number = 0;
    std::optional<std::string> text;
};
using Row = std::vector<Cell>;
/// `name` is without its folder and ending. Short rows are filled up with zeros.
void addTable(DataFolder& data, const std::string& name, std::vector<Row> rows);

// ── Shapes, for models and buildings ─────────────────────────

struct Mesh {
    struct Vertex {
        glm::vec3 at{0.0f};
        glm::vec3 normal{0.0f, 0.0f, 1.0f};
        glm::vec2 uv{0.0f};
        Rgba colour{255};    ///< buildings
        uint8_t bone = 0;    ///< models
    };
    /// Triangles drawn together, with a material of the building or a surface
    /// of the model.
    struct Part {
        int material = 0;
        uint32_t firstIndex = 0, indexCount = 0;
        uint32_t firstVertex = 0, vertexCount = 0;
    };

    /// What is added from here on is drawn with this material, by this bone
    /// and in this colour.
    Mesh& part(int material);
    Mesh& bone(uint8_t index) { bone_ = index; return *this; }
    Mesh& colour(Rgba value) { colour_ = value; return *this; }

    /// Counter-clockwise from in front. The texture is laid over it `repeat`
    /// times, its top left corner at d.
    Mesh& quad(glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d, glm::vec2 repeat = glm::vec2(1.0f));
    /// Seen from outside, the texture every `yards`.
    Mesh& box(glm::vec3 low, glm::vec3 high, float yards = 2.0f);
    /// Standing on z, narrowing toward the top, which is open.
    Mesh& cone(glm::vec3 base, float height, float bottomRadius, float topRadius);
    Mesh& ball(glm::vec3 centre, float radius, bool inside = false, int rings = 10);

    [[nodiscard]] glm::vec3 low() const;
    [[nodiscard]] glm::vec3 high() const;

    std::vector<Vertex> vertices;
    std::vector<uint16_t> indices;
    std::vector<Part> parts;

private:
    void triangle(size_t a, size_t b, size_t c);
    uint8_t bone_ = 0;
    Rgba colour_{255};
};

// ── Models ───────────────────────────────────────────────────

constexpr glm::vec3 kForward{1, 0, 0}, kLeft{0, 1, 0}, kUp{0, 0, 1};
glm::quat around(glm::vec3 axis, float degrees);

/// A value over time.
template <typename Value>
struct Track {
    struct Key {
        uint32_t ms;
        Value value;
    };
    Track() = default;
    Track(Value always) : sequences{{{0, always}}} {}
    /// The same in every sequence.
    Track(std::vector<Key> keys) : sequences{std::move(keys)} {}

    std::vector<std::vector<Key>> sequences;
    /// Runs on this clock of the model's instead of with its sequence.
    std::optional<uint16_t> clock;
    /// Written down once and not for each sequence, as the game's files do with
    /// what never changes.
    bool once = false;
};
/// Through these angles about `axis`, spread evenly over `ms`.
std::vector<Track<glm::quat>::Key> swing(uint32_t ms, glm::vec3 axis, const std::vector<float>& degrees);

struct Model {
    enum Blend : uint16_t { Opaque, AlphaKey, Alpha, Add, AddAlpha, Mod, Mod2x, BlendAdd };
    enum SurfaceFlag : uint16_t { Unlit = 0x01, Unfogged = 0x02, TwoSided = 0x04 };
    /// Turns to whoever looks at it: all the way, or about its own y or z only.
    enum BoneFlag : uint32_t { Billboard = 0x08, BillboardAcross = 0x20, BillboardUpright = 0x40 };
    /// How a second texture joins the first. NA: without its transparency.
    enum Join : uint16_t { JoinOpaque = 0, JoinMod = 1, JoinAdd = 3, JoinMod2x = 4, JoinMod2xNA = 6, JoinAddNA = 7 };

    struct Texture {
        std::string path;    ///< empty when `type` says who chooses it
        bool wrapX = true, wrapY = true;
        uint32_t type = 0;   ///< 11 to 13: the skins of a creature's display row
    };
    struct Sequence {
        uint16_t id = 0;
        uint32_t ms = 1000;
    };
    struct Bone {
        int16_t parent = -1;
        glm::vec3 pivot{0.0f};
        int32_t key = -1;    ///< the client looks for some bones of a body by number
        uint32_t flags = 0;
        Track<glm::vec3> move;
        Track<glm::quat> turn;
        Track<glm::vec3> scale;
    };
    struct Fade {
        Track<glm::vec3> colour{glm::vec3(1.0f)};
        Track<float> alpha{1.0f};
    };
    struct Scroll {
        Track<glm::vec3> move;
        Track<glm::quat> turn;
        Track<glm::vec3> scale;
    };
    /// How a part of the mesh is drawn; Part::material counts these.
    struct Surface {
        int texture = 0;
        Blend blend = Opaque;
        uint16_t flags = 0;
        int fade = -1;
        int scroll = -1, secondScroll = -1;
        int opacity = -1;
        int secondTexture = -1;
        std::optional<Join> join;  ///< for creatures: one with it gives the model the list of them
        bool mirror = false, mirrorSecond = false;  ///< the texture shows the surroundings
        int8_t priority = 0;
        uint16_t geoset = 0;
    };
    struct Particles {
        enum Shape : uint8_t { Plane = 1, Sphere = 2 };
        enum Flag : uint32_t { OnePicture = 0x80, AnyPicture = 0x40 };
        glm::vec3 at{0.0f};
        uint16_t bone = 0;
        uint16_t texture = 0;
        uint8_t blend = 4;     ///< 1 alpha key, 2 alpha, 4 add
        Shape shape = Plane;
        uint32_t flags = 0;
        uint16_t rows = 1, columns = 1;
        float speed = 1.0f, speedVariation = 0.0f;
        float vertical = 0.1f, horizontal = 0.25f;  ///< spread
        float gravity = 0.0f;
        float lifetime = 1.0f;
        float perSecond = 20.0f;
        glm::vec2 area{0.1f};
        glm::vec3 colours[3] = {glm::vec3(255.0f), glm::vec3(255.0f), glm::vec3(255.0f)};
        float alphas[3] = {1.0f, 1.0f, 0.0f};
        float sizes[3] = {0.2f, 0.2f, 0.2f};
    };
    struct Ribbon {
        glm::vec3 at{0.0f};
        uint32_t bone = 0;
        uint16_t texture = 0;
        uint16_t surface = 0;
        glm::vec3 colour{1.0f};
        float above = 0.5f, below = 0.5f;
        float edgesPerSecond = 20.0f, lifetime = 1.0f;
    };
    struct Attachment {
        uint32_t id = 0;
        uint16_t bone = 0;
        glm::vec3 at{0.0f};
    };

    Mesh mesh;
    std::vector<Texture> textures;
    std::vector<Surface> surfaces;
    std::vector<Sequence> sequences{{0, 1000}};
    std::vector<uint32_t> clocks;   ///< milliseconds each takes to come round
    std::vector<Bone> bones{{}};
    std::vector<Fade> fades;
    std::vector<Track<float>> opacities;
    std::vector<Scroll> scrolls;
    std::vector<Particles> particles;
    std::vector<Ribbon> ribbons;
    std::vector<Attachment> attachments;
};
/// `name` ends in ".m2"; the mesh goes into the "00.skin" beside it.
void addModel(DataFolder& data, const std::string& name, const Model& model);

// ── Buildings ────────────────────────────────────────────────

struct Building {
    enum Blend : uint32_t { Opaque, AlphaKey, Alpha };
    enum MaterialFlag : uint32_t {
        Unlit = 0x01, Unfogged = 0x02, TwoSided = 0x04, NightGlow = 0x10, Window = 0x20
    };
    /// Indoors the light is the colour of the vertices.
    enum GroupFlag : uint32_t { Outdoor = 0x8, Indoor = 0x2000 };

    struct Material {
        std::string texture;
        Blend blend = Opaque;
        uint32_t flags = 0;
    };
    struct Liquid {
        uint32_t type = 0;
        glm::vec3 corner{0.0f};
        int tilesX = 1, tilesY = 1;  ///< of 4.17 yards
    };
    struct Group {
        std::string name;
        uint32_t flags = Outdoor;
        Mesh mesh;
        std::optional<Liquid> liquid;
    };
    struct Furniture {
        std::string model;
        glm::vec3 at{0.0f};
        float facingDeg = 0.0f;
        float scale = 1.0f;
        Rgba colour{255};
    };
    /// An opening between two groups, counter-clockwise seen from the first.
    struct Portal {
        int from = 0, to = 0;
        std::vector<glm::vec3> corners;
    };

    std::vector<Material> materials;
    std::vector<Group> groups;
    std::vector<Furniture> furniture;
    std::vector<Portal> portals;
};
/// `name` ends in ".wmo"; the groups go into the "_000.wmo" and so on beside it.
void addBuilding(DataFolder& data, const std::string& name, const Building& building);

// ── Land ─────────────────────────────────────────────────────

constexpr float kTileYards = 1600.0f / 3.0f;
constexpr float kChunkYards = kTileYards / 16.0f;

struct Placed {
    std::string name;
    glm::vec3 at{0.0f};
    float facingDeg = 0.0f;
    float scale = 1.0f;
};

struct Land {
    enum class Liquid { Water, Ocean, Magma, Slime };
    struct Layer {
        uint32_t texture = 0;          ///< of `textures`
        uint32_t clutter = 0xffffffff; ///< GroundEffectTexture row
        /// How much of it shows at a place, 0 to 1. The first layer is under
        /// the others and has none.
        std::function<float(float x, float y)> amount;
    };
    /// A sixteenth of a tile's side: 33 by 33 yards.
    struct Chunk {
        uint32_t area = 0;
        uint16_t holes = 0;            ///< a bit for each sixteenth of it
        uint64_t bare = 0;             ///< a bit for each 64th of it where no plants grow
        std::vector<Layer> layers;     ///< at most four
        bool packed = false;           ///< the amounts, by runs of the same
        std::optional<Liquid> liquid;
        float liquidHeight = 0.0f;
        /// Said in the way that came with the third version of the game.
        bool liquidInOneList = false;
    };

    std::vector<std::string> textures;
    std::function<float(float x, float y)> height;
    std::function<Chunk(float x, float y)> chunk;  ///< by its middle
    std::vector<Placed> models;
    std::vector<Placed> buildings;
};
/// All tiles from the first to the last, both named by their place in the grid;
/// tile (32, 32) begins at the origin and goes south and east.
void addLand(DataFolder& data, const std::string& map, const Land& land, int firstTile, int lastTile);
/// A map that is one building and has no land.
void addIndoorMap(DataFolder& data, const std::string& map, const Placed& building);

} // namespace wowee::test
