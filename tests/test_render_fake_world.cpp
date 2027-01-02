// The fake world of the picture tests, read with the client's own loaders,
// and the comparison of two pictures. The pictures themselves need a software
// Vulkan driver (tests/render); this needs nothing and runs everywhere.

#include "catch_amalgamated.hpp"

#include <algorithm>
#include <bit>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <string>
#include <vector>

#include "pipeline/adt_loader.hpp"
#include "pipeline/blp_loader.hpp"
#include "pipeline/dbc_loader.hpp"
#include "pipeline/dds_loader.hpp"
#include "pipeline/m2_loader.hpp"
#include "pipeline/wdt_loader.hpp"
#include "pipeline/wmo_group_path.hpp"
#include "pipeline/wmo_loader.hpp"
#include "render/fake_world.hpp"
#include "render/picture.hpp"
#include "render/world_files.hpp"
#include "stb_image.h"  // its code is in picture.cpp

namespace fs = std::filesystem;
using namespace wowee::pipeline;
using namespace wowee::test;

namespace {

/// The fake world in a folder of its own, for as long as a test looks at it.
class FakeWorld {
public:
    FakeWorld() : root_(fs::temp_directory_path() / ("wowee-fake-" + std::to_string(Catch::rngSeed()))) {
        writeFakeWorld(root_);
    }
    ~FakeWorld() {
        std::error_code ignored;
        fs::remove_all(root_, ignored);
    }
    FakeWorld(const FakeWorld&) = delete;
    FakeWorld& operator=(const FakeWorld&) = delete;

    /// Everything with this ending, relative to the data folder.
    [[nodiscard]] std::vector<std::string> files(const std::string& ending) const {
        std::vector<std::string> found;
        for (const auto& entry : fs::recursive_directory_iterator(data())) {
            const std::string name = fs::relative(entry.path(), data()).generic_string();
            if (name.ends_with(ending)) found.push_back(name);
        }
        return found;
    }

    [[nodiscard]] std::vector<uint8_t> read(const std::string& name) const {
        std::ifstream file(data() / path(name), std::ios::binary);
        return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    }

    /// By the name another file calls it.
    [[nodiscard]] bool has(const std::string& name) const {
        return fs::is_regular_file(data() / path(name));
    }

private:
    [[nodiscard]] fs::path data() const { return root_ / "expansions/wotlk"; }

    static std::string path(std::string name) {
        std::ranges::replace(name, '\\', '/');
        std::ranges::transform(name, name.begin(), [](unsigned char c) { return std::tolower(c); });
        return name;
    }

    fs::path root_;
};

Picture plain(int width, int height, Colour colour) {
    std::vector<uint8_t> rgb;
    for (int i = 0; i < width * height; ++i) rgb.insert(rgb.end(), colour.begin(), colour.end());
    return {width, height, std::move(rgb)};
}

} // namespace

TEST_CASE("The client's loaders read every file of the fake world", "[render][fake]") {
    const FakeWorld world;

    const auto textures = world.files(".blp");
    CHECK_FALSE(textures.empty());
    for (const std::string& name : textures) {
        INFO(name);
        const BLPImage image = BLPLoader::load(world.read(name));
        CHECK(image.isValid());
        // What the graphics card can make smaller copies of down to one pixel.
        CHECK(std::has_single_bit(unsigned(image.width)));
        CHECK(std::has_single_bit(unsigned(image.height)));
    }

    const auto upgraded = world.files(".dds"), pngs = world.files(".png");
    CHECK_FALSE(upgraded.empty());
    for (const std::string& name : upgraded) {
        INFO(name);
        const BLPImage image = DdsLoader::load(world.read(name));
        CHECK(image.isValid());
        CHECK(image.mipLevels == std::bit_width(unsigned(std::max(image.width, image.height))));
    }
    CHECK_FALSE(pngs.empty());
    for (const std::string& name : pngs) {
        INFO(name);
        const auto bytes = world.read(name);
        int width = 0, height = 0, channels = 0;
        CHECK(stbi_info_from_memory(bytes.data(), int(bytes.size()), &width, &height, &channels));
        CHECK(channels == 4);
    }

    const auto tables = world.files(".dbc");
    CHECK_FALSE(tables.empty());
    for (const std::string& name : tables) {
        INFO(name);
        DBCFile table;
        CHECK(table.load(world.read(name)));
        CHECK(table.getRecordCount() > 0);
    }

    const auto models = world.files(".m2");
    CHECK_FALSE(models.empty());
    for (const std::string& name : models) {
        INFO(name);
        M2Model model = M2Loader::load(world.read(name));
        CHECK(M2Loader::loadSkin(world.read(skinPathForM2(name)), model));
        CHECK((model.isValid() || !model.particleEmitters.empty()));
        for (const M2Texture& texture : model.textures) {
            INFO(texture.filename);
            CHECK((texture.type != 0 || world.has(texture.filename)));
        }
    }

    auto buildings = world.files(".wmo");
    // The rooms, "house_000.wmo", are read with their building.
    std::erase_if(buildings, [](const std::string& name) { return name[name.size() - 8] == '_'; });
    CHECK_FALSE(buildings.empty());
    for (const std::string& name : buildings) {
        INFO(name);
        WMOModel building = WMOLoader::load(world.read(name));
        CHECK(building.nGroups > 0);
        for (uint32_t i = 0; i < building.nGroups; ++i) {
            CHECK(WMOLoader::loadGroup(world.read(wmoGroupCandidates(name, i).front()), building, i));
        }
        for (const WMOGroup& group : building.groups) CHECK_FALSE(group.vertices.empty());
        for (const std::string& texture : building.textures) {
            INFO(texture);
            CHECK(world.has(texture));
        }
        for (const auto& [offset, model] : building.doodadNames) {
            INFO(model);
            CHECK(world.has(modelPathToM2(model)));
        }
    }
}

TEST_CASE("The fake world's land has one of everything", "[render][fake]") {
    const FakeWorld world;
    std::set<int> liquids;
    size_t mostLayers = 0;
    bool hole = false, bare = false, packed = false, unpacked = false;

    const auto tiles = world.files(".adt");
    CHECK(tiles.size() == 9);
    for (const std::string& name : tiles) {
        INFO(name);
        const ADTTerrain land = ADTLoader::load(world.read(name));
        REQUIRE(land.isLoaded());
        for (const std::string& texture : land.textures) CHECK(world.has(texture));
        for (const std::string& model : land.doodadNames) CHECK(world.has(modelPathToM2(model)));
        for (const std::string& building : land.wmoNames) CHECK(world.has(building));
        CHECK(std::ranges::all_of(land.chunks, &MapChunk::hasHeightMap));
        for (const MapChunk& chunk : land.chunks) {
            mostLayers = std::max(mostLayers, chunk.layers.size());
            hole |= chunk.holes != 0;
            bare |= chunk.noEffectDoodad != 0;
            for (const TextureLayer& layer : chunk.layers) {
                packed |= layer.useAlpha() && layer.compressedAlpha();
                unpacked |= layer.useAlpha() && !layer.compressedAlpha();
            }
        }
        for (const auto& water : land.waterData) {
            for (const auto& layer : water.layers) liquids.insert(layer.liquidType);
        }
    }
    CHECK(mostLayers == 4);
    CHECK(hole);
    CHECK(bare);
    CHECK(packed);
    CHECK(unpacked);
    CHECK(liquids.size() >= 4);

    const auto maps = world.files(".wdt");
    REQUIRE(maps.size() == 2);
    const bool first = parseWDT(world.read(maps[0])).isWMOOnly();
    CHECK(parseWDT(world.read(maps[1])).isWMOOnly() != first);
}

TEST_CASE("A texture has the colours it was painted with", "[render][fake]") {
    const Image image = paint(16, 16, [](int x, int y) {
        return Rgba(x < 8 ? 240 : 16, y < 8 ? 200 : 48, 64, 255);
    });
    for (const auto format : {TextureFormat::Palette, TextureFormat::Dxt1, TextureFormat::Dxt5}) {
        const BLPImage read = BLPLoader::load(textureFile(image, format).bytes());
        REQUIRE(read.isValid());
        REQUIRE(read.data.size() >= image.pixels.size() * 4);
        int most = 0;
        for (size_t i = 0; i < image.pixels.size(); ++i) {
            for (int c = 0; c < 4; ++c) {
                most = std::max(most, std::abs(int(read.data[i * 4 + c]) - int(image.pixels[i][c])));
            }
        }
        // Five or six bits a colour in the packed ones.
        CHECK(most <= 8);
    }
}

TEST_CASE("Two pictures are compared by the average colour of their cells", "[render]") {
    const Cells grey = plain(960, 540, {100, 110, 120}).cells();
    CHECK(grey.colours.front() == Colour{100, 110, 120});
    CHECK(grey.colours.back() == Colour{100, 110, 120});
    CHECK(grey.differenceFrom(grey).empty());

    const auto stored = Cells::fromText(grey.toText());
    REQUIRE(stored);
    CHECK(stored->colours == grey.colours);

    CHECK(plain(960, 540, {105, 110, 115}).cells().differenceFrom(grey).empty());
    Cells off = grey;
    off.colours[Cells::kColumns * 2 + 4] = {100, 116, 120};
    CHECK(off.differenceFrom(grey) ==
          "1 of 576 cells are off, the most at column 5, row 3: colour 647478, expected 646e78");
}

TEST_CASE("Numbers that are not a picture's are refused", "[render]") {
    const auto rows = plain(64, 36, {1, 2, 3}).cells().toText();
    CHECK(Cells::fromText(rows));
    CHECK_FALSE(Cells::fromText({}));
    auto shorter = rows;
    shorter[3].pop_back();
    CHECK_FALSE(Cells::fromText(shorter));
    auto wrong = rows;
    wrong[0][0] = 'x';
    CHECK_FALSE(Cells::fromText(wrong));
}

TEST_CASE("Only pixels that clearly changed are counted", "[render]") {
    const Picture before = plain(4, 2, {50, 50, 50});
    CHECK(before.changedPixels(plain(4, 2, {66, 50, 34})) == 0);
    CHECK(before.changedPixels(plain(4, 2, {50, 67, 50})) == 8);
    CHECK_THROWS(before.changedPixels(plain(2, 4, {50, 50, 50})));
}
