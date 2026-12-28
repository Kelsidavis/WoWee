#include <catch_amalgamated.hpp>

#include "rendering/gpu_select.hpp"

#include <string>
#include <vector>

using wowee::rendering::describeGpu;
using wowee::rendering::describeGpuOverride;
using wowee::rendering::describeGpus;
using wowee::rendering::GpuInfo;
using wowee::rendering::gpuIdString;
using wowee::rendering::GpuKind;
using wowee::rendering::gpuOverrideAdvice;
using wowee::rendering::GpuPick;
using wowee::rendering::GpuPickSource;
using wowee::rendering::gpuRank;
using wowee::rendering::matchesGpuOverride;
using wowee::rendering::pickGpu;

namespace {

// A typical laptop's two devices, in the loader's order.
const GpuInfo kIntel{"Intel(R) HD Graphics 630 (KBL GT2)", 0x8086, 0x591b};
const GpuInfo kNvidia{"NVIDIA GeForce RTX 3060 Ti", 0x10de, 0x2486};
const std::vector<GpuInfo> kBestFirst{kNvidia, kIntel};

const GpuInfo kLavapipe{"llvmpipe (LLVM 19.1.7, 256 bits)", 0x10005, 0x0};

}  // namespace

TEST_CASE("a device ID is written as four-digit lower-case hex", "[gpu]") {
    CHECK(gpuIdString(0x10de, 0x2486) == "10de:2486");
    CHECK(gpuIdString(0x8086, 0x591b) == "8086:591b");

    // Padded to four digits.
    CHECK(gpuIdString(0x1, 0x2) == "0001:0002");
    CHECK(gpuIdString(0x0, 0x0) == "0000:0000");

    // 32-bit device IDs are not cut.
    CHECK(gpuIdString(0x13b5, 0x43050a01) == "13b5:43050a01");
}

TEST_CASE("a device is described as name and ID", "[gpu]") {
    CHECK(describeGpu(kNvidia) == "NVIDIA GeForce RTX 3060 Ti (10de:2486)");

    // The ID is always in the last brackets.
    CHECK(describeGpu(kIntel) == "Intel(R) HD Graphics 630 (KBL GT2) (8086:591b)");
}

TEST_CASE("several devices are described in order on one line", "[gpu]") {
    CHECK(describeGpus({}).empty());
    CHECK(describeGpus({kNvidia}) == "NVIDIA GeForce RTX 3060 Ti (10de:2486)");
    CHECK(describeGpus({kIntel, kNvidia}) ==
          "Intel(R) HD Graphics 630 (KBL GT2) (8086:591b), NVIDIA GeForce RTX 3060 Ti (10de:2486)");
    CHECK(describeGpus({kNvidia, kIntel}) ==
          "NVIDIA GeForce RTX 3060 Ti (10de:2486), Intel(R) HD Graphics 630 (KBL GT2) (8086:591b)");
}

TEST_CASE("the ID the log prints is one WOWEE_GPU accepts", "[gpu]") {
    for (const GpuInfo& gpu : {kIntel, kNvidia, GpuInfo{"Tiny", 0x1, 0x2},
                               GpuInfo{"Wide", 0x13b5, 0x43050a01}}) {
        const std::string id = gpuIdString(gpu.vendorId, gpu.deviceId);
        CHECK(matchesGpuOverride(gpu, id));
        CHECK(matchesGpuOverride(gpu, id + "!"));
    }
    CHECK_FALSE(matchesGpuOverride(kIntel, gpuIdString(kNvidia.vendorId, kNvidia.deviceId)));
    CHECK_FALSE(matchesGpuOverride(kNvidia, gpuIdString(kIntel.vendorId, kIntel.deviceId)));
}

TEST_CASE("WOWEE_GPU as vendor:device matches that device and no other", "[gpu]") {
    CHECK(matchesGpuOverride(kNvidia, "10de:2486"));
    CHECK_FALSE(matchesGpuOverride(kIntel, "10de:2486"));
    CHECK(matchesGpuOverride(kIntel, "8086:591b"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "8086:591b"));

    // Both halves have to agree.
    CHECK_FALSE(matchesGpuOverride(kNvidia, "10de:591b"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "10de:2487"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "8086:2486"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "10df:2486"));
}

TEST_CASE("an ID may be written with 0x, in any case, padded or not", "[gpu]") {
    CHECK(matchesGpuOverride(kNvidia, "10DE:2486"));
    CHECK(matchesGpuOverride(kIntel, "8086:591B"));
    CHECK(matchesGpuOverride(kNvidia, "0x10de:0x2486"));
    CHECK(matchesGpuOverride(kNvidia, "0X10DE:0X2486"));
    CHECK(matchesGpuOverride(kNvidia, "0x10de:2486"));
    CHECK(matchesGpuOverride(kNvidia, "10de:0x2486"));

    const GpuInfo tiny{"Tiny", 0x1, 0x2};
    CHECK(matchesGpuOverride(tiny, "1:2"));
    CHECK(matchesGpuOverride(tiny, "0001:0002"));
    CHECK(matchesGpuOverride(tiny, "0x1:0x2"));
    CHECK(matchesGpuOverride(tiny, "00000001:00000002"));  // eight digits is the most
    CHECK_FALSE(matchesGpuOverride(tiny, "1:3"));
}

TEST_CASE("a malformed ID matches nothing", "[gpu]") {
    // Each has a colon, so can only be meant as an ID.
    for (const char* bad : {
             "10de:", ":2486", ":", "::", "10de::2486", "10de:2486:1",  // not two halves
             "10de:zz", "zz:2486", "10dg:2486", "10de:2486x", "10de:24 86",  // not hex
             "0x:2486", "10de:0x", "0x0x10:2486",  // 0x alone, or twice
             "-10de:2486", "+10de:2486", "10de:-2486", "10de:+2486",  // signs, which strtoul takes
             "10de:000000002486", "000010de0:2486",  // more than eight digits
             "nvidia:geforce",  // a name with a colon in it
         }) {
        INFO("WOWEE_GPU=" << bad);
        CHECK_FALSE(matchesGpuOverride(kNvidia, bad));
        CHECK_FALSE(matchesGpuOverride(kIntel, bad));
    }

    // A half that is no number is not 0 either.
    CHECK(matchesGpuOverride(kLavapipe, "10005:0"));
    for (const char* bad : {"10005:", "10005:0x", "10005:zz"}) {
        INFO("WOWEE_GPU=" << bad);
        CHECK_FALSE(matchesGpuOverride(kLavapipe, bad));
    }
}

TEST_CASE("an ID that overflows 32 bits cannot wrap round to a real one", "[gpu]") {
    // The low 32 bits of 0x1000010de are 0x10de.
    CHECK_FALSE(matchesGpuOverride(kNvidia, "1000010de:2486"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "10de:100002486"));
}

TEST_CASE("WOWEE_GPU takes IDs only: a name, or part of one, matches nothing", "[gpu]") {
    for (const char* name : {
             "nvidia", "NVIDIA", "geforce", "rtx 3060", "NVIDIA GeForce RTX 3060 Ti",
             "intel", "hd graphics", "630", "(kbl gt2)", "Intel(R) HD Graphics 630 (KBL GT2)",
             "n", "amd",
         }) {
        INFO("WOWEE_GPU=" << name);
        CHECK_FALSE(matchesGpuOverride(kNvidia, name));
        CHECK_FALSE(matchesGpuOverride(kIntel, name));
    }
}

TEST_CASE("a bare number is not an ID: there is no vendor-only or device-only form", "[gpu]") {
    const GpuInfo gtx{"NVIDIA GeForce GTX 1050", 0x10de, 0x1c81};
    for (const char* number : {"1050", "10de", "0x10de", "1c81", "2486"}) {
        INFO("WOWEE_GPU=" << number);
        CHECK_FALSE(matchesGpuOverride(gtx, number));
        CHECK_FALSE(matchesGpuOverride(kNvidia, number));
    }
}

TEST_CASE("blanks around WOWEE_GPU and one trailing ! are ignored", "[gpu]") {
    CHECK(matchesGpuOverride(kNvidia, " 10de:2486 "));
    CHECK(matchesGpuOverride(kNvidia, "\t10de:2486\n"));

    // As in MESA_VK_DEVICE_SELECT.
    CHECK(matchesGpuOverride(kNvidia, "10de:2486!"));
    CHECK(matchesGpuOverride(kNvidia, " 10de:2486 ! "));
    CHECK(matchesGpuOverride(kNvidia, "10de:2486 !"));

    // Only one, and only at the end.
    CHECK_FALSE(matchesGpuOverride(kNvidia, "10de:2486!!"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "!10de:2486"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "10de:24!86"));
}

TEST_CASE("one pair of double quotes around WOWEE_GPU is ignored", "[gpu]") {
    // cmd.exe's `set WOWEE_GPU="..."` keeps them.
    CHECK(matchesGpuOverride(kNvidia, "\"10de:2486\""));
    CHECK(matchesGpuOverride(kNvidia, " \" 10de:2486! \" "));
    CHECK(matchesGpuOverride(kNvidia, "\"" + describeGpu(kNvidia) + "\""));
    CHECK(pickGpu({kNvidia, kIntel}, "\"off\"").source == GpuPickSource::Default);

    for (const char* bad : {"\"", "\"\"", "\"10de:2486", "10de:2486\"", "\"\"10de:2486\"\"",
                            "'10de:2486'"}) {
        INFO("WOWEE_GPU=" << bad);
        CHECK_FALSE(matchesGpuOverride(kNvidia, bad));
    }
}

TEST_CASE("an empty or blank WOWEE_GPU matches nothing", "[gpu]") {
    for (const char* blank : {"", " ", "   ", "\t", "\n", "!", " ! ", "!!"}) {
        INFO("WOWEE_GPU=[" << blank << "]");
        CHECK_FALSE(matchesGpuOverride(kNvidia, blank));
        CHECK_FALSE(matchesGpuOverride(kIntel, blank));
    }
}

TEST_CASE("a device with an empty name can still be found by ID", "[gpu]") {
    const GpuInfo nameless{"", 0x10de, 0x2486};
    CHECK(matchesGpuOverride(nameless, "10de:2486"));
    CHECK(matchesGpuOverride(nameless, describeGpu(nameless)));
    CHECK(describeGpu(nameless) == " (10de:2486)");
}

TEST_CASE("a device pasted whole from the log is found by its ID", "[gpu]") {
    // As the Available and Selected lines print them.
    CHECK(matchesGpuOverride(kNvidia, describeGpu(kNvidia)));
    CHECK(matchesGpuOverride(kIntel, describeGpu(kIntel)));  // brackets in the name too
    CHECK_FALSE(matchesGpuOverride(kNvidia, describeGpu(kIntel)));
    CHECK_FALSE(matchesGpuOverride(kIntel, describeGpu(kNvidia)));
    CHECK(matchesGpuOverride(kNvidia, "(10de:2486)"));
    CHECK(matchesGpuOverride(kNvidia, " NVIDIA GeForce RTX 3060 Ti ( 10de:2486 ) ! "));

    // The name is not read.
    CHECK(matchesGpuOverride(kNvidia, "NVIDIA GeForce RTX 3060 Ti/PCIe (10de:2486)"));

    // Not two entries together, nor brackets that hold no whole ID or do not
    // end the value.
    CHECK_FALSE(matchesGpuOverride(kNvidia, describeGpus({kIntel, kNvidia})));
    CHECK_FALSE(matchesGpuOverride(kIntel, describeGpus({kIntel, kNvidia})));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "NVIDIA GeForce RTX 3060 Ti (10de:zz)"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "NVIDIA GeForce RTX 3060 Ti (10de:)"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "NVIDIA GeForce RTX 3060 Ti (10de:2486"));
    CHECK_FALSE(matchesGpuOverride(kNvidia, "NVIDIA GeForce RTX 3060 Ti (10de:2486) x"));

    const GpuPick pick = pickGpu({kNvidia, kIntel}, describeGpu(kIntel).c_str());
    CHECK(pick.index == 1u);
    CHECK(pick.source == GpuPickSource::Override);
}

TEST_CASE("WOWEE_GPU set to off leaves the choice to the client, without a warning", "[gpu]") {
    for (const char* off : {"0", " 0 ", "0!", "off", "OFF", "false", "False", "no", "NO"}) {
        INFO("WOWEE_GPU=" << off);
        CHECK_FALSE(matchesGpuOverride(kNvidia, off));
        CHECK_FALSE(matchesGpuOverride(kIntel, off));
        const GpuPick pick = pickGpu(kBestFirst, off);
        CHECK(pick.index == 0u);
        CHECK(pick.source == GpuPickSource::Default);
    }
}

TEST_CASE("devices rank by GPU or CPU, then Vulkan version, then discrete or not", "[gpu]") {
    // Best first.
    const std::vector<int> ranks{
        gpuRank(GpuKind::Discrete, true),
        // At 1.3 it has synchronization2 and dynamic rendering; the discrete GPU
        // below does not.
        gpuRank(GpuKind::OtherGpu, true),
        gpuRank(GpuKind::Discrete, false),
        gpuRank(GpuKind::OtherGpu, false),
        // Even at 1.3, lavapipe draws in software.
        gpuRank(GpuKind::Cpu, true),
        gpuRank(GpuKind::Cpu, false),
    };
    for (size_t i = 1; i < ranks.size(); ++i) {
        INFO("place " << i);
        CHECK(ranks[i - 1] > ranks[i]);
    }
}

TEST_CASE("without WOWEE_GPU the first device is used", "[gpu]") {
    for (const char* unset : {static_cast<const char*>(nullptr), "", " ", "\t ", "  \n"}) {
        const GpuPick pick = pickGpu(kBestFirst, unset);
        CHECK(pick.index == 0u);
        CHECK(pick.source == GpuPickSource::Default);
    }
}

TEST_CASE("WOWEE_GPU takes the device whose ID it is, wherever it is in the list", "[gpu]") {
    GpuPick pick = pickGpu(kBestFirst, "10de:2486");
    CHECK(pick.index == 0u);
    CHECK(pick.source == GpuPickSource::Override);

    // The best-ranked device is not special.
    pick = pickGpu(kBestFirst, "8086:591b");
    CHECK(pick.index == 1u);
    CHECK(pick.source == GpuPickSource::Override);

    pick = pickGpu({kIntel, kNvidia}, "10de:2486");
    CHECK(pick.index == 1u);
    CHECK(pick.source == GpuPickSource::Override);
}

TEST_CASE("a value that matches nothing is reported and the first device is used", "[gpu]") {
    // Names too, as WOWEE_GPU takes IDs only.
    for (const char* nothing : {"nvidia", "intel", "amd", "1050", "10de", "dead:beef", "10de:2487",
                                "10de:", "garbage:", "!"}) {
        INFO("WOWEE_GPU=" << nothing);
        const GpuPick pick = pickGpu(kBestFirst, nothing);
        CHECK(pick.index == 0u);
        CHECK(pick.source == GpuPickSource::OverrideNoMatch);
    }
}

TEST_CASE("of devices that share an ID, WOWEE_GPU takes the best-ranked", "[gpu]") {
    // Another card of the same vendor has its own ID.
    const GpuInfo second{"NVIDIA GeForce GTX 1650", 0x10de, 0x1f91};
    GpuPick pick = pickGpu({kIntel, kNvidia, second}, "10de:1f91");
    CHECK(pick.index == 2u);
    CHECK(pick.source == GpuPickSource::Override);

    // Two of the same card do not.
    pick = pickGpu({kIntel, kNvidia, kNvidia}, "10de:2486");
    CHECK(pick.index == 1u);
    CHECK(pick.source == GpuPickSource::Override);

    // Nor does one card with two drivers, even if the second entry is pasted whole.
    const GpuInfo radv{"AMD Radeon RX 6800 XT (RADV NAVI21)", 0x1002, 0x73bf};
    const GpuInfo amdvlk{"AMD Radeon RX 6800 XT", 0x1002, 0x73bf};
    pick = pickGpu({radv, amdvlk}, describeGpu(amdvlk).c_str());
    CHECK(pick.index == 0u);
    CHECK(pick.source == GpuPickSource::Override);
}

TEST_CASE("one device, and none", "[gpu]") {
    GpuPick pick = pickGpu({kIntel}, nullptr);
    CHECK(pick.index == 0u);
    CHECK(pick.source == GpuPickSource::Default);

    pick = pickGpu({kIntel}, "8086:591b");
    CHECK(pick.index == 0u);
    CHECK(pick.source == GpuPickSource::Override);

    pick = pickGpu({kIntel}, "10de:2486");
    CHECK(pick.index == 0u);
    CHECK(pick.source == GpuPickSource::OverrideNoMatch);

    // No device at all.
    pick = pickGpu({}, nullptr);
    CHECK(pick.index == 0u);
    CHECK(pick.source == GpuPickSource::Default);

    pick = pickGpu({}, "10de:2486");
    CHECK(pick.index == 0u);
    CHECK(pick.source == GpuPickSource::OverrideNoMatch);
}

TEST_CASE("whenever the log speaks of WOWEE_GPU, it says it takes a vendor:device ID", "[gpu]") {
    CHECK(describeGpuOverride(kBestFirst, pickGpu(kBestFirst, "8086:591b"), "8086:591b") ==
          "Vulkan device selected by its vendor:device ID in WOWEE_GPU: "
          "Intel(R) HD Graphics 630 (KBL GT2) (8086:591b)");

    // Someone who tries a name is told what WOWEE_GPU takes, and the IDs.
    CHECK(describeGpuOverride(kBestFirst, pickGpu(kBestFirst, "nvidia"), "nvidia") ==
          "WOWEE_GPU=nvidia is not the vendor:device ID of any available Vulkan device, so the "
          "client chooses as usual. Available devices, each with its ID: "
          "NVIDIA GeForce RTX 3060 Ti (10de:2486), Intel(R) HD Graphics 630 (KBL GT2) (8086:591b)");

    // Unset, blank or off: nothing to say.
    for (const char* quiet : {static_cast<const char*>(nullptr), "", " ", "0", "off"}) {
        INFO("WOWEE_GPU=" << (quiet != nullptr ? quiet : "(unset)"));
        CHECK(describeGpuOverride(kBestFirst, pickGpu(kBestFirst, quiet), quiet).empty());
    }
}

TEST_CASE("when start-up fails on a device, the advice gives the WOWEE_GPU to try another", "[gpu]") {
    CHECK(gpuOverrideAdvice(kBestFirst, pickGpu(kBestFirst, nullptr), nullptr) ==
          "To try another device, start with WOWEE_GPU set to its vendor:device ID: "
          "Intel(R) HD Graphics 630 (KBL GT2) (8086:591b); for example WOWEE_GPU=8086:591b");

    // A value that matched nothing chose nothing, so it is not mentioned.
    CHECK(gpuOverrideAdvice(kBestFirst, pickGpu(kBestFirst, "amd"), "amd") ==
          gpuOverrideAdvice(kBestFirst, pickGpu(kBestFirst, nullptr), nullptr));
}

TEST_CASE("when WOWEE_GPU chose the device that failed, the advice says so", "[gpu]") {
    CHECK(gpuOverrideAdvice(kBestFirst, pickGpu(kBestFirst, "8086:591b"), "8086:591b") ==
          "It was chosen by WOWEE_GPU=8086:591b. To try another device, start with WOWEE_GPU "
          "set to its vendor:device ID: NVIDIA GeForce RTX 3060 Ti (10de:2486); for example "
          "WOWEE_GPU=10de:2486");
}

TEST_CASE("the advice lists every other device, best first", "[gpu]") {
    const std::vector<GpuInfo> devices{kNvidia, kIntel, kLavapipe};
    CHECK(gpuOverrideAdvice(devices, pickGpu(devices, nullptr), nullptr) ==
          "To try another device, start with WOWEE_GPU set to its vendor:device ID: "
          "Intel(R) HD Graphics 630 (KBL GT2) (8086:591b), "
          "llvmpipe (LLVM 19.1.7, 256 bits) (10005:0000); for example WOWEE_GPU=8086:591b");

    // Each entry there can be pasted back whole.
    CHECK(pickGpu(devices, "llvmpipe (LLVM 19.1.7, 256 bits) (10005:0000)").index == 2u);
}

TEST_CASE("the advice never gives the ID of the device that failed", "[gpu]") {
    // WOWEE_GPU would choose the failed one again.
    const std::vector<GpuInfo> devices{kNvidia, kNvidia, kIntel};
    CHECK(gpuOverrideAdvice(devices, pickGpu(devices, nullptr), nullptr) ==
          "To try another device, start with WOWEE_GPU set to its vendor:device ID: "
          "Intel(R) HD Graphics 630 (KBL GT2) (8086:591b); for example WOWEE_GPU=8086:591b");
}

TEST_CASE("with no other ID, the advice says WOWEE_GPU has no other to choose", "[gpu]") {
    const std::string noOther =
        "No Vulkan device with another vendor:device ID can draw and present to this window, "
        "so WOWEE_GPU has no other to choose";
    CHECK(gpuOverrideAdvice({kNvidia}, pickGpu({kNvidia}, nullptr), nullptr) == noOther);
    CHECK(gpuOverrideAdvice({kNvidia, kNvidia}, pickGpu({kNvidia, kNvidia}, nullptr), nullptr) ==
          noOther);
    CHECK(gpuOverrideAdvice({kNvidia}, pickGpu({kNvidia}, "10de:2486"), "10de:2486") ==
          "It was chosen by WOWEE_GPU=10de:2486. " + noOther);
}
