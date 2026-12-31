#pragma once

#include "pipeline/m2_loader.hpp"

#include <cstdint>

namespace wowee::rendering {

/// How a 3.3.5 batch puts its textures together.
struct M2TextureCombine {
    /// The second texture's operation, numbered as the model file does, or -1
    /// when only the first is drawn. The shader's cases are these.
    enum Op : int32_t { None = -1, Opaque = 0, Mod = 1, Add = 3, Mod2x = 4, Mod2xNA = 6, AddNA = 7 };
    int32_t op = None;
    /// An opaque material's own alpha is not the first texture's.
    bool firstOpaque = false;
    /// Reflection mapped: coordinates from the view and the normal rather than
    /// the vertex. What makes metal shine and the celestial steed a night sky.
    bool firstEnvironment = false;
    bool secondEnvironment = false;
};

/// Second-UV batches keep the first texture alone: the character vertex
/// carries one set of coordinates.
inline M2TextureCombine m2TextureCombine(const pipeline::M2Model& model,
                                         const pipeline::M2Batch& batch, uint16_t blendMode) {
    constexpr uint16_t kEnvironment = 0xFFFF;
    constexpr uint16_t kSecondUv = 1;
    constexpr uint32_t kHasCombinerTable = 0x08;
    const auto mapping = [&](size_t i) -> uint16_t {
        const size_t at = size_t(batch.textureUnit) + i;
        return at < model.textureCoordLookup.size() ? model.textureCoordLookup[at] : 0;
    };

    M2TextureCombine out;
    out.firstOpaque = blendMode == 0;
    if (!(model.globalFlags & kHasCombinerTable) || model.textureCombiners.empty()) {
        // The client looks at the mapping only for a blended material here.
        out.firstEnvironment = blendMode != 0 && mapping(0) == kEnvironment;
        return out;
    }
    out.firstEnvironment = mapping(0) == kEnvironment;

    const size_t second = size_t(batch.shader) + 1;
    if (batch.textureCount != 2 || second >= model.textureCombiners.size()) return out;
    if (mapping(0) == kSecondUv || mapping(1) == kSecondUv) return out;
    switch (model.textureCombiners[second]) {
        case 0: out.op = M2TextureCombine::Opaque; break;
        case 3: out.op = M2TextureCombine::Add; break;
        case 4: out.op = M2TextureCombine::Mod2x; break;
        case 6: out.op = M2TextureCombine::Mod2xNA; break;
        case 7: out.op = M2TextureCombine::AddNA; break;
        default: out.op = M2TextureCombine::Mod; break;
    }
    out.secondEnvironment = mapping(1) == kEnvironment;
    return out;
}

} // namespace wowee::rendering
