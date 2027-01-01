// corpse_marker_layer.hpp - Death corpse marker on the world map.
#pragma once
#include "rendering/world_map/overlay_renderer.hpp"
#include "rendering/imgui_texture.hpp"
#include <glm/glm.hpp>
#include <vulkan/vulkan.h>
#include <memory>

namespace wowee {
namespace rendering {
class VkContext;
}
namespace pipeline { class AssetManager; }
namespace rendering {
namespace world_map {

class CorpseMarkerLayer : public IOverlayLayer {
public:
    ~CorpseMarkerLayer() override;
    void initialize(VkContext* ctx, pipeline::AssetManager* am);
    void clearTexture();
    void setCorpse(bool hasCorpse, uint32_t mapId, glm::vec3 renderPos) {
        hasCorpse_ = hasCorpse;
        corpseMapId_ = mapId;
        corpseRenderPos_ = renderPos;
    }
    /// Where a release would put the player - the nearest spirit healer, as
    /// the server names it in SMSG_DEATH_RELEASE_LOC. Drawn beside the corpse
    /// because the two together are the whole of a corpse run: where the body
    /// is, and where the alternative is.
    void setGraveyard(bool hasGraveyard, uint32_t mapId, glm::vec3 renderPos) {
        hasGraveyard_ = hasGraveyard;
        graveyardMapId_ = mapId;
        graveyardRenderPos_ = renderPos;
    }
    void render(const LayerContext& ctx) override;
private:
    void ensureTexture();

    VkContext* vkCtx_ = nullptr;
    pipeline::AssetManager* assetManager_ = nullptr;
    ImGuiTexture marker_;
    bool loadAttempted_ = false;
    bool hasCorpse_ = false;
    uint32_t corpseMapId_ = 0;
    glm::vec3 corpseRenderPos_ = {};
    bool hasGraveyard_ = false;
    uint32_t graveyardMapId_ = 0;
    glm::vec3 graveyardRenderPos_ = {};
};

} // namespace world_map
} // namespace rendering
} // namespace wowee
