#pragma once

#include <vulkan/vulkan.h>
#include <vector>
#include <string>

#include "rendering/vertex_layout.hpp"

namespace wowee {
namespace rendering {

// Builder pattern for VkGraphicsPipeline creation.
// Usage:
//   auto pipeline = PipelineBuilder()
//       .setShaders(vertStage, fragStage)
//       .setVertexInput(bindings, attributes)
//       .setTopology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)
//       .setRasterization(VK_POLYGON_MODE_FILL, VK_CULL_MODE_BACK_BIT)
//       .setDepthTest(true, true, VK_COMPARE_OP_LESS)
//       .setColorBlendAttachment(PipelineBuilder::blendAlpha())
//       .setLayout(pipelineLayout)
//       .setRenderPass(renderPass)
//       .build(device);

class PipelineBuilder {
public:
    PipelineBuilder();

    // Shader stages
    PipelineBuilder& setShaders(VkPipelineShaderStageCreateInfo vert,
        VkPipelineShaderStageCreateInfo frag);
    /// No fragment stage, for a depth-only pass: depth is still tested and
    /// written, and with nothing to run per fragment the hardware does it at
    /// full rate.
    PipelineBuilder& setVertexShaderOnly(VkPipelineShaderStageCreateInfo vert);

    // Vertex input
    PipelineBuilder& setVertexInput(
        const std::vector<VkVertexInputBindingDescription>& bindings,
        const std::vector<VkVertexInputAttributeDescription>& attributes);


    // Input assembly
    PipelineBuilder& setTopology(VkPrimitiveTopology topology,
        VkBool32 primitiveRestart = VK_FALSE);

    // Rasterization
    PipelineBuilder& setRasterization(VkPolygonMode polygonMode,
        VkCullModeFlags cullMode,
        VkFrontFace frontFace = VK_FRONT_FACE_CLOCKWISE);

    // Depth test/write
    PipelineBuilder& setDepthTest(bool enable, bool writeEnable,
        VkCompareOp compareOp = VK_COMPARE_OP_LESS);

    // No depth test (default)
    PipelineBuilder& setNoDepthTest();

    // Depth bias (for shadow maps)
    PipelineBuilder& setDepthBias(float constantFactor, float slopeFactor);

    // Color blend attachment
    PipelineBuilder& setColorBlendAttachment(
        VkPipelineColorBlendAttachmentState blendState);

    // No color attachment (depth-only pass)
    PipelineBuilder& setNoColorAttachment();

    // Multisampling
    PipelineBuilder& setMultisample(VkSampleCountFlagBits samples);
    PipelineBuilder& setAlphaToCoverage(bool enable);

    // Pipeline layout
    PipelineBuilder& setLayout(VkPipelineLayout layout);

    // Render pass
    PipelineBuilder& setRenderPass(VkRenderPass renderPass, uint32_t subpass = 0);

    /// The attachment formats a pass records with, for a pipeline that will be
    /// bound inside vkCmdBeginRendering rather than a VkRenderPass.
    ///
    /// The two are exclusive and Vulkan says so: a pipeline carries either a
    /// compatible render pass or a VkPipelineRenderingCreateInfo, and binding
    /// one built for a render pass inside a dynamic rendering scope is invalid
    /// however alike the attachments are. Calling this clears the render pass
    /// and calling setRenderPass clears these, so the last one named wins
    /// rather than both being sent and the driver choosing.
    ///
    /// A depth-only pass passes an empty colour list; VK_FORMAT_UNDEFINED is
    /// how "no depth" is spelled, which is also the default.
    PipelineBuilder& setRenderingFormats(const std::vector<VkFormat>& colorFormats,
                                         VkFormat depthFormat = VK_FORMAT_UNDEFINED,
                                         VkFormat stencilFormat = VK_FORMAT_UNDEFINED);

    // Dynamic state
    PipelineBuilder& setDynamicStates(const std::vector<VkDynamicState>& states);

    // Pipeline derivatives - hint driver to share compiled state between similar pipelines
    PipelineBuilder& setFlags(VkPipelineCreateFlags flags);
    PipelineBuilder& setBasePipeline(VkPipeline basePipeline);

    // Build the pipeline (pass a VkPipelineCache for faster creation)
    VkPipeline build(VkDevice device, VkPipelineCache cache = VK_NULL_HANDLE) const;

    // Common blend states
    static VkPipelineColorBlendAttachmentState blendDisabled();
    static VkPipelineColorBlendAttachmentState blendAlpha();
    static VkPipelineColorBlendAttachmentState blendAdditive();

private:
    std::vector<VkPipelineShaderStageCreateInfo> shaderStages_;
    std::vector<VkVertexInputBindingDescription> vertexBindings_;
    std::vector<VkVertexInputAttributeDescription> vertexAttributes_;
    VkPrimitiveTopology topology_ = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkBool32 primitiveRestart_ = VK_FALSE;
    VkPolygonMode polygonMode_ = VK_POLYGON_MODE_FILL;
    VkCullModeFlags cullMode_ = VK_CULL_MODE_NONE;
    VkFrontFace frontFace_ = VK_FRONT_FACE_CLOCKWISE;
    bool depthTestEnable_ = false;
    bool depthWriteEnable_ = false;
    VkCompareOp depthCompareOp_ = VK_COMPARE_OP_LESS;
    bool depthBiasEnable_ = false;
    float depthBiasConstant_ = 0.0f;
    float depthBiasSlope_ = 0.0f;
    VkSampleCountFlagBits msaaSamples_ = VK_SAMPLE_COUNT_1_BIT;
    bool alphaToCoverage_ = false;
    std::vector<VkPipelineColorBlendAttachmentState> colorBlendAttachments_;
    VkPipelineLayout pipelineLayout_ = VK_NULL_HANDLE;
    VkRenderPass renderPass_ = VK_NULL_HANDLE;
    uint32_t subpass_ = 0;
    /// Set only for a pipeline meant for dynamic rendering; mutually
    /// exclusive with renderPass_ above. Empty colour list with an undefined
    /// depth format means neither was asked for, which is a render pass
    /// pipeline.
    bool useDynamicRendering_ = false;
    std::vector<VkFormat> colorFormats_;
    VkFormat depthFormat_ = VK_FORMAT_UNDEFINED;
    VkFormat stencilFormat_ = VK_FORMAT_UNDEFINED;
    std::vector<VkDynamicState> dynamicStates_;
    VkPipelineCreateFlags flags_ = 0;
    VkPipeline basePipelineHandle_ = VK_NULL_HANDLE;
};

// ---------------------------------------------------------------------------
// Vertex layouts that several effects share
//
// Two layouts account for every point-and-quad effect in the renderer, and both
// happen to be twenty bytes: a position and two per-vertex floats, or a position
// and a texture coordinate. Each was written out by hand at the twelve places
// that build such a pipeline - binding, stride, then one struct per attribute
// with its location, format and offset.
//
// The offsets have to agree with the shader that reads them, and nothing checks
// that they do. A stride or offset wrong in one of twelve copies is not a
// crash; it is a vertex stream read at the wrong places, which draws something
// that looks nearly right.

/// A binding that packs vertices back to back, with nothing between them.
inline VkVertexInputBindingDescription tightVertexBinding(uint32_t strideBytes,
                                                          uint32_t binding = 0) {
    VkVertexInputBindingDescription desc{};
    desc.binding = binding;
    desc.stride = strideBytes;
    desc.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
    return desc;
}

/// vec3 position, then two single floats - size and alpha, or brightness and
/// twinkle phase, depending on what is being drawn. Stride 20.
inline std::vector<VkVertexInputAttributeDescription> positionPlusTwoFloatsAttrs() {
    return {
        {.location = 0, .binding = 0, .format = VK_FORMAT_R32G32B32_SFLOAT, .offset = 0},
        {.location = 1, .binding = 0, .format = VK_FORMAT_R32_SFLOAT, .offset = 3 * sizeof(float)},
        {.location = 2, .binding = 0, .format = VK_FORMAT_R32_SFLOAT, .offset = 4 * sizeof(float)},
    };
}

/// vec3 position, then a vec2 texture coordinate. Stride 20.
inline std::vector<VkVertexInputAttributeDescription> positionPlusUvAttrs() {
    return {
        {.location = 0, .binding = 0, .format = VK_FORMAT_R32G32B32_SFLOAT, .offset = 0},
        {.location = 1, .binding = 0, .format = VK_FORMAT_R32G32_SFLOAT, .offset = 3 * sizeof(float)},
    };
}

/// Viewport and scissor set per command buffer rather than baked into the
/// pipeline - which is every pipeline here, because the window can resize.
inline std::vector<VkDynamicState> viewportAndScissorDynamic() {
    return {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
}

/// A vertex attribute description, from the layout stated without Vulkan.
///
/// The component count is the whole mapping: every vertex attribute in this
/// renderer is floats, so 2, 3 and 4 are the only widths there are.
inline VkVertexInputAttributeDescription toVkAttribute(const VertexAttribute& attribute,
                                                       uint32_t binding = 0) {
    VkFormat format = VK_FORMAT_UNDEFINED;
    switch (attribute.componentCount) {
        case 2: format = VK_FORMAT_R32G32_SFLOAT; break;
        case 3: format = VK_FORMAT_R32G32B32_SFLOAT; break;
        case 4: format = VK_FORMAT_R32G32B32A32_SFLOAT; break;
        default: break;
    }
    return VkVertexInputAttributeDescription{.location = attribute.location, .binding = binding, .format = format,
                                             .offset = attribute.offset};
}

/// The same for a whole layout.
template <typename Attributes>
std::vector<VkVertexInputAttributeDescription> toVkAttributes(const Attributes& attributes,
                                                              uint32_t binding = 0) {
    std::vector<VkVertexInputAttributeDescription> out;
    out.reserve(attributes.size());
    for (const VertexAttribute& attribute : attributes) {
        out.push_back(toVkAttribute(attribute, binding));
    }
    return out;
}

/// The binding a per-vertex layout of the given stride is read through.
inline VkVertexInputBindingDescription perVertexBinding(uint32_t stride,
                                                        uint32_t binding = 0) {
    VkVertexInputBindingDescription description{};
    description.binding = binding;
    description.stride = stride;
    description.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
    return description;
}

/// The format the shadow map is created with, and so the only one a pipeline
/// recording into it under dynamic rendering can name. Renderer's attachment
/// description says the same thing; they have to agree.
inline constexpr VkFormat kShadowDepthFormat = VK_FORMAT_D32_SFLOAT;

/// The depth-only pipeline every renderer draws its shadow pass with.
///
/// Four of them built it: characters, M2 doodads, WMOs and terrain. The state
/// was identical in all four down to the depth bias, and only the shaders, the
/// vertex format and the layout differ, which is what this takes.
///
/// Culling is off rather than front-face, because foliage and leaf cards are
/// effectively two-sided and front-face culling drops them out of the shadow
/// map depending on where the light is.
///
/// A null fragStage leaves that stage out: see buildDepthOnlyShadowPipeline.
inline VkPipeline buildShadowPipeline(
        VkDevice device, VkPipelineCache cache,
        const VkPipelineShaderStageCreateInfo& vertStage,
        const VkPipelineShaderStageCreateInfo* fragStage,
        const VkVertexInputBindingDescription& binding,
        const std::vector<VkVertexInputAttributeDescription>& attributes,
        VkPipelineLayout layout, VkRenderPass renderPass,
        bool dynamicRendering) {
    PipelineBuilder builder;
    if (fragStage) {
        builder.setShaders(vertStage, *fragStage);
    } else {
        builder.setVertexShaderOnly(vertStage);
    }
    builder.setVertexInput({binding}, attributes)
        .setTopology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)
        .setRasterization(VK_POLYGON_MODE_FILL, VK_CULL_MODE_NONE)
        .setDepthTest(true, true, VK_COMPARE_OP_LESS_OR_EQUAL)
        .setDepthBias(0.05f, 0.20f)
        .setNoColorAttachment()
        .setLayout(layout)
        .setDynamicStates(viewportAndScissorDynamic());
    // Which of the two the shadow pass will record with, asked of the context
    // by the caller. A separate argument rather than a null render pass,
    // because a null one already means "shadows are not available" to the
    // five places in Renderer that gate on it.
    if (dynamicRendering) {
        builder.setRenderingFormats({}, kShadowDepthFormat);
    } else {
        builder.setRenderPass(renderPass);
    }
    return builder.build(device, cache);
}

inline VkPipeline buildShadowPipeline(
        VkDevice device, VkPipelineCache cache,
        const VkPipelineShaderStageCreateInfo& vertStage,
        const VkPipelineShaderStageCreateInfo& fragStage,
        const VkVertexInputBindingDescription& binding,
        const std::vector<VkVertexInputAttributeDescription>& attributes,
        VkPipelineLayout layout, VkRenderPass renderPass,
        bool dynamicRendering) {
    return buildShadowPipeline(device, cache, vertStage, &fragStage, binding, attributes,
                               layout, renderPass, dynamicRendering);
}

/// The shadow pipeline for casters that are never alpha-tested: the same state
/// and the same map, with no fragment shader.
///
/// shadow.frag only ever discards, and only when a draw sets flags.x and .y,
/// which terrain, buildings and solid doodads never do. But a shader that can
/// discard must run for every covered sample before depth is written, which on
/// most hardware also turns off the fast depth-only path.
inline VkPipeline buildDepthOnlyShadowPipeline(
        VkDevice device, VkPipelineCache cache,
        const VkPipelineShaderStageCreateInfo& vertStage,
        const VkVertexInputBindingDescription& binding,
        const std::vector<VkVertexInputAttributeDescription>& attributes,
        VkPipelineLayout layout, VkRenderPass renderPass,
        bool dynamicRendering) {
    return buildShadowPipeline(device, cache, vertStage, nullptr, binding, attributes,
                               layout, renderPass, dynamicRendering);
}

/// The same for a renderer whose casters are all solid, falling back to
/// buildShadowPipeline (the same map, more slowly) if the driver refuses a
/// pipeline with no fragment stage. who names the renderer in the log.
VkPipeline buildSolidShadowPipeline(
        VkDevice device, VkPipelineCache cache,
        const VkPipelineShaderStageCreateInfo& vertStage,
        const VkPipelineShaderStageCreateInfo& fragStage,
        const VkVertexInputBindingDescription& binding,
        const std::vector<VkVertexInputAttributeDescription>& attributes,
        VkPipelineLayout layout, VkRenderPass renderPass,
        bool dynamicRendering, const char* who);

// Helper to create a pipeline layout from descriptor set layouts and push constant ranges
VkPipelineLayout createPipelineLayout(VkDevice device,
    const std::vector<VkDescriptorSetLayout>& setLayouts,
    const std::vector<VkPushConstantRange>& pushConstants = {});

// Helper to create a descriptor set layout from bindings
VkDescriptorSetLayout createDescriptorSetLayout(VkDevice device,
    const std::vector<VkDescriptorSetLayoutBinding>& bindings);

} // namespace rendering
} // namespace wowee
