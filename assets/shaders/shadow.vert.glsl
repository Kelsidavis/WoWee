#version 450

// The caster side of the shadow map, for terrain, buildings and doodads.
//
// The wind is in shadow_sway.glsli, shared with shadow_instanced.vert.glsl, and
// has to match m2.vert.glsl vertex for vertex - see there. This shader used to
// normalise height against a hardcoded twenty yards at an amplitude of one, so
// the two agreed only for a tree exactly twenty yards tall. Both sides are now
// handed the same numbers, from m2_sway.hpp.
layout(push_constant) uniform Push {
    mat4 lightSpaceModel;   // light-space * model, multiplied on the CPU
    vec4 sway;              // xy world origin (phase), z reference height, w amplitude
    ivec4 flags;            // x useTexture, y alphaTest, z foliageSway
    vec4 wind;              // x windTime
} push;

layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aTexCoord;
layout(location = 2) in vec4 aBoneWeights;
layout(location = 3) in vec4 aBoneIndicesF;

layout(location = 0) out vec2 TexCoord;

#include "shadow_sway.glsli"

void main() {
    vec4 pos = vec4(aPos, 1.0);

    // Wind vertex displacement for foliage - the same three layers, the same
    // constants and the same per-instance phase as m2.vert.glsl.
    if (push.flags.z != 0) {
        pos.xy += shadowFoliageSway(aPos, push.sway.xy, push.sway.z, push.sway.w, push.wind.x);
    }

    TexCoord = aTexCoord;
    gl_Position = push.lightSpaceModel * pos;
}
