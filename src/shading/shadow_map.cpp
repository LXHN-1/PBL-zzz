// shadow_map.cpp —— 负责人：成员 C，光照与阴影
#include "shadow_map.h"
#include "Pipeline.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace shading {

namespace {

std::vector<minihall::ShadedVertex> buildLightVertices(
    const core::Object& object,
    const core::Mat4& lightViewProjection)
{
    std::vector<minihall::ShadedVertex> vertices;
    vertices.reserve(object.tris.size() * 3);

    for (const core::Triangle& triangle : object.tris) {
        for (const core::TriVertex& source : triangle.v) {
            minihall::ShadedVertex vertex;
            vertex.worldPos = source.pos;
            vertex.vNormal = source.normal;
            vertex.vUv = source.uv;
            vertex.vColor = core::Vec3(1.0f, 1.0f, 1.0f);
            vertex.clipPos = minihall::mat4MulVec4(
                lightViewProjection, minihall::Vec4(source.pos, 1.0f));
            vertex.invW =
                (std::fabs(vertex.clipPos.w) > 1e-8f)
                    ? (1.0f / vertex.clipPos.w)
                    : 0.0f;
            vertex.objectId = static_cast<int>(object.id);
            vertices.push_back(vertex);
        }
    }

    return vertices;
}

bool isShadowCaster(const core::Object& object)
{
    return object.id != core::F && object.id != core::W;
}

} // namespace

ShadowMap buildShadowMap(const core::SceneState& scene,
                         int lightIndex,
                         const ShadowMapConfig& config)
{
    ShadowMap result;
    if (lightIndex < 0 ||
        lightIndex >= static_cast<int>(scene.lights.size()) ||
        config.resolution <= 0) {
        return result;
    }

    const core::Light& light =
        scene.lights[static_cast<std::size_t>(lightIndex)];

    result.resolution = config.resolution;
    result.lightPosition = light.pos;

    const core::Vec3 up(0.0f, 1.0f, 0.0f);
    const core::Mat4 lightView =
        core::matLookAt(light.pos, config.target, up);
    const core::Mat4 lightProjection =
        core::matPerspective(
            config.fovYdeg, 1.0f,
            config.nearPlane, config.farPlane);
    result.lightViewProjection =
        minihall::mat4Mul(lightProjection, lightView);

    minihall::FrameBuffer depthBuffer;
    depthBuffer.resize(config.resolution, config.resolution);
    depthBuffer.clear(0xFF000000u, 1.0f);

    minihall::PipelineConfig pipelineConfig;
    pipelineConfig.viewportX = 0;
    pipelineConfig.viewportY = 0;
    pipelineConfig.viewportW = config.resolution;
    pipelineConfig.viewportH = config.resolution;
    pipelineConfig.frontFaceCCW = true;
    pipelineConfig.cullMode = minihall::CullMode::Back;
    pipelineConfig.depthTestEnable = true;
    pipelineConfig.depthBias = 0.0f;

    minihall::RenderPipeline pipeline;
    pipeline.config = pipelineConfig;
    pipeline.target = &depthBuffer;

    for (const core::Object& object : scene.objects) {
        if (!isShadowCaster(object) || object.tris.empty()) {
            continue;
        }

        const std::vector<minihall::ShadedVertex> vertices =
            buildLightVertices(object, result.lightViewProjection);

        (void)pipeline.execute(vertices, true);
    }

    result.depth = depthBuffer.depth;
    return result;
}

float sampleShadowVisibility(const ShadowMap& shadowMap,
                             const core::Vec3& worldPos)
{
    if (!shadowMap.valid()) {
        return 1.0f;
    }

    const minihall::Vec4 clip = minihall::mat4MulVec4(
        shadowMap.lightViewProjection,
        minihall::Vec4(worldPos, 1.0f));

    if (clip.w <= 1e-8f) {
        return 1.0f;
    }

    const float invW = 1.0f / clip.w;
    const float ndcX = clip.x * invW;
    const float ndcY = clip.y * invW;
    const float ndcZ = clip.z * invW;

    if (ndcX < -1.0f || ndcX > 1.0f ||
        ndcY < -1.0f || ndcY > 1.0f ||
        ndcZ < -1.0f || ndcZ > 1.0f) {
        return 1.0f;
    }

    const int size = shadowMap.resolution;
    const float u = (ndcX + 1.0f) * 0.5f;
    const float v = (ndcY + 1.0f) * 0.5f;

    const int x = std::clamp(
        static_cast<int>(u * static_cast<float>(size)),
        0, size - 1);
    const int y = std::clamp(
        static_cast<int>((1.0f - v) * static_cast<float>(size)),
        0, size - 1);

    const float lightDepth = (ndcZ + 1.0f) * 0.5f;
    const float shadowDepth =
        shadowMap.depth[static_cast<std::size_t>(y) *
                        static_cast<std::size_t>(size) +
                        static_cast<std::size_t>(x)];

    return (lightDepth > shadowDepth + core::kShadowBias) ? 0.0f : 1.0f;
}

minihall::FrameBuffer makeShadowMapPreview(const ShadowMap& shadowMap)
{
    minihall::FrameBuffer preview;
    if (!shadowMap.valid()) {
        preview.resize(1, 1);
        preview.clear(0xFFFFFFFFu, 1.0f);
        return preview;
    }

    preview.resize(shadowMap.resolution, shadowMap.resolution);
    preview.clear(0xFFFFFFFFu, 1.0f);

    float minDepth = 1.0f;
    float maxDepth = 0.0f;
    bool hasCaster = false;
    for (float d : shadowMap.depth) {
        if (d < 0.9999f) {
            hasCaster = true;
            minDepth = std::min(minDepth, d);
            maxDepth = std::max(maxDepth, d);
        }
    }

    for (std::size_t i = 0; i < shadowMap.depth.size(); ++i) {
        const float d = shadowMap.depth[i];
        if (d >= 0.9999f) {
            preview.color[i] = 0xFFFFFFFFu;
            continue;
        }

        float normalized = 0.0f;
        if (hasCaster && maxDepth > minDepth + 1e-5f) {
            normalized = (d - minDepth) / (maxDepth - minDepth);
        }
        const uint32_t gray = static_cast<uint32_t>(
            std::lround(30.0f + normalized * 190.0f));
        preview.color[i] = 0xFF000000u |
                           (gray << 16) | (gray << 8) | gray;
    }

    return preview;
}

} // namespace shading
