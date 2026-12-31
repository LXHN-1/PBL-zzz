// shadow_map.cpp —— 负责人：成员 C，光照与阴影
#include "shadow_map.h"
#include "Pipeline.h"
#include "shading_types.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace shading {

namespace {

std::vector<minihall::ShadedVertex> buildLightVertices(
    const core::Object& object,
    const minihall::Mat4& lightViewProjection)
{
    std::vector<minihall::ShadedVertex> vertices;
    vertices.reserve(object.tris.size() * 3);

    for (const core::Triangle& triangle : object.tris) {
        for (const core::TriVertex& source : triangle.v) {
            minihall::ShadedVertex vertex;
            vertex.worldPos = toRender(source.pos);
            vertex.vNormal = toRender(source.normal);
            vertex.vUv = minihall::Vec2(source.uv.x, source.uv.y);
            vertex.vColor = minihall::Vec3(1.0f, 1.0f, 1.0f);
            vertex.clipPos =
                lightViewProjection *
                minihall::Vec4(vertex.worldPos, 1.0f);
            vertex.invW =
                (std::fabs(vertex.clipPos.w) > 1e-8f)
                    ? (1.0f / vertex.clipPos.w)
                    : 0.0f;
            vertices.push_back(vertex);
        }
    }

    return vertices;
}

bool isShadowCaster(const core::Object& object)
{
    // F 地面和 W 墙面是主要接影面，不作为投影物，避免自阴影条纹。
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

    const minihall::Vec3 eye = toRender(light.pos);
    const minihall::Vec3 target = toRender(config.target);
    const minihall::Vec3 up(0.0f, 1.0f, 0.0f);

    const minihall::Mat4 lightView =
        minihall::Mat4::lookAt(eye, target, up);
    const minihall::Mat4 lightProjection =
        minihall::Mat4::perspective(
            config.fovYdeg, 1.0f,
            config.nearPlane, config.farPlane);
    result.lightViewProjection = lightProjection * lightView;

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

        // 只需要 B 写入 depthBuffer.depth；返回的片元列表在这里不使用。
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

    const minihall::Vec3 p = toRender(worldPos);
    const minihall::Vec4 clip =
        shadowMap.lightViewProjection * minihall::Vec4(p, 1.0f);

    if (clip.w <= 1e-8f) {
        return 1.0f;
    }

    const float invW = 1.0f / clip.w;
    const float ndcX = clip.x * invW;
    const float ndcY = clip.y * invW;
    const float ndcZ = clip.z * invW;

    // 超出灯视锥的片段按未遮挡处理。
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
    // B 的阴影图已经按窗口坐标存入，y 轴向下。
    const int y = std::clamp(
        static_cast<int>((1.0f - v) * static_cast<float>(size)),
        0, size - 1);

    const float lightDepth = (ndcZ + 1.0f) * 0.5f;
    const float shadowDepth =
        shadowMap.depth[static_cast<std::size_t>(y) *
                        static_cast<std::size_t>(size) +
                        static_cast<std::size_t>(x)];

    // 计划书冻结判定：光源空间深度 > 阴影图深度 + 0.05。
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

    // 背景（depth=1）保持白色；对投影物深度自动拉伸对比度。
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
        // 近灯处较暗、远离灯处较亮，背景仍为白色。
        const uint32_t gray = static_cast<uint32_t>(
            std::lround(30.0f + normalized * 190.0f));
        preview.color[i] = 0xFF000000u |
                           (gray << 16) | (gray << 8) | gray;
    }

    return preview;
}

} // namespace shading
