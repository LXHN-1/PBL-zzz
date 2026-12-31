// renderer.cpp —— 负责人：成员 C，光照与阴影
#include "renderer.h"
#include "Pipeline.h"
#include "color_utils.h"
#include "flat_shading.h"
#include "gouraud_shading.h"
#include "lighting.h"
#include "phong_shading.h"
#include "shading_types.h"
#include "texture.h"

#include <cmath>
#include <vector>

namespace shading {

namespace {

std::vector<minihall::ShadedVertex> buildRenderVertices(
    const core::Object& object,
    const core::Camera& camera,
    int width,
    int height,
    const minihall::Mat4& viewProjection)
{
    (void)camera;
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
                viewProjection *
                minihall::Vec4(vertex.worldPos, 1.0f);
            vertex.invW =
                (std::fabs(vertex.clipPos.w) > 1e-8f)
                    ? (1.0f / vertex.clipPos.w)
                    : 0.0f;
            vertices.push_back(vertex);
        }
    }

    (void)width;
    (void)height;
    return vertices;
}

core::Vec3 materialAlbedoAt(const core::SceneState& scene,
                            const core::Material& material,
                            float u,
                            float v,
                            core::Vec3* textureColorOut = nullptr)
{
    core::Vec3 textureColor(1.0f, 1.0f, 1.0f);

    if (material.textureIndex >= 0 &&
        material.textureIndex < static_cast<int>(scene.textures.size())) {
        textureColor = sampleTexture(
            scene.textures[static_cast<std::size_t>(material.textureIndex)],
            u, v);
    }

    if (textureColorOut) {
        *textureColorOut = textureColor;
    }

    return multiplyColor(material.albedo, textureColor);
}

core::Vec3 shadeFlatOrGouraudFragment(
    const core::SceneState& scene,
    const core::Material& material,
    const minihall::Fragment& fragment,
    const ShadowMap* shadowMap,
    bool shadowsEnabled)
{
    core::Vec3 textureColor(1.0f, 1.0f, 1.0f);
    const core::Vec3 albedo =
        materialAlbedoAt(scene, material,
                         fragment.uv.x, fragment.uv.y,
                         &textureColor);

    // 环境光不受阴影影响，始终按最终纹理反照率计算。
    const core::Vec3 ambient =
        evaluateAmbient(scene, material, albedo);

    // Flat/Gouraud 的 B 输出是直接光项；这里乘纹理与主灯可见性。
    const core::Vec3 directPreTexture = toCore(fragment.color);
    const core::Vec3 direct = multiplyColor(directPreTexture, textureColor);

    float visibility = 1.0f;
    if (shadowsEnabled && shadowMap && shadowMap->valid()) {
        visibility = sampleShadowVisibility(
            *shadowMap, toCore(fragment.worldPos));
    }

    return ambient + direct * visibility;
}

core::Vec3 shadePhongPath(const core::SceneState& scene,
                          const core::Material& material,
                          const minihall::Fragment& fragment,
                          const ShadowMap* shadowMap,
                          bool shadowsEnabled)
{
    core::Vec3 textureColor(1.0f, 1.0f, 1.0f);
    const core::Vec3 albedo =
        materialAlbedoAt(scene, material,
                         fragment.uv.x, fragment.uv.y,
                         &textureColor);

    return shadePhongFragment(
        scene, material, albedo,
        toCore(fragment.worldPos),
        toCore(fragment.normal),
        shadowMap, shadowsEnabled);
}

} // namespace

bool renderScene(const core::SceneState& scene,
                 const ShadowMap* shadowMap,
                 const RenderSettings& settings,
                 int width,
                 int height,
                 minihall::FrameBuffer& target)
{
    if (width <= 0 || height <= 0) {
        return false;
    }

    target.resize(width, height);
    target.clear(packLinearRgbToArgb(scene.background), 1.0f);

    const minihall::Vec3 eye = toRender(scene.camera.pos);
    const core::Vec3 targetCore =
        scene.camera.pos + scene.camera.forward;
    const minihall::Vec3 center = toRender(targetCore);
    const minihall::Vec3 up = toRender(scene.camera.up);

    const minihall::Mat4 view =
        minihall::Mat4::lookAt(eye, center, up);
    const minihall::Mat4 projection =
        minihall::Mat4::perspective(
            scene.camera.fovYdeg,
            static_cast<float>(width) / static_cast<float>(height),
            scene.camera.nearPlane,
            scene.camera.farPlane);
    const minihall::Mat4 viewProjection = projection * view;

    minihall::PipelineConfig config;
    config.viewportX = 0;
    config.viewportY = 0;
    config.viewportW = width;
    config.viewportH = height;
    config.frontFaceCCW = true;
    config.cullMode = minihall::CullMode::Back;
    config.depthTestEnable = true;
    config.depthBias = 0.0f;

    minihall::RenderPipeline pipeline;
    pipeline.config = config;
    pipeline.target = &target;

    for (const core::Object& object : scene.objects) {
        if (object.tris.empty()) {
            continue;
        }

        std::vector<minihall::ShadedVertex> vertices =
            buildRenderVertices(object, scene.camera,
                                width, height, viewProjection);

        // 三条路径在 B 之前的准备步骤。
        if (settings.mode == ShadingMode::Flat) {
            applyFlatShading(vertices, scene, object.mat);
        } else if (settings.mode == ShadingMode::Gouraud) {
            applyGouraudShading(vertices, scene, object.mat);
        }
        // Phong 保留平滑 vNormal，B 之后逐片元求值。

        const std::vector<minihall::Fragment> fragments =
            pipeline.execute(vertices, true);

        for (const minihall::Fragment& fragment : fragments) {
            if (fragment.x < 0 || fragment.x >= target.width ||
                fragment.y < 0 || fragment.y >= target.height) {
                continue;
            }

            core::Vec3 linearColor;
            if (settings.mode == ShadingMode::Phong) {
                linearColor = shadePhongPath(
                    scene, object.mat, fragment,
                    shadowMap, settings.shadowsEnabled);
            } else {
                linearColor = shadeFlatOrGouraudFragment(
                    scene, object.mat, fragment,
                    shadowMap, settings.shadowsEnabled);
            }

            const std::size_t index =
                static_cast<std::size_t>(fragment.y) *
                    static_cast<std::size_t>(target.width) +
                static_cast<std::size_t>(fragment.x);

            target.color[index] = packLinearRgbToArgb(linearColor);
        }
    }

    return true;
}

void renderShadowMapPreview(const ShadowMap& shadowMap,
                            minihall::FrameBuffer& target)
{
    target = makeShadowMapPreview(shadowMap);
}

const char* shadingModeName(ShadingMode mode)
{
    switch (mode) {
    case ShadingMode::Flat:
        return "Flat";
    case ShadingMode::Gouraud:
        return "Gouraud";
    case ShadingMode::Phong:
        return "Phong";
    }
    return "Unknown";
}

} // namespace shading
