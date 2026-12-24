#include <iomanip>
#include <iostream>
#include <vector>

#include "flat_shading.h"

using minihall::ShadedVertex;
using minihall::Vec3;

int main()
{
    shading::Light light;
    light.position = Vec3(0.0f, 3.0f, 3.0f);
    light.color = Vec3(1.0f, 1.0f, 1.0f);
    light.ambientStrength = 0.15f;

    shading::Material material;
    material.baseColor = Vec3(0.8f, 0.2f, 0.1f);
    material.specularColor = Vec3(1.0f, 1.0f, 1.0f);
    material.shininess = 32.0f;

    const Vec3 p0(-1.0f, -1.0f, 0.0f);
    const Vec3 p1( 1.0f, -1.0f, 0.0f);
    const Vec3 p2( 0.0f,  1.0f, 0.0f);
    const Vec3 cameraPosition(0.0f, 0.0f, 4.0f);

    std::vector<ShadedVertex> triangle(3);
    triangle[0].worldPos = p0;
    triangle[1].worldPos = p1;
    triangle[2].worldPos = p2;

    shading::applyFlatShading(
        triangle, cameraPosition, light, material);

    const Vec3 color = triangle[0].vColor;

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Flat linear RGB = ("
              << color.x << ", "
              << color.y << ", "
              << color.z << ")\n";

    return 0;
}
