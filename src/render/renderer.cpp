#include "renderer.h"

#include "mesh_builder.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

const char* LIT_VS = R"(#version 330 core
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNrm;
layout(location=2) in vec2 aUV;
layout(location=3) in vec4 aCol;
uniform mat4 uModel, uView, uProj;
uniform int uGrassSurface;
uniform int uImprovedLighting;
uniform sampler2D uHeightMap;
uniform sampler2D uNormalMap;
uniform float uDisplacementScale;
out vec3 vWorld;
out vec3 vNrm;
out vec2 vUV;
out vec4 vCol;
void main() {
    vec3 localPos = aPos;
    if (uGrassSurface != 0) {
        float height = textureLod(uHeightMap, aUV * 32.0, 0.0).r;
        localPos.z += (height - 0.5) * uDisplacementScale;
    }
    vec4 w = uModel * vec4(localPos, 1.0);
    vWorld = w.xyz;
    vNrm = mat3(uModel) * aNrm;
    vUV = aUV;
    vCol = aCol;
    gl_Position = uProj * uView * w;
}
)";

const char* LIT_FS = R"(#version 330 core
in vec3 vWorld;
in vec3 vNrm;
in vec2 vUV;
in vec4 vCol;
uniform int uMode;      // 0 = arena (world grid), 1 = textured, 2 = plain
uniform float uAlpha;   // global alpha (see-through arena surfaces)
uniform sampler2D uTex;
uniform sampler2D uArenaProjectionMap;
uniform int uProjectHdri;
uniform int uHdriReflection;
uniform sampler2D uNormalMap;
uniform sampler2D uReflectionMap;
uniform int uGrassSurface;
uniform int uImprovedLighting;
uniform float uMetallic;
uniform float uRoughness;
uniform float uSpecularStrength;
uniform float uReflectionStrength;
uniform vec3 uLightDir; // direction the light travels
uniform vec3 uTint;     // per-draw colour tint (car-control ghosts)
uniform vec3 uCameraPos;
uniform vec3 uPointPos[5];
uniform vec3 uPointColor[5];
out vec4 frag;

const float kPi = 3.14159265;

float distributionGGX(float NdotH, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float denom = NdotH * NdotH * (a2 - 1.0) + 1.0;
    return a2 / max(kPi * denom * denom, 1e-5);
}

float geometrySchlickGGX(float NdotX, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) / 8.0;
    return NdotX / max(NdotX * (1.0 - k) + k, 1e-5);
}

float geometrySmith(float NdotV, float NdotL, float roughness) {
    return geometrySchlickGGX(NdotV, roughness) *
           geometrySchlickGGX(NdotL, roughness);
}

vec3 fresnelSchlick(float cosTheta, vec3 F0) {
    return F0 + (1.0 - F0) *
        pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec3 fresnelSchlickRoughness(float cosTheta, vec3 F0, float roughness) {
    return F0 + (max(vec3(1.0 - roughness), F0) - F0) *
        pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

// Cook-Torrance direct lighting: GGX distribution, Smith geometry,
// Schlick Fresnel. `metallic` uses a metallic work-flow where F0 is the
// albedo for metals and 0.04 for dielectrics.
vec3 cookTorrance(vec3 N, vec3 V, vec3 L, vec3 radiance, vec3 albedo,
                  float metallic, float roughness, float specScale) {
    float NdotL = max(dot(N, L), 0.0);
    if (NdotL <= 0.0) return vec3(0.0);
    float NdotV = max(dot(N, V), 0.001);
    vec3 H = normalize(V + L);
    float NdotH = max(dot(N, H), 0.0);
    float HdotV = max(dot(H, V), 0.0);
    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    float D = distributionGGX(NdotH, roughness);
    float G = geometrySmith(NdotV, NdotL, roughness);
    vec3 F = fresnelSchlick(HdotV, F0);
    vec3 specular = D * G * F / max(4.0 * NdotV * NdotL, 1e-4);
    vec3 kd = (vec3(1.0) - F) * (1.0 - metallic);
    vec3 diffuse = kd * albedo;
    return (diffuse + specular * specScale) * radiance * NdotL;
}

void main() {
    vec3 N = normalize(vNrm);
    if (!gl_FrontFacing) N = -N;
    if (uProjectHdri != 0) {
        vec3 arenaCenter = vec3(0.0, 0.0, 1022.0);
        vec3 toArenaCenter = arenaCenter - vWorld;
        vec3 toCamera = uCameraPos - vWorld;
        vec3 surfaceNormal = normalize(vNrm);
        float interiorSide = dot(surfaceNormal, toArenaCenter);
        float cameraSide = dot(surfaceNormal, toCamera);
        if (interiorSide * cameraSide > 0.0) {
            vec3 projectionDir = normalize(vWorld - arenaCenter);
            projectionDir = vec3(-projectionDir.y, projectionDir.x,
                                 projectionDir.z);
            vec2 projectionUv = vec2(
                atan(projectionDir.y, projectionDir.x) / (2.0 * kPi),
                acos(clamp(projectionDir.z, -1.0, 1.0)) / kPi);
            vec3 projected = texture(uArenaProjectionMap, projectionUv).rgb;
            frag = vec4(pow(max(projected, vec3(0.0)), vec3(1.0 / 2.2)),
                        1.0);
            return;
        }
    }

    vec3 albedo = vCol.rgb * uTint;
    if (uMode == 1) {
        albedo *= texture(uTex, vUV).rgb;
        if (uGrassSurface != 0) {
            vec3 grassNormal = texture(uNormalMap, vUV * 64.0).xyz * 2.0 - 1.0;
            grassNormal.xy *= 0.55;
            N = normalize(grassNormal);
        }
    }
    if (uMode == 0) {
        vec2 g = abs(N.z) > 0.7 ? vWorld.xy : (abs(N.x) > 0.7 ? vWorld.zy : vWorld.xz);
        vec2 f1 = abs(fract(g / 1024.0) - 0.5) * 1024.0;
        float line1 = 1.0 - smoothstep(2.0, 7.0, min(f1.x, f1.y));
        albedo = mix(albedo, albedo * 1.85 + 0.03, line1 * 0.62);
        vec2 f2 = abs(fract(g / 256.0) - 0.5) * 256.0;
        float line2 = 1.0 - smoothstep(1.0, 3.0, min(f2.x, f2.y));
        albedo = mix(albedo, albedo * 1.35, line2 * 0.22);
    }
    vec3 hemi = mix(vec3(0.70, 0.74, 0.84), vec3(1.05), N.z * 0.5 + 0.5);
    vec3 lit;
    if (uImprovedLighting != 0) {
        vec3 V = normalize(uCameraPos - vWorld);
        float metallic = clamp(uMetallic, 0.0, 1.0);
        float roughness = clamp(uRoughness, 0.045, 1.0);
        vec3 direct = vec3(0.0);
        for (int i = 0; i < 5; ++i) {
            vec3 toLight = uPointPos[i] - vWorld;
            float distanceSquared = max(dot(toLight, toLight), 1.0);
            vec3 L = toLight * inversesqrt(distanceSquared);
            float attenuation = 1.0 /
                (1.0 + distanceSquared * 0.00000025);
            vec3 radiance = uPointColor[i] * (attenuation * 5.0);
            direct += cookTorrance(N, V, L, radiance, albedo, metallic,
                                   roughness, uSpecularStrength);
        }

        vec3 F0 = mix(vec3(0.04), albedo, metallic);
        vec3 Fenv = fresnelSchlickRoughness(max(dot(N, V), 0.0), F0, roughness);
        vec3 kdAmbient = (vec3(1.0) - Fenv) * (1.0 - metallic);
        vec3 ambient = kdAmbient * albedo * hemi * 0.035;

        vec3 reflected = reflect(-V, N);
        if (uHdriReflection != 0)
            reflected = vec3(-reflected.y, reflected.x, reflected.z);
        float envU = atan(reflected.y, reflected.x) / 6.2831853;
        if (uHdriReflection == 0) envU += 0.5;
        vec2 envUv = vec2(envU,
                          acos(clamp(reflected.z, -1.0, 1.0)) / 3.1415927);
        vec3 envReflection =
            textureLod(uReflectionMap, envUv, roughness * 6.0).rgb;
        vec3 specularIBL = envReflection * Fenv * uReflectionStrength;

        lit = ambient + direct + specularIBL;
    } else {
        // Low-spec path: simple hemisphere ambient + directional diffuse.
        lit = albedo *
            (vec3(0.36) * hemi +
             vec3(1.0, 0.97, 0.90) * max(dot(N, -uLightDir), 0.0) * 0.95);
    }
    frag = vec4(pow(max(lit, vec3(0)), vec3(1.0/2.2)), vCol.a * uAlpha);
}
)";

const char* UNLIT_VS = R"(#version 330 core
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNrm;
layout(location=2) in vec2 aUV;
layout(location=3) in vec4 aCol;
uniform mat4 uModel, uView, uProj;
out vec2 vUV;
out vec3 vDirection;
out vec4 vCol;
void main() {
    vec4 w = uModel * vec4(aPos, 1.0);
    vUV = aUV;
    vDirection = aPos;
    vCol = aCol;
    gl_Position = uProj * uView * w;
}
)";

const char* UNLIT_FS = R"(#version 330 core
in vec2 vUV;
in vec3 vDirection;
in vec4 vCol;
uniform int uTextured;   // 0 = vertex color, 1 = UV texture, 2 = radial disc, 3 = skybox
uniform sampler2D uTex;
uniform float uAlphaMul;
out vec4 frag;
void main() {
    vec4 c = vCol;
    if (uTextured == 1) c *= texture(uTex, vUV);
    if (uTextured == 3) {
        vec3 direction = normalize(vDirection);
        direction = vec3(-direction.y, direction.x, direction.z);
        vec2 skyboxUv = vec2(
            atan(direction.y, direction.x) / (2.0 * 3.14159265),
            acos(clamp(direction.z, -1.0, 1.0)) / 3.14159265);
        c *= texture(uTex, skyboxUv);
    }
    if (uTextured == 2) {
        float r = length(vUV - 0.5) * 2.0;
        float a = 1.0 - smoothstep(0.30, 1.0, r);
        c.a *= a * a;
    }
    c.rgb = pow(c.rgb, vec3(1.0/2.2));
    c.a *= uAlphaMul;
    frag = c;
}
)";

const V3 SKY(0.31f, 0.35f, 0.45f);
const V3 LIGHT_DIR(0.42f, -0.36f, -0.83f);  // light travels downward

// Improved lighting rig: four corner lights and one overhead light. The
// shaders loop over five entries, so keep this array in sync with their
// point-light loop bounds.
constexpr int kPointLightCount = 5;
const V3 kPointLightPositions[kPointLightCount] = {
    {-3500, -4300, 1750}, {3500, -4300, 1750},
    {-3500, 4300, 1750},  {3500, 4300, 1750},
    {0, 0, 1850},
};
const V3 kPointLightColors[kPointLightCount] = {
    {1.0f, 0.84f, 0.68f}, {0.72f, 0.86f, 1.0f},
    {0.78f, 1.0f, 0.82f}, {1.0f, 0.78f, 0.66f},
    {1.0f, 0.96f, 0.84f},
};

// One outline segment a->b as two crossed quads of width t. From any view
// angle at least one of the two faces you, so the outline never vanishes
// edge-on - no line-width/geometry-shader support needed.
void addEdge(MeshBuilder& mb, const V3& a, const V3& b, float t, const Col& c) {
    const V3 d = b - a;
    const float len = d.len();
    if (len < 1e-4f) return;
    const V3 axis = d / len;
    const V3 ref = std::fabs(axis.z) < 0.9f ? V3(0, 0, 1) : V3(1, 0, 0);
    const V3 u = axis.cross(ref).norm();
    const V3 v = axis.cross(u).norm();
    const float h = t * 0.5f;
    mb.quad(a + u * h, b + u * h, b - u * h, a - u * h, c);
    mb.quad(a + v * h, b + v * h, b - v * h, a - v * h, c);
}

// Flat, textureless colour for one custom-map mesh: a muted hue derived from
// the mesh's object name, so neighbouring pieces of geometry stay tellable
// apart without turning the map into a rainbow.
Col mapColorFor(const std::string& name) {
    uint32_t h = 2166136261u;
    for (unsigned char c : name) {
        h ^= c;
        h *= 16777619u;
    }
    const float hue = float(h % 360) / 360.0f;
    const float sat = 0.30f;
    const float val = 0.58f + float((h >> 11) % 32) / 32.0f * 0.30f;
    const float i = std::floor(hue * 6.0f);
    const float f = hue * 6.0f - i;
    const float p = val * (1 - sat);
    const float q = val * (1 - f * sat);
    const float t = val * (1 - (1 - f) * sat);
    float r, g, b;
    switch (int(i) % 6) {
        case 0: r = val; g = t;   b = p;   break;
        case 1: r = q;   g = val; b = p;   break;
        case 2: r = p;   g = val; b = t;   break;
        case 3: r = p;   g = q;   b = val; break;
        case 4: r = t;   g = p;   b = val; break;
        default: r = val; g = p;  b = q;   break;
    }
    return Col(r, g, b, 1.0f);
}

}  // namespace

bool Renderer::init(const std::string& meshDir, const std::string& modelDir,
                    int carBody, bool detailedFennec, bool detailedBall) {
    bool ok = true;
    ok &= lit_.compile(LIT_VS, LIT_FS, "lit");
    ok &= unlit_.compile(UNLIT_VS, UNLIT_FS, "unlit");
    ok &= assets_.build(meshDir, modelDir, carBody, detailedFennec, detailedBall);
    lit_.use();
    lit_.setInt("uHeightMap", 1);
    lit_.setInt("uNormalMap", 2);
    lit_.setInt("uArenaProjectionMap", 3);
    lit_.setInt("uReflectionMap", 4);
    for (int i = 0; i < kPointLightCount; ++i) {
        char uniform[32];
        std::snprintf(uniform, sizeof(uniform), "uPointPos[%d]", i);
        lit_.setVec3(uniform, kPointLightPositions[i].x,
                     kPointLightPositions[i].y, kPointLightPositions[i].z);
        std::snprintf(uniform, sizeof(uniform), "uPointColor[%d]", i);
        lit_.setVec3(uniform, kPointLightColors[i].x, kPointLightColors[i].y,
                     kPointLightColors[i].z);
    }
    {
        constexpr int W = 256, H = 128;
        Image reflection;
        reflection.init(W, H);
        const V3 zenith(0.12f, 0.17f, 0.26f);
        const V3 horizon(0.42f, 0.48f, 0.58f);
        const V3 ground(0.10f, 0.12f, 0.15f);
        auto toByte = [](float value) {
            return uint8_t(std::clamp(value, 0.0f, 1.0f) * 255.0f);
        };
        for (int y = 0; y < H; ++y) {
            const float v = (float(y) + 0.5f) / H;
            const float t = std::clamp(v * 2.0f, 0.0f, 1.0f);
            const V3 base = v < 0.5f ? zenith * (1.0f - t) + horizon * t
                                     : horizon * (2.0f - t) + ground * (t - 1.0f);
            for (int x = 0; x < W; ++x) {
                const float u = (float(x) + 0.5f) / W;
                const float lampBand =
                    std::pow(std::max(0.0f, 1.0f -
                        std::fabs(std::sin(u * 5.0f * float(M_PI)))), 24.0f) *
                    std::exp(-std::pow((v - 0.34f) * 28.0f, 2.0f));
                reflection.set(x, y,
                    toByte(base.x + lampBand * 0.45f),
                    toByte(base.y + lampBand * 0.45f),
                    toByte(base.z + lampBand * 0.45f), 255);
            }
        }
        reflectionFallback_.create(W, H, reflection.px.data(),
                                   /*repeatS=*/true, /*repeatT=*/false,
                                   /*mips=*/true);
    }
    {
        MeshBuilder mb;
        mb.sphere(V3(0, 0, 0), 15000.0f, 96, 48, Col(1, 1, 1, 1),
                  /*uvForTexture=*/true);
        skyboxMesh_.upload(mb.verts, mb.idx);
    }

    // Aim-trainer board/target: unit quads in the local XY plane. The render
    // pass places them on the vertical panel with a 90-degree X rotation.
    {
        MeshBuilder mb;
        mb.quad(V3(-1, -1, 0), V3(1, -1, 0), V3(1, 1, 0), V3(-1, 1, 0),
                Col(0.045f, 0.05f, 0.07f, 1.0f));
        aimBoard_.upload(mb.verts, mb.idx);
        mb.clear();
        mb.quad(V3(-1, -1, 0), V3(1, -1, 0), V3(1, 1, 0), V3(-1, 1, 0),
                Col(0.12f, 1.0f, 0.22f, 1.0f));
        aimTarget_.upload(mb.verts, mb.idx);
    }

    if (!ok) std::fprintf(stderr, "[renderer] init failed\n");
    return ok;
}

void Renderer::rebuildAssets(const std::string& meshDir,
                             const std::string& modelDir, int carBody,
                             bool detailedFennec, bool detailedBall) {
    assets_.destroy();
    assets_.build(meshDir, modelDir, carBody, detailedFennec, detailedBall);
    wheelSpin_ = 0;
}

void Renderer::shutdown() {
    assets_.destroy();
    skyboxMesh_.destroy();
    skyboxTexture_.destroy();
    reflectionFallback_.destroy();
    for (GpuMesh& m : mapMesh_) m.destroy();
    mapMesh_.clear();
    mapInst_.clear();
    particleMesh_.destroy();
    hitboxCar_.destroy();
    hitboxBall_.destroy();
    aimBoard_.destroy();
    aimTarget_.destroy();
    lit_.destroy();
    unlit_.destroy();
}

void Renderer::setHitboxDims(const V3& size, const V3& offset, float ballRadius) {
    hitboxCar_.destroy();
    hitboxBall_.destroy();
    if (size.x <= 0 || size.y <= 0 || size.z <= 0 || ballRadius <= 0) return;

    const Col carCol(1.0f, 0.58f, 0.10f, 0.95f);   // your car, RL orange
    const Col ballCol(0.35f, 1.0f, 0.45f, 0.95f);  // ball green (RL overlays)
    const float t = 2.2f;                          // line thickness (uu)

    // ---- car: the 12 edges of the oriented physics box (config offset
    // baked into car-local space, so the draw transform is just the frame).
    MeshBuilder mb;
    const V3 mn = offset - size * 0.5f;
    const V3 mx = offset + size * 0.5f;
    V3 v[8];
    for (int i = 0; i < 8; i++)
        v[i] = V3((i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y, (i & 4) ? mx.z : mn.z);
    static const int EDGES[12][2] = {
        {0, 1}, {2, 3}, {4, 5}, {6, 7},   // along X
        {0, 2}, {1, 3}, {4, 6}, {5, 7},   // along Y
        {0, 4}, {1, 5}, {2, 6}, {3, 7},   // along Z
    };
    for (const auto& e : EDGES) addEdge(mb, v[e[0]], v[e[1]], t, carCol);
    hitboxCar_.upload(mb.verts, mb.idx);

    // ---- ball: a wireframe globe at the collision radius, outset a touch
    // so the rings never z-fight the ball's skin.
    mb.clear();
    const float R = ballRadius + 2.0f;
    auto circle = [&](const V3& c0, const V3& u, const V3& w, float r, int segs) {
        for (int i = 0; i < segs; i++) {
            const float a0 = float(i) / segs * 2.0f * (float)M_PI;
            const float a1 = float(i + 1) / segs * 2.0f * (float)M_PI;
            addEdge(mb, c0 + (u * std::cos(a0) + w * std::sin(a0)) * r,
                        c0 + (u * std::cos(a1) + w * std::sin(a1)) * r, t, ballCol);
        }
    };
    circle(V3(0, 0, 0), V3(1, 0, 0), V3(0, 1, 0), R, 28);          // equator
    const float q = (float)M_PI * 0.25f;
    const float rl = R * std::cos(q), rz = R * std::sin(q);
    circle(V3(0, 0, rz), V3(1, 0, 0), V3(0, 1, 0), rl, 28);         // latitudes
    circle(V3(0, 0, -rz), V3(1, 0, 0), V3(0, 1, 0), rl, 28);
    for (int m = 0; m < 4; m++) {                                   // meridians
        const float a = m * (float)M_PI * 0.25f;
        circle(V3(0, 0, 0), V3(std::cos(a), std::sin(a), 0), V3(0, 0, 1), R, 28);
    }
    hitboxBall_.upload(mb.verts, mb.idx);
}

void Renderer::setMap(const maploader::MapData* data) {
    for (GpuMesh& m : mapMesh_) m.destroy();
    mapMesh_.clear();
    mapInst_.clear();
    mapFar_ = 0;
    if (!data || data->placements.empty()) return;

    static_assert(sizeof(Vertex) == sizeof(maploader::MapVertex),
                  "map vertices must match the renderer's vertex layout");

    // Local AABBs straight from the vertex data (the parser's bounds are only
    // a hint; culling must never be able to hide geometry on bad input).
    std::vector<V3> lo(data->shapes.size()), hi(data->shapes.size());

    mapMesh_.reserve(data->shapes.size());
    for (size_t si = 0; si < data->shapes.size(); si++) {
        const maploader::MapShape& s = data->shapes[si];
        const size_t nv = s.verts.size();
        std::vector<Vertex> v(nv);
        const Col c = mapColorFor(s.name);

        for (size_t i = 0; i < nv; i++) {
            v[i].px = s.verts[i].px;
            v[i].py = s.verts[i].py;
            v[i].pz = s.verts[i].pz;
            v[i].nx = 0;
            v[i].ny = 0;
            v[i].nz = 1;
            v[i].u = s.verts[i].u;
            v[i].v = s.verts[i].v;
            v[i].r = c.r;
            v[i].g = c.g;
            v[i].b = c.b;
            v[i].a = c.a;
            if (i == 0) {
                lo[si] = hi[si] = V3(v[i].px, v[i].py, v[i].pz);
            } else {
                lo[si] = V3(std::min(lo[si].x, v[i].px), std::min(lo[si].y, v[i].py),
                            std::min(lo[si].z, v[i].pz));
                hi[si] = V3(std::max(hi[si].x, v[i].px), std::max(hi[si].y, v[i].py),
                            std::max(hi[si].z, v[i].pz));
            }
        }

        // Angle-limited per-vertex normals - the same recipe appendCmf() uses
        // for the arena: merge face normals only within ~50 degrees, so hard
        // edges stay hard. Face normals follow the mesh's own winding, and the
        // lit shader flips them for back faces (gl_FrontFacing).
        std::vector<std::vector<V3>> adj(nv);
        for (size_t t = 0; t + 2 < s.idx.size(); t += 3) {
            const uint32_t i0 = s.idx[t], i1 = s.idx[t + 1], i2 = s.idx[t + 2];
            if (i0 >= nv || i1 >= nv || i2 >= nv) continue;
            const V3 a(v[i0].px, v[i0].py, v[i0].pz);
            const V3 b(v[i1].px, v[i1].py, v[i1].pz);
            const V3 d(v[i2].px, v[i2].py, v[i2].pz);
            const V3 fn = (b - a).cross(d - a);
            if (fn.len() < 1e-9f) continue;
            const V3 un = fn.norm();
            adj[i0].push_back(un);
            adj[i1].push_back(un);
            adj[i2].push_back(un);
        }
        for (size_t i = 0; i < nv; i++) {
            if (adj[i].empty()) continue;
            const V3 ref = adj[i][0];
            V3 acc(0, 0, 0);
            for (const V3& n : adj[i])
                if (n.dot(ref) > 0.64f) acc += n;
            V3 out = acc.norm();
            if (out.len() < 0.5f) out = ref;
            v[i].nx = out.x;
            v[i].ny = out.y;
            v[i].nz = out.z;
        }

        mapMesh_.push_back(GpuMesh());
        mapMesh_.back().upload(v, s.idx);
    }

    mapInst_.reserve(data->placements.size());
    for (const maploader::MapPlacement& pl : data->placements) {
        if (!pl.visible || pl.shape < 0 || (size_t)pl.shape >= data->shapes.size()) continue;
        const V3& a = lo[(size_t)pl.shape];
        const V3& b = hi[(size_t)pl.shape];
        V3 mn(1e30f, 1e30f, 1e30f), mx(-1e30f, -1e30f, -1e30f);
        for (int corner = 0; corner < 8; corner++) {
            const V3 w = pl.xform.mulPoint(
                V3((corner & 1) ? b.x : a.x, (corner & 2) ? b.y : a.y, (corner & 4) ? b.z : a.z));
            mn = V3(std::min(mn.x, w.x), std::min(mn.y, w.y), std::min(mn.z, w.z));
            mx = V3(std::max(mx.x, w.x), std::max(mx.y, w.y), std::max(mx.z, w.z));
        }
        MapInst in;
        in.xform = pl.xform;
        in.bmin = mn;
        in.bmax = mx;
        in.mesh = (uint32_t)pl.shape;
        mapInst_.push_back(in);
    }

    // Widest extent from the origin, so the far plane covers the whole map.
    float extent = 0;
    for (const MapInst& in : mapInst_) {
        extent = std::max({extent, std::fabs(in.bmin.x), std::fabs(in.bmax.x), std::fabs(in.bmin.y),
                           std::fabs(in.bmax.y), std::fabs(in.bmin.z), std::fabs(in.bmax.z)});
    }
    mapFar_ = extent * 1.3f;

    std::fprintf(stderr, "[renderer] map uploaded: %zu meshes, %zu placements\n", mapMesh_.size(),
                 mapInst_.size());
}

// The six frustum planes as (a,b,c,d) with a*px+b*py+c*pz+d >= 0 inside the
// view volume, extracted from proj*view so the test matches the projection
// exactly (no separate near/far bookkeeping).
void Renderer::buildFrustum() {
    const M4 c = proj_ * view_;
    const float* m = c.m;
    auto setPlane = [&](int plane, int r0, int s0, int r1, int s1) {
        for (int col = 0; col < 4; col++)
            frustum_[plane][col] = s0 * m[col * 4 + r0] + s1 * m[col * 4 + r1];
    };
    setPlane(0, 3, 1, 0, 1);   // left   = row3 + row0
    setPlane(1, 3, 1, 0, -1);  // right  = row3 - row0
    setPlane(2, 3, 1, 1, 1);   // bottom = row3 + row1
    setPlane(3, 3, 1, 1, -1);  // top    = row3 - row1
    setPlane(4, 3, 1, 2, 1);   // near   = row3 + row2
    setPlane(5, 3, 1, 2, -1);  // far    = row3 - row2
}

// Conservative AABB test: only the "p-vertex" (the corner furthest along the
// plane normal) has to be inside for the box to be partly inside.
bool Renderer::aabbVisible(const V3& mn, const V3& mx) const {
    for (int i = 0; i < 6; i++) {
        const float* p = frustum_[i];
        const float px = p[0] >= 0 ? mx.x : mn.x;
        const float py = p[1] >= 0 ? mx.y : mn.y;
        const float pz = p[2] >= 0 ? mx.z : mn.z;
        if (p[0] * px + p[1] * py + p[2] * pz + p[3] < 0) return false;
    }
    return true;
}

void Renderer::drawLit(const GpuMesh& mesh, const M4& model, int mode, float alpha,
                       const V3& tint, bool grassSurface,
                       bool improvedLightingSurface,
                       LightingMaterial material, float metallicOverride,
                       float roughnessOverride, bool projectHdri) {
    if (!mesh.valid()) return;
    lit_.setMat4("uModel", model.m);
    lit_.setInt("uMode", mode);
    lit_.setInt("uGrassSurface", grassSurface ? 1 : 0);
    lit_.setInt("uProjectHdri", projectHdri ? 1 : 0);
    lit_.setInt("uImprovedLighting",
                improvedLightingSurface && improvedLighting_ ? 1 : 0);
    lit_.setFloat("uAlpha", alpha);   // GL defaults to 0 - must set every draw
    lit_.setVec3("uTint", tint.x, tint.y, tint.z);
    lit_.setFloat("uDisplacementScale", grassSurface ? 0.8f : 0.0f);
    float metallic = 0.0f;
    float roughness = 0.85f;
    float specularStrength = 0.25f;
    float reflectionStrength = 0.08f;
    // The local assets have no PBR metallic/roughness maps, so each surface
    // class gets a conservative set of constant response values.
    switch (material) {
        case LightingMaterial::Arena:
            roughness = 0.94f;
            specularStrength = 0.15f;
            reflectionStrength = 0.03f;
            break;
        case LightingMaterial::Grass:
            roughness = 0.99f;
            specularStrength = 0.05f;
            reflectionStrength = 0.015f;
            break;
        case LightingMaterial::Ball:
            roughness = 0.48f;
            specularStrength = 0.6f;
            reflectionStrength = 0.20f;
            break;
        case LightingMaterial::CarPaint:
            roughness = 0.5f;
            specularStrength = 1.0f;
            reflectionStrength = 0.65f;
            break;
        case LightingMaterial::None:
            break;
    }
    if (metallicOverride >= 0.0f) metallic = metallicOverride;
    if (roughnessOverride >= 0.0f) roughness = roughnessOverride;
    lit_.setFloat("uMetallic", std::clamp(metallic, 0.0f, 1.0f));
    lit_.setFloat("uRoughness", std::clamp(roughness, 0.0f, 1.0f));
    lit_.setFloat("uSpecularStrength", specularStrength);
    lit_.setFloat("uReflectionStrength", reflectionStrength);
    mesh.draw();
}

// Body + wheels for one car frame. The player's car keeps the shared wheel
// spin; ghosts pass spinWheels=false so they do not disturb it and their
// wheels simply sit in their arches.
void Renderer::drawCar(const M4& model, const V3& tint, const CarPaint& finish,
                       const CarPaint& inner, bool spinWheels, float steer,
                       float dt, float signedSpeed, bool onGround) {
    const V3 finishTint(tint.x * finish.color.x, tint.y * finish.color.y,
                        tint.z * finish.color.z);
    const V3 innerTint(tint.x * inner.color.x, tint.y * inner.color.y,
                       tint.z * inner.color.z);
    assets_.carBodyTex.bind(0);
    drawLit(assets_.carBody, model, assets_.carBodyTex.valid() ? 1 : 2, 1.0f,
            finishTint, false, true, LightingMaterial::CarPaint,
            finish.metallic, finish.roughness);
    assets_.carChassisTex.bind(0);
    drawLit(assets_.carChassis, model,
            assets_.carChassisTex.valid() ? 1 : 2, 1.0f, innerTint,
            false, true, LightingMaterial::CarPaint,
            inner.metallic, inner.roughness);
    drawLit(assets_.carLenses, model, 2, 1.0f, tint);

    float avgR = 0;
    for (const WheelMount& w : assets_.wheelMounts) avgR += w.r;
    avgR /= 4.0f;
    if (spinWheels) {
        if (onGround) wheelSpin_ += (signedSpeed * dt) / avgR;
        else wheelSpin_ *= std::exp(-1.2f * dt);
    }

    for (const WheelMount& w : assets_.wheelMounts) {
        M4 local = M4::translate(w.pos);
        if (w.front) local = local * M4::rotateAxis(V3(0, 0, 1), steer);
        local = local * M4::rotateAxis(V3(0, 1, 0), spinWheels ? wheelSpin_ / (w.r / avgR) : 0.0f);
        // The detailed Fennec wheel mesh only carries spokes on its -Y face.
        // Turn right-side wheels 180 degrees around X so that face points
        // outward on both sides (a proper rotation, so winding/normals stay
        // valid). Procedural wheels are symmetric, so this is harmless there.
        if (w.pos.y > 0.0f)
            local = local * M4::rotateAxis(V3(1, 0, 0), float(M_PI));
        drawLit(w.front ? assets_.wheelFront : assets_.wheelBack, model * local,
                2, 1.0f, tint);
    }
}

void Renderer::drawUnlit(const GpuMesh& mesh, const M4& model, float alphaMul,
                         bool additive, bool textured, bool skybox) {
    if (!mesh.valid()) return;
    glBlendFunc(GL_SRC_ALPHA, additive ? GL_ONE : GL_ONE_MINUS_SRC_ALPHA);
    unlit_.setMat4("uModel", model.m);
    unlit_.setFloat("uAlphaMul", alphaMul);
    unlit_.setInt("uTextured", skybox ? 3 : textured ? 1 : 0);
    mesh.draw();
}

void Renderer::render(const RLCamera& cam, const RenderParams& p, const ParticleSystem& ps) {
    w_ = p.width;
    h_ = p.height;
    const SimSnapshot& s = *p.snap;

    glViewport(0, 0, w_, h_);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glClearColor(SKY.x, SKY.y, SKY.z, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    float aspect = h_ > 0 ? float(w_) / float(h_) : 1.0f;
    lastFovX = p.fovX;
    view_ = M4::viewRL(cam.eye, cam.target, cam.up);
    // Custom maps can extend far past the soccar shell, so stretch the far
    // plane to their extent (only ever a widening: geometry closer than the
    // old limit keeps the same depth precision it had).
    float far = 30000.0f;
    if (!mapInst_.empty() && mapFar_ > far) far = mapFar_;
    proj_ = M4::perspectiveH(p.fovX, aspect, 10.0f, far);

    const bool trainerOn = p.carControl && p.carControl->active;
    if (skyboxImagePath_ != p.skyboxHdriPath) {
        skyboxTexture_.destroy();
        skyboxImagePath_ = p.skyboxHdriPath;
        if (!skyboxImagePath_.empty())
            skyboxTexture_.loadImage(skyboxImagePath_, /*repeatS=*/true,
                                     /*repeatT=*/false, /*mips=*/true);
    }
    const bool arenaProject = p.useSkyboxHdri && p.projectHdriOnArena &&
                              skyboxTexture_.valid();
    if (arenaProject) skyboxTexture_.bind(3);
    if (p.useSkyboxHdri && skyboxTexture_.valid()) {
        unlit_.use();
        unlit_.setMat4("uView", view_.m);
        unlit_.setMat4("uProj", proj_.m);
        unlit_.setInt("uTex", 0);
        skyboxTexture_.bind(0);
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        drawUnlit(skyboxMesh_, M4::translate(cam.eye), 1.0f, false, false, true);
        glDepthMask(GL_TRUE);
        glEnable(GL_DEPTH_TEST);
    }

    lit_.use();
    lit_.setMat4("uView", view_.m);
    lit_.setMat4("uProj", proj_.m);
    lit_.setVec3("uLightDir", LIGHT_DIR.x, LIGHT_DIR.y, LIGHT_DIR.z);
    lit_.setVec3("uTint", 1.0f, 1.0f, 1.0f);
    lit_.setVec3("uCameraPos", cam.eye.x, cam.eye.y, cam.eye.z);
    lit_.setInt("uTex", 0);
    lit_.setInt("uHdriReflection",
                p.useSkyboxHdri && skyboxTexture_.valid() ? 1 : 0);
    improvedLighting_ = p.improvedLighting;

    // ---------- walls/ceiling are see-through (like Rocket League), and the
    // floor can use that same opacity. At opacity 1 the shell is opaque. A
    // loaded map replaces all of that.
    const bool mapOn = !mapInst_.empty();
    const bool flat = p.flatArena && !mapOn;
    const bool seeThrough = !mapOn && !flat && p.wallOpacity < 0.999f;
    const bool seeThroughFloor = !mapOn && !flat && p.semiTransparentFloor;
    const bool grassTextureActive = !mapOn && !p.semiTransparentFloor &&
                                    p.grassTexture &&
                                    assets_.arenaFloorTex.valid();
    const bool grassMapsActive = grassTextureActive &&
                                 assets_.grassNormalTex.valid() &&
                                 assets_.grassHeightTex.valid();
    const V3 floorTint = grassTextureActive
                             ? V3(1, 1, 1)
                             : V3(0.105f, 0.140f, 0.215f);
    if (improvedLighting_) {
        if (p.useSkyboxHdri && skyboxTexture_.valid()) skyboxTexture_.bind(4);
        else reflectionFallback_.bind(4);
    }

    // ---------- opaque
    if (mapOn) {
        buildFrustum();
        size_t drawn = 0;
        for (const MapInst& in : mapInst_) {
            if (!aabbVisible(in.bmin, in.bmax)) continue;
            drawLit(mapMesh_[in.mesh], in.xform, 2);  // mode 2 = plain, untextured
            drawn++;
        }
        static const bool dbgDraws = std::getenv("MAPLOADER_VERBOSE") != nullptr;
        static int dbgFrame = 0;
        if (dbgDraws && ++dbgFrame % 120 == 1)
            std::fprintf(stderr, "[renderer] map draws %zu / %zu\n", drawn, mapInst_.size());
    } else {
        // The challenge arena has no walls, so the car can drive past the
        // soccar floor quad. Stretch the visual floor to keep it underfoot.
        const M4 floorModel = flat ? M4::scale(V3(12.0f, 12.0f, 1.0f))
                                   : M4::identity();
        if (grassTextureActive) assets_.arenaFloorTex.bind(0);
        if (grassMapsActive) {
            assets_.grassHeightTex.bind(1);
            assets_.grassNormalTex.bind(2);
        }
        if (!seeThroughFloor) {
            const LightingMaterial floorMaterial =
                grassTextureActive ? LightingMaterial::Grass
                                   : LightingMaterial::Arena;
            drawLit(assets_.arenaFloor, floorModel, grassTextureActive ? 1 : 0,
                    1.0f, floorTint, grassMapsActive, true,
                    floorMaterial, -1.0f, -1.0f, arenaProject);
        }
        // The shell contains the walls and ceiling; grass maps affect only
        // the separate floor surface.
        if (!seeThrough && !flat) {
            drawLit(assets_.arenaShell, M4::identity(), 0, 1.0f,
                    V3(1, 1, 1), false, true, LightingMaterial::Arena);
        }
    }

    // ball (the car-control trainer has no use for it)
    if (!trainerOn) {
        M4 model = M4::fromFrame(s.ballF, s.ballR, s.ballU, s.ballPos);
        assets_.ballTex.bind(0);
        drawLit(assets_.ball, model, 1, 1.0f, V3(1, 1, 1), false, true,
                LightingMaterial::Ball);
    }

    // incoming car-control ghost: tinted blue while flying in, green/red for
    // the brief pass/fail flash.
    if (trainerOn && p.carControl->phase != 2) {
        V3 tint(0.55f, 0.78f, 1.0f);
        if (p.carControl->phase == 1)
            tint = p.carControl->lastPass ? V3(0.45f, 1.0f, 0.55f)
                                          : V3(1.0f, 0.45f, 0.42f);
        const CarControlState& cc = *p.carControl;
        M4 model = M4::fromFrame(cc.cloneF, cc.cloneR, cc.cloneU, cc.clonePos);
        drawCar(model, tint, CarPaint{}, CarPaint{}, false, 0.0f,
                p.dt, 0.0f, false);
    }

    // player car
    {
        M4 model = M4::fromFrame(s.carF, s.carR, s.carU, s.carPos);
        drawCar(model, V3(1, 1, 1), p.carFinish, p.carInner, true,
                p.steerInput * 0.5f, p.dt, s.carVel.dot(s.carF), s.onGround);
    }

    // ---------- transparent
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);

    if (seeThroughFloor) {
        lit_.use();
        drawLit(assets_.arenaFloor, M4::identity(), 0, p.wallOpacity,
                floorTint, false, true, LightingMaterial::Arena,
                -1.0f, -1.0f, arenaProject);
    }

    unlit_.use();
    unlit_.setMat4("uView", view_.m);
    unlit_.setMat4("uProj", proj_.m);
    unlit_.setInt("uTex", 0);

    if (!mapOn && !grassTextureActive)
        drawUnlit(assets_.markings, M4::identity(), 1.0f, false);

    if (p.showShadows) {
        // Both discs sit on the arena's fixed floor at z=3; a loaded map's
        // floor is wherever the car last stood (s.floorZ) and its ball rests
        // on whatever is under it, which we hang off the ball - the same
        // estimate the ring below uses. Read against world z, both discs would
        // hang in the sky over a map whose ground is a kilometre lower.
        const float carGround = s.hasMapFloor ? s.floorZ : 0.0f;
        float carA = clampf(1.0f - (s.carPos.z - carGround) / 500.0f, 0, 1);
        if (carA > 0.01f) {
            M4 m = M4::translate(V3(s.carPos.x, s.carPos.y,
                                    s.hasMapFloor ? s.floorZ + 1.0f : 3.0f)) *
                   M4::scale(V3(72, 66, 1));
            drawUnlit(assets_.shadowDisc, m, carA, false);
        }
        const float ballGround = mapOn ? s.ballPos.z - GameAssets::kBallRadius : 0.0f;
        float ballA = trainerOn ? 0.0f
                                : clampf(1.0f - (s.ballPos.z - ballGround) / 700.0f, 0, 1);
        if (ballA > 0.01f) {
            M4 m = M4::translate(V3(s.ballPos.x, s.ballPos.y,
                                    mapOn ? ballGround + 0.5f : 3.5f)) *
                   M4::scale(V3(95, 95, 1));
            drawUnlit(assets_.shadowDisc, m, ballA, false);
        }
    }

    // ---------- built-in aim trainer: backboard-sized panel with the bright
    // green target square. The panel is a separate physical collider in the
    // sim; here it is just a flat dark face and the emissive target.
    if (p.aim && p.aim->active && p.aim->boardHalfW > 0.0f) {
        const M4 face = M4::rotateAxis(V3(1, 0, 0), 0.5f * (float)M_PI);
        M4 board = M4::translate(p.aim->boardCenter) * face *
                   M4::scale(V3(p.aim->boardHalfW, p.aim->boardHalfH, 1));
        drawUnlit(aimBoard_, board, 1.0f, false);

        const V3 tc(p.aim->targetCenter.x, p.aim->boardCenter.y - 2.0f,
                    p.aim->targetCenter.z);
        M4 target = M4::translate(tc) * face *
                    M4::scale(V3(p.aim->targetHalf, p.aim->targetHalf, 1));
        drawUnlit(aimTarget_, target, 1.0f, false);
    }

    if (p.showBallRing && !trainerOn) {
        // The soccar marker sits on the world floor (z=4); on a custom map
        // the ground is wherever the ball rests, so hang it off the ball.
        const float ringZ = mapOn ? s.ballPos.z - 91.25f + 2.0f : 4.0f;
        M4 m = M4::translate(V3(s.ballPos.x, s.ballPos.y, ringZ));
        drawUnlit(assets_.indicator, m, 0.85f, false);

        // Inner circle - RL's height cue inside the ring. The circle opens
        // towards the ring as the ball's SURFACE nears the floor and closes
        // to a small dot as it climbs. Exponential in the surface gap, so
        // the change is proportional (every kGapHalve uu of clearance halves
        // it) and measured from the surface rather than the centre, so it is
        // exactly full size - kInnerR, just inside the ring's radius-74 hole
        // - at the moment of contact, and only ever smaller above it.
        constexpr float kGapHalve = 650.0f;  // uu of clearance per halving
        constexpr float kMinR = 3.5f;        // floor: it never quite vanishes
        const float gap = std::fmax(s.ballPos.z - GameAssets::kBallRadius, 0.0f);
        const float r =
            std::fmax(GameAssets::kInnerR * std::exp(-gap / kGapHalve), kMinR);
        const float sc = r / GameAssets::kInnerR;
        // Sits just above the ring's plane: the two never overlap (the circle
        // tops out at 65, the band starts at 74), but this keeps them from
        // fighting over depth if that geometry is ever tuned closer.
        M4 mi = M4::translate(V3(s.ballPos.x, s.ballPos.y, ringZ + 0.2f)) *
                M4::scale(V3(sc, sc, 1));
        drawUnlit(assets_.indicatorInner, mi, 0.85f, false);
    }

    // ---------- flip reset indicator (Settings > Camera): a glowing hollow
    // disc pinned under the car's underside when a *ball* reset is earned. It
    // rides in the car's own frame (so it stays under the wheels when the car
    // is tilted or inverted), additively blended so it glows, and plays a
    // one-shot 180 ms flash: expand from a point to full diameter, then pulse
    // outwards while fading to nothing. It does not persist while the reset
    // is held. Wall/ceiling resets never get here - see Sim::stepOnce.
    if (p.showFlipReset && s.flipReset && s.flipResetAge < 0.18f) {
        const float t = clampf(s.flipResetAge / 0.18f, 0.0f, 1.0f);
        float scale = 1.0f;
        float alpha = 1.8f;
        if (t < 0.45f) {
            // Expand from the centre to full diameter with an ease-out.
            const float u = t / 0.45f;
            const float ease = 1.0f - (1.0f - u) * (1.0f - u) * (1.0f - u);
            scale = lerpf(0.02f, 1.0f, ease);
        } else {
            // Pulse outwards past the full diameter and fade away completely.
            const float u = (t - 0.45f) / 0.55f;
            const float pulse = u * (2.0f - u);
            scale = lerpf(1.0f, 1.35f, pulse);
            alpha = 1.8f * (1.0f - u) * (1.0f - u);
        }
        // Local -Z points at the wheels, which reach 17uu below the car
        // origin: the thin disc's top face sits 3uu clear of them.
        M4 model = M4::fromFrame(s.carF, s.carR, s.carU, s.carPos) *
                   M4::translate(V3(0, 0, -20.3f)) *
                   M4::scale(V3(scale, scale, 1));
        drawUnlit(assets_.flipDisc, model, alpha, /*additive=*/true);
    }

    // ---------- physics hitbox outlines (Settings > Graphics).
    // Drawn in the transparent pass, depth-tested but offset slightly
    // toward the camera so box edges grazing the car body don't z-fight.
    if (p.showHitboxes) {
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(-1.0f, -1.0f);
        if (hitboxCar_.valid()) {
            M4 model = M4::fromFrame(s.carF, s.carR, s.carU, s.carPos);
            drawUnlit(hitboxCar_, model, 1.0f, false);
        }
        if (hitboxBall_.valid() && !trainerOn)
            drawUnlit(hitboxBall_, M4::translate(s.ballPos), 1.0f, false);
        glDisable(GL_POLYGON_OFFSET_FILL);
    }

    // ---------- particles: additive glows/sparks, then alpha-blended streaks
    if (ps.count() > 0) {
        V3 d = (cam.target - cam.eye).norm();
        V3 right = headingRight(d);
        float rl = right.len();
        if (rl > 1e-5f) right = right / rl; else right = V3(1, 0, 0);
        V3 back = d * -1.0f;
        V3 up = right.cross(back);

        static std::vector<Vertex> pv;
        static std::vector<uint32_t> pi;
        for (int pass = 0; pass < 2; ++pass) {
            const bool translucent = pass == 1;
            pv.clear();
            pi.clear();
            ps.buildQuads(right, up, pv, pi, translucent);
            if (pv.empty()) continue;
            particleMesh_.upload(pv, pi, /*dynamic=*/true);
            unlit_.setMat4("uModel", M4::identity().m);
            unlit_.setFloat("uAlphaMul", 1.0f);
            unlit_.setInt("uTextured", 2);  // analytic soft ellipse/disc
            glBlendFunc(GL_SRC_ALPHA,
                        translucent ? GL_ONE_MINUS_SRC_ALPHA : GL_ONE);
            particleMesh_.draw();
        }
    }

    // ---------- see-through walls, drawn last: blended over whatever is
    // behind them (car, ball, floor, sky), depth-tested but no depth writes
    if (seeThrough) {
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        lit_.use();   // drawLit's uniforms must land on the lit program
        drawLit(assets_.arenaShell, M4::identity(), 0, p.wallOpacity,
                V3(1, 1, 1), false, true, LightingMaterial::Arena);
    }

    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

bool Renderer::project(const V3& world, float& sx, float& sy) const {
    const float* v = view_.m;
    const float* m = proj_.m;
    // view * point (w = 1)
    float vx = v[0] * world.x + v[4] * world.y + v[8] * world.z + v[12];
    float vy = v[1] * world.x + v[5] * world.y + v[9] * world.z + v[13];
    float vz = v[2] * world.x + v[6] * world.y + v[10] * world.z + v[14];
    // proj * point
    float cx = m[0] * vx + m[4] * vy + m[8] * vz + m[12];
    float cy = m[1] * vx + m[5] * vy + m[9] * vz + m[13];
    float cw = m[3] * vx + m[7] * vy + m[11] * vz + m[15];
    if (cw <= 1e-4f) return false;
    float ndcx = cx / cw, ndcy = cy / cw;
    sx = (ndcx * 0.5f + 0.5f) * w_;
    sy = (1.0f - (ndcy * 0.5f + 0.5f)) * h_;
    return true;
}
