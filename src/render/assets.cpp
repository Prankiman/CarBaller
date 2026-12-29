#include "assets.h"

#include <SDL.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

namespace {

constexpr float BT_TO_UU = 50.0f;

bool loadBmpTexture(Texture2D& tex, const std::string& path,
                    bool repeatS = true, bool repeatT = true) {
    if (!std::filesystem::exists(path)) return false;
    SDL_Surface* source = SDL_LoadBMP(path.c_str());
    if (!source) {
        std::fprintf(stderr, "[assets] failed to load %s: %s\n",
                     path.c_str(), SDL_GetError());
        return false;
    }
    SDL_Surface* rgba = SDL_ConvertSurfaceFormat(source, SDL_PIXELFORMAT_RGBA32, 0);
    SDL_FreeSurface(source);
    if (!rgba) {
        std::fprintf(stderr, "[assets] failed to convert %s: %s\n",
                     path.c_str(), SDL_GetError());
        return false;
    }
    std::vector<uint8_t> pixels(size_t(rgba->w) * size_t(rgba->h) * 4);
    for (int y = 0; y < rgba->h; ++y) {
        const auto* row = static_cast<const uint8_t*>(rgba->pixels) +
                          size_t(y) * size_t(rgba->pitch);
        std::memcpy(pixels.data() + size_t(y) * size_t(rgba->w) * 4,
                    row, size_t(rgba->w) * 4);
    }
    const bool ok = tex.create(rgba->w, rgba->h, pixels.data(),
                               repeatS, repeatT, /*mips=*/true);
    SDL_FreeSurface(rgba);
    if (!ok) std::fprintf(stderr, "[assets] failed to upload %s\n", path.c_str());
    return ok;
}

// Append a Wavefront OBJ (v/vt/vn and triangulated or polygonal f records).
// Vertex normals and UVs are preserved; face winding is fixed against the
// geometric normal so the renderer's front-face test stays reliable.
// shadeWheelMaterials paints the tire dark and the rim light from the vertex
// radius in the wheel's XZ plane (used by the detailed Fennec wheel asset).
bool appendObj(const std::string& path, MeshBuilder& mb, const Col& color,
               bool shadeWheelMaterials = false) {
    constexpr float kWheelTireRadius = 9.5f;
    std::ifstream file(path);
    if (!file) return false;

    std::vector<V3> positions, normals;
    std::vector<std::pair<float, float>> uvs;
    std::string line;
    auto vertexIndex = [](int i, size_t size, size_t& out) {
        if (i <= 0 || size_t(i) > size) return false;
        out = size_t(i - 1);
        return true;
    };
    while (std::getline(file, line)) {
        std::istringstream row(line);
        std::string kind;
        row >> kind;
        if (kind == "v") {
            V3 p;
            if (!(row >> p.x >> p.y >> p.z)) return false;
            positions.push_back(p);
        } else if (kind == "vt") {
            float u = 0, v = 0;
            if (!(row >> u >> v)) return false;
            uvs.emplace_back(u, v);
        } else if (kind == "vn") {
            V3 n;
            if (!(row >> n.x >> n.y >> n.z)) return false;
            normals.push_back(n.norm());
        } else if (kind == "f") {
            struct Ref { size_t p, uv, n; };
            std::vector<Ref> face;
            std::string token;
            while (row >> token) {
                std::istringstream indices(token);
                int p = 0, uv = 0, n = 0;
                char slashA = 0, slashB = 0;
                if (!(indices >> p >> slashA >> uv >> slashB >> n) ||
                    slashA != '/' || slashB != '/') {
                    std::fprintf(stderr, "[assets] invalid OBJ index in %s\n",
                                 path.c_str());
                    return false;
                }
                Ref ref{};
                if (!vertexIndex(p, positions.size(), ref.p) ||
                    !vertexIndex(uv, uvs.size(), ref.uv) ||
                    !vertexIndex(n, normals.size(), ref.n)) {
                    std::fprintf(stderr, "[assets] out-of-range OBJ index in %s\n",
                                 path.c_str());
                    return false;
                }
                face.push_back(ref);
            }
            for (size_t i = 1; i + 1 < face.size(); ++i) {
                const Ref refs[3] = {face[0], face[i], face[i + 1]};
                const V3 edgeA = positions[refs[1].p] - positions[refs[0].p];
                const V3 edgeB = positions[refs[2].p] - positions[refs[0].p];
                const V3 cross = edgeA.cross(edgeB);
                if (cross.len() < 1e-12f) continue;
                const V3 faceNormal = cross.norm();
                Col faceColor = color;
                if (shadeWheelMaterials) {
                    float radius = 0;
                    for (const Ref& ref : refs) {
                        const V3& p = positions[ref.p];
                        radius += std::sqrt(p.x * p.x + p.z * p.z) / 3.0f;
                    }
                    faceColor = radius > kWheelTireRadius
                                    ? Col(0.045f, 0.05f, 0.06f, 1)
                                    : Col(0.48f, 0.50f, 0.53f, 1);
                }
                uint32_t indices[3];
                for (int j = 0; j < 3; ++j) {
                    const V3& p = positions[refs[j].p];
                    const V3& n = normals[refs[j].n];
                    const auto& uv = uvs[refs[j].uv];
                    indices[j] = mb.addVert(p, n, uv.first, uv.second, faceColor);
                }
                mb.triOriented(indices[0], indices[1], indices[2], faceNormal);
            }
        }
    }
    return !mb.idx.empty();
}

bool readCmf(const std::string& path, std::vector<int32_t>& tris, std::vector<float>& pts) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    int32_t nt = 0, nv = 0;
    bool ok = std::fread(&nt, 4, 1, f) == 1 && std::fread(&nv, 4, 1, f) == 1;
    if (!ok || nt <= 0 || nv <= 0 || nt > 1000000 || nv > 1000000) {
        std::fclose(f);
        return false;
    }
    tris.resize(size_t(nt) * 3);
    pts.resize(size_t(nv) * 3);
    ok = std::fread(tris.data(), 4, tris.size(), f) == tris.size() &&
         std::fread(pts.data(), 4, pts.size(), f) == pts.size();
    std::fclose(f);
    return ok;
}

Col arenaColForPos(const V3& p) {
    if (p.y > 5150) return {0.33f, 0.20f, 0.15f, 1};   // orange net
    if (p.y < -5150) return {0.15f, 0.20f, 0.33f, 1};  // blue net
    return {0.200f, 0.205f, 0.235f, 1};                // ramps / extra geometry
}

void appendCmf(MeshBuilder& mb, const std::string& path) {
    std::vector<int32_t> tris;
    std::vector<float> pts;
    if (!readCmf(path, tris, pts)) {
        std::fprintf(stderr, "[assets] failed to read %s\n", path.c_str());
        return;
    }
    const size_t nv = pts.size() / 3;
    uint32_t base = uint32_t(mb.verts.size());
    std::vector<V3> nrm(nv, V3(0, 0, 0));

    for (size_t i = 0; i < nv; i++) {
        V3 p(pts[i * 3] * BT_TO_UU, pts[i * 3 + 1] * BT_TO_UU, pts[i * 3 + 2] * BT_TO_UU);
        mb.addVert(p, V3(0, 0, 1), 0, 0, arenaColForPos(p));
    }
    for (size_t t = 0; t + 2 < tris.size(); t += 3) {
        uint32_t i0 = uint32_t(tris[t]), i1 = uint32_t(tris[t + 1]), i2 = uint32_t(tris[t + 2]);
        if (i0 >= nv || i1 >= nv || i2 >= nv) continue;
        const Vertex& a = mb.verts[base + i0];
        const Vertex& b = mb.verts[base + i1];
        const Vertex& c = mb.verts[base + i2];
        V3 e1(b.px - a.px, b.py - a.py, b.pz - a.pz);
        V3 e2(c.px - a.px, c.py - a.py, c.pz - a.pz);
        V3 fn = e1.cross(e2);
        if (fn.len() < 1e-9f) continue;
        nrm[i0] += fn;
        nrm[i1] += fn;
        nrm[i2] += fn;
        mb.idx.push_back(base + i0);
        mb.idx.push_back(base + i1);
        mb.idx.push_back(base + i2);
    }
    // angle-limited smoothing: only merge face normals within ~50 degrees
    std::vector<std::vector<V3>> adj(nv);
    std::vector<int> vertTris(nv, 0);
    for (size_t t = 0; t + 2 < tris.size(); t += 3) {
        uint32_t i0 = uint32_t(tris[t]), i1 = uint32_t(tris[t + 1]), i2 = uint32_t(tris[t + 2]);
        if (i0 >= nv || i1 >= nv || i2 >= nv) continue;
        const Vertex& a = mb.verts[base + i0];
        const Vertex& b = mb.verts[base + i1];
        const Vertex& c = mb.verts[base + i2];
        V3 e1(b.px - a.px, b.py - a.py, b.pz - a.pz);
        V3 e2(c.px - a.px, c.py - a.py, c.pz - a.pz);
        V3 fn = e1.cross(e2).norm();
        adj[i0].push_back(fn);
        adj[i1].push_back(fn);
        adj[i2].push_back(fn);
    }
    for (size_t i = 0; i < nv; i++) {
        if (adj[i].empty()) continue;
        V3 ref = adj[i][0];
        V3 acc(0, 0, 0);
        for (const V3& n : adj[i])
            if (n.dot(ref) > 0.64f) acc += n;   // ~50 deg
        V3 out = acc.norm();
        if (out.len() < 0.5f) out = ref;
        mb.verts[base + i].nx = out.x;
        mb.verts[base + i].ny = out.y;
        mb.verts[base + i].nz = out.z;
    }
}

void buildArenaFloor(MeshBuilder& mb) {
    const Col floorC(1, 1, 1, 1);
    const float X = 4096, Y = 5120;
    // A tessellated grid so the optional grass height map can displace
    // vertices in the vertex shader. UVs span the whole floor once.
    constexpr int NX = 128, NY = 160;
    std::vector<std::vector<uint32_t>> rows(NY + 1,
                                            std::vector<uint32_t>(NX + 1));
    for (int y = 0; y <= NY; ++y) {
        const float v = float(y) / NY;
        for (int x = 0; x <= NX; ++x) {
            const float u = float(x) / NX;
            rows[y][x] = mb.addVert(
                V3(-X + 2.0f * X * u, -Y + 2.0f * Y * v, 0),
                V3(0, 0, 1), u, v, floorC);
        }
    }
    for (int y = 0; y < NY; ++y) {
        for (int x = 0; x < NX; ++x) {
            const uint32_t a = rows[y][x], b = rows[y][x + 1];
            const uint32_t c = rows[y + 1][x + 1], d = rows[y + 1][x];
            mb.triOriented(a, b, c, V3(0, 0, 1));
            mb.triOriented(a, c, d, V3(0, 0, 1));
        }
    }
}

void buildArenaShell(MeshBuilder& mb, const std::string& meshDir) {
    const Col ceilC(0.085f, 0.095f, 0.125f, 1);
    const Col wallC(0.165f, 0.170f, 0.205f, 1);

    const float X = 4096, Y = 5120, Z = 2044;

    // ceiling (normal -Z)
    mb.quad({-X, -Y, Z}, {-X, Y, Z}, {X, Y, Z}, {X, -Y, Z}, ceilC);
    // side walls (inward normals)
    mb.quad({X, -Y, 0}, {X, -Y, Z}, {X, Y, Z}, {X, Y, 0}, wallC);
    mb.quad({-X, -Y, 0}, {-X, Y, 0}, {-X, Y, Z}, {-X, -Y, Z}, wallC);

    for (int i = 0; i < 16; i++) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "/soccar/mesh_%d.cmf", i);
        appendCmf(mb, meshDir + buf);
    }
}

void buildMarkings(MeshBuilder& mb) {
    const Col line(0.80f, 0.86f, 0.95f, 0.42f);
    mb.flatRect(V3(0, 0, 0), 4096, 22, 2, line);                 // halfway line
    mb.ringZ({0, 0, 2}, 886, 930, 72, line, line);          // center circle
    for (int s = -1; s <= 1; s += 2) {
        mb.flatRect(V3(0, float(s) * 4096, 0), 1024, 22, 2, line);      // goal box front
        mb.flatRect(V3(-1024, float(s) * 4608, 0), 22, 512, 2, line);   // sides
        mb.flatRect(V3(1024, float(s) * 4608, 0), 22, 512, 2, line);
    }
}

void discY(MeshBuilder& mb, float y, float radius, int segs, const Col& c, int sign) {
    V3 n(0, float(sign), 0);
    uint32_t center = mb.addVert(V3(0, y, 0), n, 0.5f, 0.5f, c);
    std::vector<uint32_t> ring;
    for (int i = 0; i <= segs; i++) {
        float a = float(i) / segs * 2 * (float)M_PI;
        ring.push_back(mb.addVert(V3(std::cos(a) * radius, y, std::sin(a) * radius), n, 0, 0, c));
    }
    for (int i = 0; i < segs; i++) mb.triOriented(center, ring[i], ring[i + 1], n);
}

void annulusY(MeshBuilder& mb, float y, float r0, float r1, int segs, const Col& c, int sign) {
    V3 n(0, float(sign), 0);
    std::vector<uint32_t> a, b;
    for (int i = 0; i <= segs; i++) {
        float ang = float(i) / segs * 2 * (float)M_PI;
        V3 dir(std::cos(ang), 0, std::sin(ang));
        a.push_back(mb.addVert(V3(0, y, 0) + dir * r0, n, 0, 0, c));
        b.push_back(mb.addVert(V3(0, y, 0) + dir * r1, n, 1, 0, c));
    }
    for (int i = 0; i < segs; i++) {
        mb.triOriented(a[i], b[i], b[i + 1], n);
        mb.triOriented(a[i], b[i + 1], a[i + 1], n);
    }
}

void buildWheel(MeshBuilder& mb, float r, float hw) {
    const Col tire(0.065f, 0.065f, 0.075f, 1);
    const Col rim(0.60f, 0.62f, 0.65f, 1);
    const Col hub(0.17f, 0.18f, 0.20f, 1);
    mb.cylinder(V3(0, -hw, 0), V3(0, hw, 0), r, r, 22, tire, false, false);
    for (int s : {-1, 1}) {
        float k = float(s);
        annulusY(mb, k * hw, r * 0.63f, r, 22, tire, s);               // sidewall
        annulusY(mb, k * (hw - 0.4f), r * 0.63f, r * 0.24f, 22, rim, s); // rim face
        discY(mb, k * (hw - 1.1f), r * 0.24f, 16, hub, s);              // recessed hub
    }
}

// ---------------------------------------------------------------- ball tex
void buildBallTexture(Texture2D& tex) {
    constexpr int W = 1024, H = 512;
    Image img;
    img.init(W, H);

    const float t = (1.0f + std::sqrt(5.0f)) / 2.0f;
    std::vector<V3> centers = {
        {0, 1, t}, {0, -1, t}, {0, 1, -t}, {0, -1, -t},
        {1, t, 0}, {-1, t, 0}, {1, -t, 0}, {-1, -t, 0},
        {t, 0, 1}, {-t, 0, 1}, {t, 0, -1}, {-t, 0, -1},
    };
    for (auto& c : centers) c = c.norm();

    auto smoothstep01 = [](float e0, float e1, float x) {
        float u = clampf((x - e0) / (e1 - e0), 0, 1);
        return u * u * (3 - 2 * u);
    };

    for (int y = 0; y < H; y++) {
        float v = (y + 0.5f) / H;
        float phi = v * (float)M_PI;
        for (int x = 0; x < W; x++) {
            float u = (x + 0.5f) / W;
            float th = u * 2 * (float)M_PI;
            V3 d(std::sin(phi) * std::cos(th), std::sin(phi) * std::sin(th), std::cos(phi));

            float d1 = -2, d2 = -2;
            for (const V3& c : centers) {
                float dv = d.dot(c);
                if (dv > d1) { d2 = d1; d1 = dv; }
                else if (dv > d2) { d2 = dv; }
            }
            // base panel color (white), pentagons dark, seams mid-gray
            float pent = smoothstep01(0.795f, 0.815f, d1);
            float seam = smoothstep01(0.016f, 0.004f, d1 - d2);

            float r = 0.93f, g = 0.94f, b = 0.95f;
            r = r * (1 - pent) + 0.26f * pent;
            g = g * (1 - pent) + 0.28f * pent;
            b = b * (1 - pent) + 0.31f * pent;
            r = r * (1 - seam) + 0.42f * seam;
            g = g * (1 - seam) + 0.44f * seam;
            b = b * (1 - seam) + 0.47f * seam;

            img.set(x, y, uint8_t(r * 255), uint8_t(g * 255), uint8_t(b * 255), 255);
        }
    }
    tex.create(W, H, img.px.data(), /*repeatS=*/true, /*repeatT=*/false,
               /*mips=*/true);
}

// ---------------------------------------------------------------- Fennec STL
// Model from Thingiverse #4195502 (CC BY-NC-SA, see assets/models/LICENSE.txt):
// binary STL, +Y forward, +X width (body centered on FGX), Z up, ground z=0.
bool readStl(const std::string& path, std::vector<float>& out) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    std::fseek(f, 0, SEEK_END);
    long sz = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (sz < 84) { std::fclose(f); return false; }
    uint8_t hdr[84];
    if (std::fread(hdr, 1, 84, f) != 84) { std::fclose(f); return false; }
    uint32_t n = 0;
    std::memcpy(&n, hdr + 80, 4);
    if (n == 0 || n > 2000000 || long(84) + long(n) * 50 != sz) {
        std::fclose(f);
        return false;   // not a binary STL (ascii unsupported: falls back)
    }
    out.resize(size_t(n) * 9);
    for (uint32_t i = 0; i < n; i++) {
        uint8_t rec[50];
        if (std::fread(rec, 1, 50, f) != 50) { std::fclose(f); return false; }
        float v[12];
        std::memcpy(v, rec, 48);   // skip the stored normal, recompute below
        for (int k = 0; k < 3; k++)
            for (int a = 0; a < 3; a++)
                out[size_t(i) * 9 + size_t(k) * 3 + a] = v[3 + k * 3 + a];
    }
    std::fclose(f);
    return true;
}

// Transform + paint raw STL triangles into the mesh (flat normals per face).
template <class Xf, class ColFn>
void appendStl(const std::vector<float>& tris, MeshBuilder& mb,
               const Xf& xf, const ColFn& colOf) {
    for (size_t i = 0; i + 8 < tris.size(); i += 9) {
        V3 a = xf(V3(tris[i], tris[i + 1], tris[i + 2]));
        V3 b = xf(V3(tris[i + 3], tris[i + 4], tris[i + 5]));
        V3 c = xf(V3(tris[i + 6], tris[i + 7], tris[i + 8]));
        V3 n = (b - a).cross(c - a);
        if (n.len() < 1e-12f) continue;
        n = n.norm();
        Col col = colOf((a + b + c) * (1.0f / 3.0f), n);
        uint32_t i0 = mb.addVert(a, n, 0, 0, col);
        uint32_t i1 = mb.addVert(b, n, 0, 0, col);
        uint32_t i2 = mb.addVert(c, n, 0, 0, col);
        mb.triOriented(i0, i1, i2, n);
    }
}

// Scale + placement against the real Octane hitbox (RocketSim config: 120.51
// long, front plane x=74.13, rear plane x=-46.38, top z=40.09 in car space).
// The real Fennec body sits noticeably inside the Octane hitbox. Keep the
// nose near the hitbox front while leaving a modest tail overhang, rather than
// making the rendered body fill the collision box.
constexpr float FK = 1.18f;       // model units -> car units (110.9 -> 130.9)
constexpr float FBACK = -55.0f;   // rear-most body point (tail pokes out)
constexpr float FGX = -12.01f;    // model body center (x, width axis)
constexpr float FGY = -36.4f;     // model rear-most point (y, length axis)
constexpr float CAR_GROUND = -17.0f;  // wheel contact plane in car space
// The imported Fennec OBJ set shares one model-space origin and wheel layout.
constexpr float DETAILED_FENNEC_SCALE = 1.10f;
constexpr float DETAILED_WHEEL_RADIUS = 13.0504f * DETAILED_FENNEC_SCALE;
// Local-asset wheel centers for FR, FL, RR, RL.
const V3 DETAILED_WHEEL_MOUNTS[4] = {
    {39.0511f, 21.5433f, -4.8893f},
    {39.0511f, -21.5433f, -4.8893f},
    {-29.2116f, 22.8976f, -3.7202f},
    {-29.2116f, -22.8976f, -3.7202f},
};

// Model -> car: forward +Y -> +X (yaw -90 deg), width X -> -Y, ground to -17.
V3 fennecBodyXf(const V3& p) {
    return V3((p.y - FGY) * FK + FBACK, -(p.x - FGX) * FK, p.z * FK + CAR_GROUND);
}

// Paint: body gray; glass on raked screens and the upper greenhouse.
// z/x cutouts are model-space window lines re-mapped through fennecBodyXf at
// the current FK/FBACK - keep them in sync if the placement changes.
Col fennecBodyCol(const V3& p, const V3& n) {
    const Col body(0.78f, 0.79f, 0.81f, 1);
    const Col glass(0.05f, 0.065f, 0.09f, 1);
    const bool raked = std::fabs(n.z) > 0.25f && std::fabs(n.z) < 0.94f &&
                       std::fabs(n.y) > 0.25f && p.z > 22.0f;
    const bool greenhouse = std::fabs(n.y) > 0.85f && n.z < 0.45f &&
                            p.z > 25.1f && p.x > -60.8f && p.x < 5.1f;
    return (raked || greenhouse) ? glass : body;
}

bool buildFennecBody(MeshBuilder& mb, const std::string& modelDir) {
    std::vector<float> tris;
    if (!readStl(modelDir + "/fennec.stl", tris)) return false;
    appendStl(tris, mb, fennecBodyXf, fennecBodyCol);
    return !mb.verts.empty();
}

// ---------------------------------------------------------------- Dominus
// Sketchfab low-poly Dominus fanart, extracted with Blender (the source .blend
// models only the right half; the Mirror modifier is baked into the exported
// STL). Model space = Blender world coords: forward +Y (headlights at max Y),
// width X (half-width 1.28699 after mirroring), up Z. Aligned to the Dominus
// hitbox (RocketSim config: 130.427 long, planes x = -56.21..74.21, z =
// -1.15..32.65, half-width 42.89) the same way Fennec aligns to Octane's:
// width-exact scale, tail just past the hitbox rear, wheels in the arches.
constexpr float DK = 33.3293f;        // model units -> car units (width-exact: 85.78)
constexpr float DYMIN = -2.17001f;    // model rear-most point (y, length axis)
constexpr float DZMIN = 0.124763f;    // model lowest point (front tire bottom)
constexpr float DXREAR = -61.0f;      // car-space x of the body's rear bumper
constexpr float D_GROUND = -17.0f;    // wheel contact plane in car space
// (= kCarRestZ: both car configs rest with their origin 17 above the floor,
// so the sculpted front tread - whose lowest point is the body's z-min -
// lands exactly on the ground)
                                      // (susp rest - wheel rad, RocketSim config)

// Model -> car: forward +Y -> +X, width X -> -Y, tire bottoms onto the
// contact plane.
V3 dominusBodyXf(const V3& p) {
    return V3((p.y - DYMIN) * DK + DXREAR, -p.x * DK, (p.z - DZMIN) * DK + D_GROUND);
}

// Paint: dark graphite body, near-black glass on the raked screens and the
// greenhouse above the beltline (cut lines below are car-space, derived from
// the source model's windshield box - keep in sync if the placement changes).
Col dominusBodyCol(const V3& p, const V3& n) {
    const Col body(0.13f, 0.14f, 0.16f, 1);
    const Col glass(0.04f, 0.05f, 0.06f, 1);
    const bool raked = std::fabs(n.z) > 0.25f && std::fabs(n.z) < 0.94f &&
                       p.z > 15.0f;
    const bool greenhouse = std::fabs(n.y) > 0.55f && n.z < 0.45f &&
                            p.z > 17.0f && p.x > -19.5f && p.x < 21.5f;
    return (raked || greenhouse) ? glass : body;
}

bool buildDominusBody(MeshBuilder& mb, const std::string& modelDir) {
    std::vector<float> tris;
    if (!readStl(modelDir + "/dominus.stl", tris)) return false;
    appendStl(tris, mb, dominusBodyXf, dominusBodyCol);
    return !mb.verts.empty();
}

// Dominus wheels: procedural, sized to the sculpt's silhouette (the wheel
// well openings and the ground contact of the body transform are calibrated
// to these numbers). Six real spoke boxes on each face stand proud of a
// recessed dark backdrop, so the player sees the wheels rotating through the
// gaps - the sculpted STLs' blank drum gave nothing to read motion from.
void buildSpokedWheel(MeshBuilder& mb, float r, float hw) {
    const Col tire(0.065f, 0.065f, 0.075f, 1);
    const Col rim(0.58f, 0.60f, 0.63f, 1);
    const Col dark(0.09f, 0.09f, 0.10f, 1);
    mb.cylinder(V3(0, -hw, 0), V3(0, hw, 0), r, r, 24, tire, false, false);
    for (int s : {-1, 1}) {
        const float k = float(s);
        annulusY(mb, k * hw, r * 0.72f, r, 24, tire, s);        // sidewall
        discY(mb, k * (hw - 1.2f), r * 0.72f, 24, dark, s);     // recessed backdrop
        // spokes: thin boxes running hub -> rim, proud of the backdrop
        const float w = r * 0.085f;                 // spoke half-width
        const float y0 = k * (hw - 1.2f), y1 = k * (hw - 0.35f);
        for (int i = 0; i < 6; i++) {
            const float a = float(i) / 6 * 2 * (float)M_PI;
            const V3 u(std::cos(a), 0, std::sin(a));
            const V3 v(-std::sin(a), 0, std::cos(a));
            const float rIn = r * 0.26f, rOut = r * 0.72f;
            auto P = [&](float rad, float e, float y) {
                return V3(u.x * rad + v.x * e * w, y, u.z * rad + v.z * e * w);
            };
            const V3 nu(u.x, 0, u.z), nv(v.x, 0, v.z), ny(0, k, 0);
            mb.quadOriented(P(rOut, -1, y0), P(rOut, 1, y0), P(rOut, 1, y1), P(rOut, -1, y1), nu, rim);
            mb.quadOriented(P(rIn, 1, y0), P(rIn, -1, y0), P(rIn, -1, y1), P(rIn, 1, y1), -nu, rim);
            mb.quadOriented(P(rIn, 1, y0), P(rOut, 1, y0), P(rOut, 1, y1), P(rIn, 1, y1), nv, rim);
            mb.quadOriented(P(rOut, -1, y0), P(rIn, -1, y0), P(rIn, -1, y1), P(rOut, -1, y1), -nv, rim);
            mb.quadOriented(P(rIn, -1, y1), P(rOut, -1, y1), P(rOut, 1, y1), P(rIn, 1, y1), ny, rim);
            mb.quadOriented(P(rIn, 1, y0), P(rOut, 1, y0), P(rOut, -1, y0), P(rIn, -1, y0), -ny, rim);
        }
        discY(mb, k * (hw - 0.35f), r * 0.26f, 12, rim, s);      // hub cap
    }
}

bool buildDominusWheels(MeshBuilder& front, MeshBuilder& back,
                        WheelMount mounts[4], const std::string& modelDir) {
    (void)modelDir;   // fully procedural: no STL dependency
    // Arch centers via the body transform of the sculpted hubs; radius =
    // the sculpt tire's vertical half-extent (so the tread grounds exactly
    // on D_GROUND and fills the arch like the source), width = its axle
    // half-thickness.
    const float archF = (1.106f - DYMIN) * DK + DXREAR;
    const float archR = (-1.438f - DYMIN) * DK + DXREAR;
    const float rF = 14.4f, hwF = 7.8f;
    const float rR = 16.0f, hwR = 6.9f;
    const float latF = 0.874f * DK, latR = 1.079f * DK;   // sculpted hub offsets

    mounts[0] = {V3(archF,  latF, D_GROUND + rF), rF, true};
    mounts[1] = {V3(archF, -latF, D_GROUND + rF), rF, true};
    mounts[2] = {V3(archR,  latR, D_GROUND + rR), rR, false};
    mounts[3] = {V3(archR, -latR, D_GROUND + rR), rR, false};

    buildSpokedWheel(front, rF, hwF);
    buildSpokedWheel(back, rR, hwR);
    return !front.verts.empty() && !back.verts.empty();
}

// Low-poly Fennec wheels: the procedural set used before the detailed assets.
// Their radii and arch centers share FK with the STL body, keeping them fitted
// to its scaled arches. The centers come from the model:
// front at X=51.25, rear at Y=-15.95, re-mapped with the body transform so
// resizing/repositioning the shell cannot leave the wheels behind.
bool buildFennecWheels(MeshBuilder& front, MeshBuilder& back,
                       WheelMount mounts[4], const std::string& modelDir) {
    (void)modelDir;   // fully procedural: no STL dependency
    const float rF = 19.5f / 2 * FK, rR = 22.0f / 2 * FK;
    const float lat = 26.2f;
    const float frontX = (51.25f - FGY) * FK + FBACK;
    const float rearX = (-15.95f - FGY) * FK + FBACK;
    const V3 mF(frontX, 0, CAR_GROUND + rF);
    const V3 mR(rearX, 0, CAR_GROUND + rR);

    mounts[0] = {V3(mF.x,  lat, mF.z), rF, true};
    mounts[1] = {V3(mF.x, -lat, mF.z), rF, true};
    mounts[2] = {V3(mR.x,  lat, mR.z), rR, false};
    mounts[3] = {V3(mR.x, -lat, mR.z), rR, false};

    buildSpokedWheel(front, rF, 6.0f);
    buildSpokedWheel(back, rR, 6.5f);
    return !front.verts.empty() && !back.verts.empty();
}

V3 scaleAboutGround(const V3& p, float scale, float groundPivot) {
    return V3(p.x * scale, p.y * scale,
              groundPivot + (p.z - groundPivot) * scale);
}

void scaleMesh(MeshBuilder& mesh, float scale, float groundPivot) {
    for (Vertex& vertex : mesh.verts) {
        vertex.px *= scale;
        vertex.py *= scale;
        vertex.pz = groundPivot + (vertex.pz - groundPivot) * scale;
    }
}

bool buildDetailedFennecWheels(MeshBuilder& front, MeshBuilder& back,
                               WheelMount mounts[4],
                               const std::filesystem::path& localAssets) {
    MeshBuilder imported;
    if (!appendObj((localAssets / "fennec_wheel.obj").string(), imported,
                   Col(1, 1, 1, 1), /*shadeWheelMaterials=*/true))
        return false;
    scaleMesh(imported, DETAILED_FENNEC_SCALE, 0.0f);
    front = std::move(imported);
    back.verts = front.verts;
    back.idx = front.idx;
    for (int i = 0; i < 4; ++i) {
        mounts[i] = {scaleAboutGround(DETAILED_WHEEL_MOUNTS[i],
                                      DETAILED_FENNEC_SCALE, CAR_GROUND),
                     DETAILED_WHEEL_RADIUS, i < 2};
    }
    return true;
}

}  // namespace

bool GameAssets::build(const std::string& meshDir, const std::string& modelDir,
                       int car, bool detailedFennec, bool detailedBall) {
    const std::filesystem::path modelRoot = std::filesystem::path(modelDir);
    const std::filesystem::path localAssets = modelRoot / "gameplay_assets";
    const std::filesystem::path textureDir = modelRoot.parent_path() / "textures";
    {
        MeshBuilder mb;
        buildArenaFloor(mb);
        arenaFloor.upload(mb.verts, mb.idx);
        loadBmpTexture(arenaFloorTex,
                       (localAssets / "beckwith_field.bmp").string(),
                       /*repeatS=*/false, /*repeatT=*/false);
        grassNormalTex.loadImage((textureDir / "grass_normal.jpg").string(),
                                 /*repeatS=*/true, /*repeatT=*/true);
        grassHeightTex.loadImage((localAssets / "grass/grass_height.png").string(),
                                 /*repeatS=*/true, /*repeatT=*/true);
    }
    {
        MeshBuilder mb;
        buildArenaShell(mb, meshDir);
        arenaShell.upload(mb.verts, mb.idx);
    }
    {
        MeshBuilder mb;
        buildMarkings(mb);
        markings.upload(mb.verts, mb.idx);
    }
    bool carBodyLoaded = false;
    {
        MeshBuilder mb, chassis, lenses;
        bool localFennec = false;
        if (car == 0 && detailedFennec) {
            MeshBuilder bodyCandidate, chassisCandidate;
            const bool bodyOk = appendObj(
                (localAssets / "fennec_body.obj").string(), bodyCandidate,
                Col(1, 1, 1, 1));
            const bool chassisOk = appendObj(
                (localAssets / "fennec_chassis.obj").string(), chassisCandidate,
                Col(1, 1, 1, 1));
            if (bodyOk && chassisOk) {
                // The detailed OBJ is about 10-14% smaller than the fitted
                // STL body; enlarge it 10% around the wheel contact plane.
                scaleMesh(bodyCandidate, DETAILED_FENNEC_SCALE, CAR_GROUND);
                scaleMesh(chassisCandidate, DETAILED_FENNEC_SCALE, CAR_GROUND);
                mb = std::move(bodyCandidate);
                chassis = std::move(chassisCandidate);
                appendObj((localAssets / "fennec_lenses.obj").string(), lenses,
                          Col(0.035f, 0.05f, 0.07f, 1));
                scaleMesh(lenses, DETAILED_FENNEC_SCALE, CAR_GROUND);
                loadBmpTexture(carBodyTex,
                               (localAssets / "fennec_body.bmp").string());
                loadBmpTexture(carChassisTex,
                               (localAssets / "fennec_chassis.bmp").string());
                localFennec = true;
            }
        }
        // Use the installed high-detail model when requested; the tracked
        // low-poly Fennec STL is the only fallback for that car.
        bool bodyOk = localFennec;
        if (!bodyOk && car == 1)
            bodyOk = buildDominusBody(mb, modelDir);
        if (!bodyOk && car == 0)
            bodyOk = buildFennecBody(mb, modelDir);
        if (!bodyOk)
            std::fprintf(stderr,
                         "[assets] failed to load car body for type %d from %s\n",
                         car, modelDir.c_str());
        carBodyLoaded = bodyOk;
        carBody.upload(mb.verts, mb.idx);
        carChassis.upload(chassis.verts, chassis.idx);
        carLenses.upload(lenses.verts, lenses.idx);
    }
    {
        MeshBuilder mbF, mbB;
        bool wheels = false;
        // The low-poly Fennec keeps its matched procedural wheels.
        if (car == 0 && detailedFennec)
            wheels = buildDetailedFennecWheels(mbF, mbB, wheelMounts,
                                               localAssets);
        if (car == 1)
            wheels = buildDominusWheels(mbF, mbB, wheelMounts, modelDir);
        if (!wheels && !buildFennecWheels(mbF, mbB, wheelMounts, modelDir)) {
            buildWheel(mbF, 12.5f, 6.0f);
            buildWheel(mbB, 15.0f, 6.5f);
            wheelMounts[0] = {V3(51.25f, 25.90f, -4.5f), 12.5f, true};
            wheelMounts[1] = {V3(51.25f, -25.90f, -4.5f), 12.5f, true};
            wheelMounts[2] = {V3(-33.75f, 29.50f, -2.0f), 15.0f, false};
            wheelMounts[3] = {V3(-33.75f, -29.50f, -2.0f), 15.0f, false};
        }
        wheelFront.upload(mbF.verts, mbF.idx);
        wheelBack.upload(mbB.verts, mbB.idx);
    }
    {
        MeshBuilder detailedMesh;
        const bool meshLoaded = detailedBall &&
            appendObj((localAssets / "ball.obj").string(), detailedMesh,
                      Col(1, 1, 1, 1));
        const bool textureLoaded = meshLoaded &&
            loadBmpTexture(ballTex, (localAssets / "ball_default.bmp").string(),
                           /*repeatS=*/false, /*repeatT=*/false);
        if (meshLoaded && textureLoaded) {
            ball.upload(detailedMesh.verts, detailedMesh.idx);
        } else {
            if (detailedBall && !textureLoaded)
                std::fprintf(stderr,
                             "[assets] detailed ball mesh/texture unavailable; "
                             "using low-poly ball\n");
            MeshBuilder mb;
            mb.sphere(V3(0, 0, 0), kBallRadius, 20, 12, Col(1, 1, 1, 1),
                      /*uvForTexture=*/true);
            ball.upload(mb.verts, mb.idx);
            buildBallTexture(ballTex);
        }
    }
    {
        MeshBuilder mb;
        Col in(1, 1, 1, 0.75f), out(1, 1, 1, 0.75f);
        Col in2(1, 1, 1, 0.0f), out2(1, 1, 1, 0.0f);
        // soft band centered on radius 91 (uses uv-less ring: alpha via vertex color)
        mb.ringZ(V3(0, 0, 0), 74, 91, 64, in2, in);
        mb.ringZ(V3(0, 0, 0), 91, 108, 64, out, out2);
        indicator.upload(mb.verts, mb.idx);
    }
    {
        MeshBuilder mb;
        // Inner circle of the ball floor indicator: a soft band peaking at
        // kInnerR (just inside the outer ring's radius-74 hole), built once
        // at full size and scaled per frame by the renderer, which reads the
        // ball's height off it - the circle opens towards the ring as the
        // ball nears the floor and closes to a small dot as it climbs. The
        // alpha peaks at the band's middle and fades over 5uu on both sides,
        // so it reads as a line rather than a disc edge, and the whole thing
        // stays proportional to kInnerR when the renderer scales it.
        constexpr float w = 5.0f;
        const Col mid(1, 1, 1, 0.85f), edge(1, 1, 1, 0.0f);
        mb.ringZ(V3(0, 0, 0), kInnerR - w, kInnerR, 64, edge, mid);
        mb.ringZ(V3(0, 0, 0), kInnerR, kInnerR + w, 64, mid, edge);
        indicatorInner.upload(mb.verts, mb.idx);
    }
    {
        MeshBuilder mb;
        V3 n(0, 0, 1);
        uint32_t center = mb.addVert(V3(0, 0, 0), n, 0.5f, 0.5f, Col(0, 0, 0, 0.58f));
        std::vector<uint32_t> ring;
        for (int i = 0; i <= 40; i++) {
            float a = float(i) / 40 * 2 * (float)M_PI;
            ring.push_back(mb.addVert(V3(std::cos(a), std::sin(a), 0), n, 0, 0, Col(0, 0, 0, 0)));
        }
        for (int i = 0; i < 40; i++) {
            mb.triOriented(center, ring[i], ring[i + 1], n);
        }
        shadowDisc.upload(mb.verts, mb.idx);
    }
    {
        // Flip reset indicator: a thin hollow disc that flashes just beneath
        // the car when a reset is earned. Two flat annuli (top + bottom) plus outer
        // and inner rim walls; the slab is 1/20th of its old 12uu thickness
        // (0.6uu total) so it reads as a flat glowing ring. Every face
        // brightens towards its edges and the whole thing is drawn additively,
        // so it reads as a ring of light with a hole in the middle (the car
        // straddles the hole).
        MeshBuilder mb;
        constexpr float kHalfT = 0.3f;    // half thickness -> a 0.6uu slab
        constexpr float kOut = 72.0f;     // outer radius (just past the nose)
        constexpr float kIn = 38.0f;      // hole radius
        constexpr int kSegs = 96;
        const Col faceIn(1, 1, 1, 0.16f), faceOut(1, 1, 1, 0.34f);
        const Col rimOut(1, 1, 1, 0.70f), rimIn(1, 1, 1, 0.55f);
        mb.ringZ(V3(0, 0, kHalfT), kIn, kOut, kSegs, faceIn, faceOut);    // top
        mb.ringZ(V3(0, 0, -kHalfT), kIn, kOut, kSegs, faceIn, faceOut);   // bottom
        mb.cylinder(V3(0, 0, -kHalfT), V3(0, 0, kHalfT), kOut, kOut, kSegs,
                    rimOut, false, false);                                 // outer rim
        mb.cylinder(V3(0, 0, -kHalfT), V3(0, 0, kHalfT), kIn, kIn, kSegs,
                    rimIn, false, false);                                  // inner rim
        flipDisc.upload(mb.verts, mb.idx);
    }
    return arenaFloor.valid() && arenaShell.valid() && carBody.valid() &&
           carBodyLoaded && ball.valid();
}

void GameAssets::destroy() {
    arenaFloor.destroy();
    arenaShell.destroy();
    markings.destroy();
    carBody.destroy();
    carChassis.destroy();
    carLenses.destroy();
    wheelFront.destroy();
    wheelBack.destroy();
    carBodyTex.destroy();
    carChassisTex.destroy();
    arenaFloorTex.destroy();
    grassNormalTex.destroy();
    grassHeightTex.destroy();
    ball.destroy();
    indicator.destroy();
    indicatorInner.destroy();
    shadowDisc.destroy();
    flipDisc.destroy();
    ballTex.destroy();
}
