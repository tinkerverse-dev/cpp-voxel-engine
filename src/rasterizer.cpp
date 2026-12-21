#include "voxel.hpp"

#include <algorithm>
#include <cstdio>

namespace voxel {

std::vector<uint8_t> Framebuffer::to_ppm_p6() const {
    if (width <= 0 || height <= 0) {
        return {};
    }
    const size_t expected = static_cast<size_t>(width) * static_cast<size_t>(height) * 3U;
    if (rgb.size() < expected) {
        return {};
    }
    char hdr[64];
    int hlen = std::snprintf(hdr, sizeof(hdr), "P6\n%d %d\n255\n", width, height);
    if (hlen <= 0 || static_cast<size_t>(hlen) >= sizeof(hdr)) {
        return {};
    }
    std::vector<uint8_t> out(static_cast<size_t>(hlen) + expected);
    std::copy(hdr, hdr + hlen, out.begin());
    std::copy_n(rgb.begin(), expected, out.begin() + hlen);
    return out;
}

std::string Framebuffer::to_ascii(int step_x, int step_y) const {
    if (width <= 0 || height <= 0 || rgb.size() < static_cast<size_t>(width) * static_cast<size_t>(height) * 3U) {
        return {};
    }
    static constexpr const char* RAMP = " .:-=+*#%@";
    std::string out;
    int sx = std::max(1, step_x);
    int sy = std::max(1, step_y);
    for (int y = 0; y < height; y += sy) {
        for (int x = 0; x < width; x += sx) {
            size_t idx = (static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3U;
            float lum = (0.299f * rgb[idx] + 0.587f * rgb[idx + 1U] + 0.114f * rgb[idx + 2U]) / 255.0f;
            int ri = std::clamp(static_cast<int>(lum * 9.0f), 0, 9);
            out.push_back(RAMP[ri]);
        }
        out.push_back('\n');
    }
    return out;
}

Framebuffer rasterize_mesh(const std::vector<Quad>& quads, Vec3f cam_pos, Vec3f look_at, int width, int height) {
    Framebuffer fb;
    if (width <= 0 || height <= 0) {
        return fb;
    }
    fb.width = width;
    fb.height = height;
    fb.rgb.assign(static_cast<size_t>(width) * static_cast<size_t>(height) * 3U, 200U);
    for (int y = 0; y < height; y++) {
        uint8_t sky_b = static_cast<uint8_t>(235 - (y * 60) / std::max(1, height));
        for (int x = 0; x < width; x++) {
            size_t idx = (static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3U;
            fb.rgb[idx] = 135U;
            fb.rgb[idx + 1U] = 190U;
            fb.rgb[idx + 2U] = sky_b;
        }
    }

    std::vector<float> zbuf(static_cast<size_t>(width) * static_cast<size_t>(height), 1e30f);

    Vec3f forward = (look_at - cam_pos).normalized();
    Vec3f world_up = (std::fabs(forward.y) > 0.99f) ? Vec3f{1.0f, 0.0f, 0.0f} : Vec3f{0.0f, 1.0f, 0.0f};
    Vec3f right = forward.cross(world_up).normalized();
    Vec3f up = right.cross(forward).normalized();
    float f = static_cast<float>(height) * 0.9f;
    float cx = static_cast<float>(width) * 0.5f;
    float cy = static_cast<float>(height) * 0.5f;
    Vec3f sun = Vec3f{0.55f, 0.85f, 0.40f}.normalized();

    struct ScreenVert {
        float x, y, z, ao;
    };

    auto project = [&](const Vec3f& wp, uint8_t ao_lvl, ScreenVert& sv) -> bool {
        Vec3f rel = wp - cam_pos;
        float cz = rel.dot(forward);
        if (cz <= 0.15f) {
            return false;
        }
        sv.x = cx + (rel.dot(right) * f) / cz;
        sv.y = cy - (rel.dot(up) * f) / cz;
        sv.z = cz;
        sv.ao = 0.45f + 0.55f * (static_cast<float>(ao_lvl) / 3.0f);
        return true;
    };

    auto edge = [](const ScreenVert& a, const ScreenVert& b, float px, float py) -> float {
        return (px - a.x) * (b.y - a.y) - (py - a.y) * (b.x - a.x);
    };

    auto draw_tri = [&](const ScreenVert& v0, const ScreenVert& v1, const ScreenVert& v2, Color3 col, float shade) {
        float area = edge(v0, v1, v2.x, v2.y);
        if (std::fabs(area) < 1e-4f) {
            return;
        }
        int minx = std::max(0, static_cast<int>(std::floor(std::min({v0.x, v1.x, v2.x}))));
        int maxx = std::min(width - 1, static_cast<int>(std::ceil(std::max({v0.x, v1.x, v2.x}))));
        int miny = std::max(0, static_cast<int>(std::floor(std::min({v0.y, v1.y, v2.y}))));
        int maxy = std::min(height - 1, static_cast<int>(std::ceil(std::max({v0.y, v1.y, v2.y}))));

        for (int y = miny; y <= maxy; y++) {
            for (int x = minx; x <= maxx; x++) {
                float px = static_cast<float>(x) + 0.5f;
                float py = static_cast<float>(y) + 0.5f;
                float w0 = edge(v1, v2, px, py) / area;
                float w1 = edge(v2, v0, px, py) / area;
                float w2 = edge(v0, v1, px, py) / area;
                constexpr float kEdgeEps = -1e-5f;
                if (w0 >= kEdgeEps && w1 >= kEdgeEps && w2 >= kEdgeEps) {
                    float cw0 = std::max(0.0f, w0);
                    float cw1 = std::max(0.0f, w1);
                    float cw2 = std::max(0.0f, w2);
                    float wsum = cw0 + cw1 + cw2;
                    if (wsum > 0.0f) {
                        cw0 /= wsum;
                        cw1 /= wsum;
                        cw2 /= wsum;
                    }
                    float z = cw0 * v0.z + cw1 * v1.z + cw2 * v2.z;
                    size_t pidx = static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x);
                    if (z < zbuf[pidx]) {
                        zbuf[pidx] = z;
                        float ao_mul = cw0 * v0.ao + cw1 * v1.ao + cw2 * v2.ao;
                        float light = std::clamp(shade * ao_mul, 0.12f, 1.0f);
                        fb.rgb[pidx * 3U] = static_cast<uint8_t>(static_cast<float>(col.r) * light);
                        fb.rgb[pidx * 3U + 1U] = static_cast<uint8_t>(static_cast<float>(col.g) * light);
                        fb.rgb[pidx * 3U + 2U] = static_cast<uint8_t>(static_cast<float>(col.b) * light);
                    }
                }
            }
        }
    };

    for (const auto& q : quads) {
        if ((q.corners[0] - cam_pos).dot(q.normal) >= 0.0f) {
            continue;
        }
        ScreenVert sv[4];
        if (!project(q.corners[0], q.ao[0], sv[0]) || !project(q.corners[1], q.ao[1], sv[1]) ||
            !project(q.corners[2], q.ao[2], sv[2]) || !project(q.corners[3], q.ao[3], sv[3])) {
            continue;
        }
        float shade = 0.45f + 0.55f * std::max(0.0f, q.normal.dot(sun));
        Color3 col = block_color(q.block);
        draw_tri(sv[0], sv[1], sv[2], col, shade);
        draw_tri(sv[0], sv[2], sv[3], col, shade);
    }
    return fb;
}

}  // namespace voxel
