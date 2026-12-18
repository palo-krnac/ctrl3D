// Pictures of an assembly in motion and the video made of them.

#include "ctrl3d/view/Video.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>

#include "ctrl3d/view/PathTracer.h"

#ifdef _WIN32
#define CTRL3D_POPEN _popen
#define CTRL3D_PCLOSE _pclose
#else
#define CTRL3D_POPEN popen
#define CTRL3D_PCLOSE pclose
#endif

namespace ctrl3d::view {

namespace {

void move(float* p, const core::Transform& t, bool point) {
    const double x = p[0], y = p[1], z = p[2];
    const auto& m = t.m;
    p[0] = static_cast<float>(m[0] * x + m[1] * y + m[2] * z + (point ? m[3] : 0.0));
    p[1] = static_cast<float>(m[4] * x + m[5] * y + m[6] * z + (point ? m[7] : 0.0));
    p[2] = static_cast<float>(m[8] * x + m[9] * y + m[10] * z + (point ? m[11] : 0.0));
}

std::string quoted(const std::string& s) {
#ifdef _WIN32
    return "\"" + s + "\"";
#else
    std::string out = "'";
    for (const char c : s) out += c == '\'' ? std::string("'\\''") : std::string(1, c);
    return out + "'";
#endif
}


// The 5 x 7 font: five columns per character, the lowest bit at the top.
const std::uint8_t* glyph(char c) {
    static const std::uint8_t digits[10][5] = {{0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00}, {0x42, 0x61, 0x51, 0x49, 0x46},
                                               {0x21, 0x41, 0x45, 0x4B, 0x31}, {0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
                                               {0x3C, 0x4A, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03}, {0x36, 0x49, 0x49, 0x49, 0x36},
                                               {0x06, 0x49, 0x49, 0x29, 0x1E}};
    static const std::uint8_t letters[26][5] = {
        {0x7E, 0x11, 0x11, 0x11, 0x7E}, {0x7F, 0x49, 0x49, 0x49, 0x36}, {0x3E, 0x41, 0x41, 0x41, 0x22}, {0x7F, 0x41, 0x41, 0x22, 0x1C},
        {0x7F, 0x49, 0x49, 0x49, 0x41}, {0x7F, 0x09, 0x09, 0x09, 0x01}, {0x3E, 0x41, 0x49, 0x49, 0x7A}, {0x7F, 0x08, 0x08, 0x08, 0x7F},
        {0x00, 0x41, 0x7F, 0x41, 0x00}, {0x20, 0x40, 0x41, 0x3F, 0x01}, {0x7F, 0x08, 0x14, 0x22, 0x41}, {0x7F, 0x40, 0x40, 0x40, 0x40},
        {0x7F, 0x02, 0x0C, 0x02, 0x7F}, {0x7F, 0x04, 0x08, 0x10, 0x7F}, {0x3E, 0x41, 0x41, 0x41, 0x3E}, {0x7F, 0x09, 0x09, 0x09, 0x06},
        {0x3E, 0x41, 0x51, 0x21, 0x5E}, {0x7F, 0x09, 0x19, 0x29, 0x46}, {0x46, 0x49, 0x49, 0x49, 0x31}, {0x01, 0x01, 0x7F, 0x01, 0x01},
        {0x3F, 0x40, 0x40, 0x40, 0x3F}, {0x1F, 0x20, 0x40, 0x20, 0x1F}, {0x3F, 0x40, 0x38, 0x40, 0x3F}, {0x63, 0x14, 0x08, 0x14, 0x63},
        {0x07, 0x08, 0x70, 0x08, 0x07}, {0x61, 0x51, 0x49, 0x45, 0x43}};
    static const struct {
        char c;
        std::uint8_t g[5];
    } marks[] = {{'.', {0x00, 0x60, 0x60, 0x00, 0x00}}, {',', {0x00, 0x50, 0x30, 0x00, 0x00}}, {'-', {0x08, 0x08, 0x08, 0x08, 0x08}},
                 {'+', {0x08, 0x08, 0x3E, 0x08, 0x08}}, {':', {0x00, 0x36, 0x36, 0x00, 0x00}}, {'/', {0x20, 0x10, 0x08, 0x04, 0x02}},
                 {'=', {0x14, 0x14, 0x14, 0x14, 0x14}}, {'%', {0x23, 0x13, 0x08, 0x64, 0x62}}, {'(', {0x00, 0x1C, 0x22, 0x41, 0x00}},
                 {')', {0x00, 0x41, 0x22, 0x1C, 0x00}}, {'_', {0x40, 0x40, 0x40, 0x40, 0x40}}};
    if (c >= '0' && c <= '9') return digits[c - '0'];
    if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    if (c >= 'A' && c <= 'Z') return letters[c - 'A'];
    for (const auto& m : marks) {
        if (m.c == c) return m.g;
    }
    return nullptr;
}

class PngSequence final : public FrameSink {
public:
    PngSequence(std::string folder, std::string stem) : m_folder(std::move(folder)), m_stem(std::move(stem)) {
        std::error_code ec;
        std::filesystem::create_directories(m_folder, ec);
    }
    bool add(const std::vector<std::uint32_t>& pixels, int width, int height) override {
        char name[32];
        std::snprintf(name, sizeof name, "_%05d.png", ++m_count);
        const std::string path = (std::filesystem::path(m_folder) / (m_stem + name)).string();
        if (!writePng(pixels, width, height, path)) {
            m_error = "cannot write " + path;
            return false;
        }
        return true;
    }
    bool finish() override { return m_count > 0; }

private:
    std::string m_folder, m_stem;
    int m_count = 0;
};

class FfmpegVideo final : public FrameSink {
public:
    FfmpegVideo(FILE* pipe, int width, int height) : m_pipe(pipe), m_width(width), m_height(height) {}
    ~FfmpegVideo() override {
        if (m_pipe != nullptr) CTRL3D_PCLOSE(m_pipe);
    }
    bool add(const std::vector<std::uint32_t>& pixels, int width, int height) override {
        if (m_pipe == nullptr || width != m_width || height != m_height) {
            m_error = "the frame's size changed";
            return false;
        }
        // 0xAARRGGBB on a little-endian machine is B, G, R, A in memory: ffmpeg's bgra.
        if (std::fwrite(pixels.data(), 4, pixels.size(), m_pipe) != pixels.size()) {
            m_error = "ffmpeg stopped taking frames";
            return false;
        }
        return true;
    }
    bool finish() override {
        if (m_pipe == nullptr) return false;
        const int status = CTRL3D_PCLOSE(m_pipe);
        m_pipe = nullptr;
        if (status != 0) m_error = "ffmpeg ended with an error";
        return status == 0;
    }

private:
    FILE* m_pipe;
    int m_width, m_height;
};

}  // namespace

void tintParts(geom::Mesh& mesh, const geom::AssemblyResult& built, const std::vector<core::ComponentId>& components, std::uint32_t color) {
    for (const geom::AssemblyPart& part : built.parts) {
        if (std::find(components.begin(), components.end(), part.component) == components.end()) continue;
        for (std::size_t t = part.firstTriangle; t < part.firstTriangle + part.triangles && t < mesh.triangleFace.size(); ++t) {
            const std::uint32_t face = mesh.triangleFace[t];
            if (mesh.faceColor.size() <= face) mesh.faceColor.resize(face + 1, 0);
            mesh.faceColor[face] = color;
        }
    }
}

geom::Mesh posedMesh(const geom::AssemblyResult& built, const std::vector<core::Component>& shown, const std::vector<core::Component>& now) {
    geom::Mesh mesh = built.mesh;
    for (std::size_t i = 0; i < now.size() && i < shown.size(); ++i) {
        if (now[i].id == shown[i].id && now[i].hidden && !shown[i].hidden) {
            // Not there in this frame: its triangles and edges drawn down to a point.
            for (const geom::AssemblyPart& part : built.parts) {
                if (part.component != now[i].id || part.vertices == 0) continue;
                const std::size_t first = 3 * part.firstVertex;
                for (std::size_t v = part.firstVertex + 1; v < part.firstVertex + part.vertices && 3 * v + 2 < mesh.positions.size(); ++v) {
                    for (int k = 0; k < 3; ++k) mesh.positions[3 * v + k] = mesh.positions[first + k];
                }
                for (std::size_t e = part.firstEdge; e < part.firstEdge + part.edges && e < mesh.edges.size(); ++e) {
                    for (std::size_t k = 0; k + 2 < mesh.edges[e].size(); k += 3) {
                        for (int c = 0; c < 3; ++c) mesh.edges[e][k + c] = mesh.positions[first + c];
                    }
                }
            }
            continue;
        }
        if (now[i].id != shown[i].id || now[i].placement == shown[i].placement) continue;
        const core::Transform step = now[i].placement * shown[i].placement.inverse();
        for (const geom::AssemblyPart& part : built.parts) {
            if (part.component != now[i].id) continue;
            for (std::size_t v = part.firstVertex; v < part.firstVertex + part.vertices && 3 * v + 2 < mesh.positions.size(); ++v) {
                move(&mesh.positions[3 * v], step, true);
            }
            for (std::size_t e = part.firstEdge; e < part.firstEdge + part.edges && e < mesh.edges.size(); ++e) {
                for (std::size_t k = 0; k + 2 < mesh.edges[e].size(); k += 3) move(&mesh.edges[e][k], step, true);
            }
        }
    }
    return mesh;
}

std::array<float, 9> isometricRotation() {
    // As the view's isometric: turned -45 degrees about Y (up), then 35.264 about X.
    const float a = 0.70710678f, b = 0.40824829f, c = 0.81649658f, d = 0.57735027f;
    return {a, 0.0f, -a, -b, c, -b, d, d, d};
}

Camera fitCamera(const geom::Mesh& mesh, int width, int height, const std::array<float, 9>& rotation, double orbitDegrees, double margin) {
    Camera cam;
    // Turned round the world's vertical (Y) through the model's middle: the rotation times a turn about Y.
    double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
        for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], double(mesh.positions[i + k])), hi[k] = std::max(hi[k], double(mesh.positions[i + k]));
    }
    if (lo[0] > hi[0]) {
        cam.rotation = rotation;
        cam.scale = 1.0f;
        cam.cx = width / 2.0f;
        cam.cy = height / 2.0f;
        return cam;
    }
    const double c[3] = {(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0};
    const double t = orbitDegrees * 3.14159265358979323846 / 180.0, ct = std::cos(t), st = std::sin(t);
    const double rz[9] = {ct, 0, st, 0, 1, 0, -st, 0, ct};
    for (int r = 0; r < 3; ++r) {
        for (int col = 0; col < 3; ++col) {
            double v = 0.0;
            for (int k = 0; k < 3; ++k) v += rotation[r * 3 + k] * rz[k * 3 + col];
            cam.rotation[r * 3 + col] = static_cast<float>(v);
        }
    }
    // The model's box seen this way, its middle in the picture's middle.
    double vlo[2] = {1e300, 1e300}, vhi[2] = {-1e300, -1e300};
    for (int corner = 0; corner < 8; ++corner) {
        const double p[3] = {corner & 1 ? hi[0] : lo[0], corner & 2 ? hi[1] : lo[1], corner & 4 ? hi[2] : lo[2]};
        for (int r = 0; r < 2; ++r) {
            const double v = cam.rotation[r * 3] * (p[0] - c[0]) + cam.rotation[r * 3 + 1] * (p[1] - c[1]) + cam.rotation[r * 3 + 2] * (p[2] - c[2]);
            vlo[r] = std::min(vlo[r], v), vhi[r] = std::max(vhi[r], v);
        }
    }
    const double w = std::max(1e-6, vhi[0] - vlo[0]), h = std::max(1e-6, vhi[1] - vlo[1]);
    cam.scale = static_cast<float>(std::min(width * (1.0 - 2.0 * margin) / w, height * (1.0 - 2.0 * margin) / h));
    // Where the box's middle falls with no shift, moved to the picture's middle.
    const double vc[2] = {cam.rotation[0] * c[0] + cam.rotation[1] * c[1] + cam.rotation[2] * c[2],
                          cam.rotation[3] * c[0] + cam.rotation[4] * c[1] + cam.rotation[5] * c[2]};
    const double mid[2] = {(vlo[0] + vhi[0]) / 2.0, (vlo[1] + vhi[1]) / 2.0};
    cam.cx = static_cast<float>(width / 2.0 - (vc[0] + mid[0]) * cam.scale);
    cam.cy = static_cast<float>(height / 2.0 + (vc[1] + mid[1]) * cam.scale);
    return cam;
}

std::vector<std::uint32_t> renderPicture(const geom::Mesh& mesh, const Camera& camera, int width, int height, const Style& style) {
    Frame frame;
    Camera big = camera;
    big.scale *= 2.0f;
    big.cx *= 2.0f;
    big.cy *= 2.0f;
    Style twice = style;
    twice.edgeWidth = 2;
    frame.reset(2 * width, 2 * height, style.background);
    renderMesh(mesh, big, twice, -1, frame);
    renderEdges(mesh, big, twice, frame);
    std::vector<std::uint32_t> out(static_cast<std::size_t>(width) * height);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            unsigned sum[3] = {0, 0, 0};
            for (int dy = 0; dy < 2; ++dy) {
                for (int dx = 0; dx < 2; ++dx) {
                    const std::uint32_t c = frame.color[static_cast<std::size_t>(2 * y + dy) * frame.width + 2 * x + dx];
                    sum[0] += (c >> 16) & 0xFF, sum[1] += (c >> 8) & 0xFF, sum[2] += c & 0xFF;
                }
            }
            out[static_cast<std::size_t>(y) * width + x] = 0xFF000000u | ((sum[0] / 4) << 16) | ((sum[1] / 4) << 8) | (sum[2] / 4);
        }
    }
    return out;
}

std::unique_ptr<FrameSink> pngSequence(const std::string& folder, const std::string& stem) { return std::make_unique<PngSequence>(folder, stem); }

bool ffmpegAvailable(const std::string& ffmpeg) {
#ifdef _WIN32
    const std::string command = quoted(ffmpeg) + " -version > NUL 2>&1";
#else
    const std::string command = quoted(ffmpeg) + " -version > /dev/null 2>&1";
#endif
    return std::system(command.c_str()) == 0;
}

std::unique_ptr<FrameSink> ffmpegVideo(const std::string& path, int width, int height, double fps, const std::string& ffmpeg) {
    if (!ffmpegAvailable(ffmpeg)) return nullptr;
    const std::string ext = std::filesystem::path(path).extension().string();
    std::string codec = "-c:v libx264 -pix_fmt yuv420p -preset veryfast -crf 20 -movflags +faststart";
    if (ext == ".webm") codec = "-c:v libvpx-vp9 -pix_fmt yuv420p -b:v 0 -crf 32";
    else if (ext == ".gif") codec = "-vf \"split[a][b];[a]palettegen[p];[b][p]paletteuse\"";
    char size[64], rate[32];
    std::snprintf(size, sizeof size, "%dx%d", width, height);
    std::snprintf(rate, sizeof rate, "%g", fps);
#ifdef _WIN32
    const std::string quiet = " > NUL 2>&1";
    const char* mode = "wb";
#else
    const std::string quiet = " > /dev/null 2>&1";
    const char* mode = "w";
#endif
    const std::string command = quoted(ffmpeg) + " -y -loglevel error -f rawvideo -pix_fmt bgra -s " + size + " -r " + rate + " -i - " + codec + " " +
                                quoted(path) + quiet;
    FILE* pipe = CTRL3D_POPEN(command.c_str(), mode);
    if (pipe == nullptr) return nullptr;
    return std::make_unique<FfmpegVideo>(pipe, width, height);
}

void drawText(std::vector<std::uint32_t>& pixels, int width, int height, int x, int y, const std::vector<std::string>& lines, int scale,
              std::uint32_t color) {
    if (lines.empty() || scale < 1) return;
    std::size_t longest = 0;
    for (const std::string& line : lines) longest = std::max(longest, line.size());
    const int pad = 3 * scale, lineH = 10 * scale;
    const int bw = static_cast<int>(longest) * 6 * scale + 2 * pad, bh = static_cast<int>(lines.size()) * lineH + 2 * pad - 3 * scale;
    // The box: the picture lightened.
    for (int yy = std::max(0, y); yy < std::min(height, y + bh); ++yy) {
        for (int xx = std::max(0, x); xx < std::min(width, x + bw); ++xx) {
            std::uint32_t& p = pixels[static_cast<std::size_t>(yy) * width + xx];
            const auto mix = [](std::uint32_t v) { return (v + 3 * 255) / 4; };
            p = 0xFF000000u | (mix((p >> 16) & 0xFF) << 16) | (mix((p >> 8) & 0xFF) << 8) | mix(p & 0xFF);
        }
    }
    for (std::size_t l = 0; l < lines.size(); ++l) {
        int cx = x + pad;
        const int cy = y + pad + static_cast<int>(l) * lineH;
        for (const char ch : lines[l]) {
            if (const std::uint8_t* g = glyph(ch)) {
                for (int col = 0; col < 5; ++col) {
                    for (int row = 0; row < 7; ++row) {
                        if (!((g[col] >> row) & 1)) continue;
                        for (int sy = 0; sy < scale; ++sy) {
                            for (int sx = 0; sx < scale; ++sx) {
                                const int px = cx + col * scale + sx, py = cy + row * scale + sy;
                                if (px >= 0 && py >= 0 && px < width && py < height) pixels[static_cast<std::size_t>(py) * width + px] = color;
                            }
                        }
                    }
                }
            }
            cx += 6 * scale;
        }
    }
}

}  // namespace ctrl3d::view
