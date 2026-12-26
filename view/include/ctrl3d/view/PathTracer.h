#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "ctrl3d/core/Material.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/view/Raster.h"

// The photorealistic picture: a path tracer. It follows light from the eye
// through the scene, bounce by bounce, so shadows are soft, metal mirrors
// its surroundings and corners darken on their own. Every pass adds one
// sample per pixel and the picture clears up as passes add. No Qt here.
namespace ctrl3d::view {

// How a surface answers light.
struct Surface {
    float r = 0.62f, g = 0.65f, b = 0.69f;  // colour, as on screen (sRGB), 0..1
    float metallic = 0.0f;                  // 1 for bare metal
    float roughness = 0.4f;                 // 0 mirror, 1 matt
    bool clear = false;                     // glass: light goes through and is bent; the colour is its tint
};

// What lights the model.
enum class Lighting {
    Studio,     // a key lamp from above, a weaker one from the other side, one from behind
    Daylight,   // the sun in a blue sky
    Overcast,   // an even light from the whole sky, hardly a shadow
    Dramatic,   // one lamp from the side, the rest dark
};
// What lies behind the model.
enum class Backdrop {
    Studio,     // the light wall and the grey floor of a photo studio
    Plain,      // one colour, with nothing but the shadow on it
    Gradient,   // from one colour at the top to another at the bottom
    Sky,        // the sky over the horizon, open ground under it
    None,       // nothing: the picture is see-through there but for the shadow
};

// The look of a part: the colour it is shown in, and metal, plastic, rubber
// or wood by its material.
Surface surfaceOf(const core::Appearance& appearance);

struct RenderOptions {
    int width = 640;
    int height = 480;
    // Things further away look smaller, as through a lens. Off: parallel,
    // as in the modelling window.
    bool perspective = true;
    float fieldOfView = 0.5f;  // radians, top to bottom
    // A floor under the model that catches its shadow.
    bool floor = true;
    std::array<float, 3> up = {0.0f, 1.0f, 0.0f};  // which way is up for the floor and the lights
    Lighting lighting = Lighting::Studio;
    float brightness = 1.0f;     // of all the light
    float lampTurn = 0.0f;       // of the lamps or the sun about the model, degrees
    float lampHeight = 0.0f;     // of the main lamp or the sun over the floor, degrees; 0: as the lighting has it
    float softness = 1.0f;       // how large the main lamp looks, 1 as it is: a larger one has softer shadows
    Backdrop backdrop = Backdrop::Studio;
    std::uint32_t backdropTop = 0xFFFFFFFFu, backdropBottom = 0xFFC9D2DAu;  // 0xFFRRGGBB, as on screen; Plain: the first
    unsigned threads = 0;                          // 0: as many as the computer has
    std::uint32_t seed = 1;
};

class PathTracer {
public:
    // 'camera' frames the model as the modelling window does, for a picture
    // 'options.width' by 'options.height' pixels. Faces with a colour of
    // their own in the mesh keep it; the rest look like 'body'.
    PathTracer(const geom::Mesh& mesh, const Surface& body, const Camera& camera,
               const RenderOptions& options);
    ~PathTracer();
    PathTracer(const PathTracer&) = delete;
    PathTracer& operator=(const PathTracer&) = delete;

    // One more sample for every pixel. False when cancel() cut it short:
    // the picture is then of no use and the tracer is to be thrown away.
    bool renderPass();
    // Makes a pass that is running in another thread return within a few
    // rows instead of at its end, which at a large size may be a long way off.
    void cancel();
    int passes() const;

    int width() const;
    int height() const;
    // The picture so far as 0xFFRRGGBB, row by row from the top. With Backdrop::None the first
    // byte says how much is there (0 nothing, 255 all of it).
    std::vector<std::uint32_t> image() const;
    // The same with the grain of the first passes smoothed away: light is
    // averaged between neighbouring pixels that lie on the same surface
    // (alike in direction, place and colour), never across an edge. The
    // more passes there are, the less it smooths, so a finished picture is
    // left as it is. A few passes then show what took hundreds without.
    std::vector<std::uint32_t> smoothImage() const;

    // Where a ray meets the model (not the floor): true and the distance.
    bool hit(const std::array<float, 3>& origin, const std::array<float, 3>& direction,
             float& distance) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

// A camera that looks at the model from the front, right and above and fits
// it into a picture of the given size.
Camera isometricCamera(const geom::Mesh& mesh, int width, int height);

// Writes 0xFFRRGGBB pixels as a PNG file (UTF-8 path), not compressed; 'clear': with the first
// byte as how much is there.
bool writePng(const std::vector<std::uint32_t>& pixels, int width, int height, const std::string& path, bool clear = false);
// A 16-bit grey PNG (a depth picture, mm).
bool writePng16(const std::vector<std::uint16_t>& values, int width, int height, const std::string& path);

}  // namespace ctrl3d::view
