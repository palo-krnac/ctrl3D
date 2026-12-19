#pragma once

// Pictures of an assembly in motion and the video made of them: the assembly's mesh with its
// components moved to where a frame has them, drawn by the software renderer at any size (smoothed
// by drawing at twice the size), a camera that stays or goes round the model; the frames written as
// PNG pictures or, through ffmpeg when it is installed, as an MP4 video (H.264).

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/view/Raster.h"

namespace ctrl3d::view {

// The assembly's mesh (built with its components at 'shown') with them moved to 'now'.
// The faces of some components given one colour (a sensor that is on).
void tintParts(geom::Mesh& mesh, const geom::AssemblyResult& built, const std::vector<core::ComponentId>& components, std::uint32_t color);
geom::Mesh posedMesh(const geom::AssemblyResult& built, const std::vector<core::Component>& shown,
                     const std::vector<core::Component>& now);

// A camera that shows the whole of 'mesh' in a picture of width x height, looking along 'rotation'
// (row-major, world to view), turned 'orbitDegrees' round the vertical (the world's Y axis) through
// the model's middle.
Camera fitCamera(const geom::Mesh& mesh, int width, int height, const std::array<float, 9>& rotation, double orbitDegrees = 0.0,
                 double margin = 0.08);
std::array<float, 9> isometricRotation();

// The picture: shaded faces and edges, 0xAARRGGBB, drawn at twice the size and halved.
std::vector<std::uint32_t> renderPicture(const geom::Mesh& mesh, const Camera& camera, int width, int height, const Style& style);

// Lines of text over a picture, in a plain 5 x 7 font 'scale' times its size (capitals, digits and
// . , - + : / = % ( ) _), on a light box, from its top left corner.
void drawText(std::vector<std::uint32_t>& pixels, int width, int height, int x, int y, const std::vector<std::string>& lines, int scale = 2,
              std::uint32_t color = 0xFF202326);

// Where the frames go.
class FrameSink {
public:
    virtual ~FrameSink() = default;
    virtual bool add(const std::vector<std::uint32_t>& pixels, int width, int height) = 0;  // 0xAARRGGBB rows, top first
    virtual bool finish() = 0;
    virtual std::string error() const { return m_error; }

protected:
    std::string m_error;
};
// frame_00001.png... in 'folder'.
std::unique_ptr<FrameSink> pngSequence(const std::string& folder, const std::string& stem = "frame");
// ffmpeg (on the PATH, or 'ffmpeg' given) writing 'path': .mp4 H.264 (yuv420p), .webm, .gif...;
// null when it cannot be started.
std::unique_ptr<FrameSink> ffmpegVideo(const std::string& path, int width, int height, double fps, const std::string& ffmpeg = "ffmpeg");
// Whether ffmpeg can be run.
bool ffmpegAvailable(const std::string& ffmpeg = "ffmpeg");

}  // namespace ctrl3d::view
