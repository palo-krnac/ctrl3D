#pragma once

// Writing a video from pictures: MP4 (H.264) through Windows' own Media Foundation or ffmpeg, AVI
// with each frame a JPEG picture (plays anywhere, needs nothing installed), or PNG pictures.

#include <QImage>
#include <QString>

#include <memory>

class VideoWriter {
public:
    virtual ~VideoWriter() = default;
    virtual bool add(const QImage& frame) = 0;
    virtual bool finish() = 0;
    QString error() const { return m_error; }

    // A writer for 'path' by its ending: .mp4, .avi, or a folder for PNG pictures. Null, with
    // 'error' set, when it cannot be written that way.
    static std::unique_ptr<VideoWriter> open(const QString& path, int width, int height, double fps, QString* error);
    // Whether this computer can write MP4.
    static bool canWriteMp4();

protected:
    QString m_error;
};
