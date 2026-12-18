// Video writers: Media Foundation (Windows) or ffmpeg for MP4, JPEG frames in AVI, PNG pictures.
#include "VideoWriter.h"

#include <QBuffer>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QStandardPaths>

#include <cstring>
#include <vector>

#include "ctrl3d/view/Video.h"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#endif

namespace {

class PngWriter final : public VideoWriter {
public:
    explicit PngWriter(QString folder) : m_folder(std::move(folder)) { QDir().mkpath(m_folder); }
    bool add(const QImage& frame) override {
        const QString path = QDir(m_folder).filePath(QStringLiteral("frame_%1.png").arg(++m_count, 5, 10, QLatin1Char('0')));
        if (!frame.save(path, "PNG")) {
            m_error = QStringLiteral("cannot write %1").arg(path);
            return false;
        }
        return true;
    }
    bool finish() override { return m_count > 0; }

private:
    QString m_folder;
    int m_count = 0;
};

// AVI (RIFF) with one JPEG picture per frame: Motion JPEG.
class AviWriter final : public VideoWriter {
public:
    AviWriter(const QString& path, int width, int height, double fps) : m_file(path), m_width(width), m_height(height), m_fps(fps) {}
    bool start() {
        if (!m_file.open(QIODevice::WriteOnly)) {
            m_error = m_file.errorString();
            return false;
        }
        const quint32 rate = static_cast<quint32>(m_fps * 1000.0 + 0.5);
        tag("RIFF");
        u32(0);  // filled in at the end
        tag("AVI ");
        tag("LIST");
        u32(4 + 8 + 56 + 8 + 4 + 8 + 56 + 8 + 40);
        tag("hdrl");
        tag("avih");
        u32(56);
        u32(static_cast<quint32>(1e6 / m_fps));  // microseconds per frame
        u32(0);
        u32(0);
        u32(0x10);  // has an index
        m_framesAt[0] = m_file.pos();
        u32(0);  // frames
        u32(0);
        u32(1);  // streams
        u32(0);
        u32(static_cast<quint32>(m_width));
        u32(static_cast<quint32>(m_height));
        for (int i = 0; i < 4; ++i) u32(0);
        tag("LIST");
        u32(4 + 8 + 56 + 8 + 40);
        tag("strl");
        tag("strh");
        u32(56);
        tag("vids");
        tag("MJPG");
        u32(0);
        u32(0);  // priority, language
        u32(0);
        u32(1000);  // scale
        u32(rate);  // rate: frames per 1000 s / 1000
        u32(0);
        m_framesAt[1] = m_file.pos();
        u32(0);  // length
        u32(0);
        u32(0xFFFFFFFF);  // quality
        u32(0);
        u16(0);
        u16(0);
        u16(static_cast<quint16>(m_width));
        u16(static_cast<quint16>(m_height));
        tag("strf");
        u32(40);
        u32(40);
        u32(static_cast<quint32>(m_width));
        u32(static_cast<quint32>(m_height));
        u16(1);
        u16(24);
        tag("MJPG");
        u32(static_cast<quint32>(m_width * m_height * 3));
        u32(0);
        u32(0);
        u32(0);
        u32(0);
        tag("LIST");
        m_moviSize = m_file.pos();
        u32(0);
        m_movi = m_file.pos();
        tag("movi");
        return true;
    }
    bool add(const QImage& frame) override {
        QByteArray jpeg;
        QBuffer buffer(&jpeg);
        buffer.open(QIODevice::WriteOnly);
        if (!frame.convertToFormat(QImage::Format_RGB888).save(&buffer, "JPG", 92)) {
            m_error = QStringLiteral("cannot make a JPEG picture");
            return false;
        }
        if (jpeg.size() % 2) jpeg.append('\0');
        m_index.push_back({static_cast<quint32>(m_file.pos() - m_movi), static_cast<quint32>(jpeg.size())});
        tag("00dc");
        u32(static_cast<quint32>(jpeg.size()));
        m_file.write(jpeg);
        return m_file.error() == QFileDevice::NoError;
    }
    bool finish() override {
        const qint64 moviEnd = m_file.pos();
        tag("idx1");
        u32(static_cast<quint32>(m_index.size() * 16));
        for (const auto& [offset, size] : m_index) {
            tag("00dc");
            u32(0x10);  // a key frame
            u32(offset);
            u32(size);
        }
        const qint64 end = m_file.pos();
        m_file.seek(4);
        u32(static_cast<quint32>(end - 8));
        m_file.seek(m_moviSize);
        u32(static_cast<quint32>(moviEnd - m_movi));
        for (const qint64 at : m_framesAt) {
            m_file.seek(at);
            u32(static_cast<quint32>(m_index.size()));
        }
        m_file.close();
        return !m_index.empty();
    }

private:
    void tag(const char* t) { m_file.write(t, 4); }
    void u32(quint32 v) {
        const char b[4] = {char(v & 0xFF), char((v >> 8) & 0xFF), char((v >> 16) & 0xFF), char((v >> 24) & 0xFF)};
        m_file.write(b, 4);
    }
    void u16(quint16 v) {
        const char b[2] = {char(v & 0xFF), char((v >> 8) & 0xFF)};
        m_file.write(b, 2);
    }
    QFile m_file;
    int m_width, m_height;
    double m_fps;
    qint64 m_framesAt[2] = {0, 0};
    qint64 m_moviSize = 0, m_movi = 0;
    std::vector<std::pair<quint32, quint32>> m_index;
};

// ffmpeg, where it is installed.
class FfmpegWriter final : public VideoWriter {
public:
    explicit FfmpegWriter(std::unique_ptr<ctrl3d::view::FrameSink> sink) : m_sink(std::move(sink)) {}
    bool add(const QImage& frame) override {
        const QImage argb = frame.convertToFormat(QImage::Format_ARGB32);
        std::vector<std::uint32_t> pixels(static_cast<std::size_t>(argb.width()) * argb.height());
        for (int y = 0; y < argb.height(); ++y) {
            std::memcpy(&pixels[static_cast<std::size_t>(y) * argb.width()], argb.constScanLine(y), static_cast<std::size_t>(argb.width()) * 4);
        }
        if (!m_sink->add(pixels, argb.width(), argb.height())) {
            m_error = QString::fromStdString(m_sink->error());
            return false;
        }
        return true;
    }
    bool finish() override {
        if (!m_sink->finish()) {
            m_error = QString::fromStdString(m_sink->error());
            return false;
        }
        return true;
    }

private:
    std::unique_ptr<ctrl3d::view::FrameSink> m_sink;
};

#ifdef _WIN32
template <class T>
void release(T*& p) {
    if (p != nullptr) p->Release();
    p = nullptr;
}

// Windows' own H.264 encoder through Media Foundation's sink writer.
class MediaFoundationWriter final : public VideoWriter {
public:
    MediaFoundationWriter(int width, int height, double fps) : m_width(width), m_height(height), m_fps(fps) {}
    ~MediaFoundationWriter() override {
        release(m_writer);
        if (m_started) MFShutdown();
    }
    bool start(const QString& path) {
        CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);  // Qt has it already; a second call is harmless
        if (FAILED(MFStartup(MF_VERSION))) return fail("Media Foundation is not available");
        m_started = true;
        if (FAILED(MFCreateSinkWriterFromURL(reinterpret_cast<LPCWSTR>(QDir::toNativeSeparators(path).utf16()), nullptr, nullptr, &m_writer))) {
            return fail("cannot create the MP4 file");
        }
        const UINT32 num = static_cast<UINT32>(m_fps * 1000.0 + 0.5), den = 1000;
        IMFMediaType* out = nullptr;
        IMFMediaType* in = nullptr;
        bool ok = SUCCEEDED(MFCreateMediaType(&out)) && SUCCEEDED(out->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video)) &&
                  SUCCEEDED(out->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_H264)) &&
                  SUCCEEDED(out->SetUINT32(MF_MT_AVG_BITRATE, static_cast<UINT32>((std::min)(40e6, m_width * m_height * m_fps * 0.15)))) &&
                  SUCCEEDED(out->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive)) &&
                  SUCCEEDED(MFSetAttributeSize(out, MF_MT_FRAME_SIZE, m_width, m_height)) &&
                  SUCCEEDED(MFSetAttributeRatio(out, MF_MT_FRAME_RATE, num, den)) &&
                  SUCCEEDED(MFSetAttributeRatio(out, MF_MT_PIXEL_ASPECT_RATIO, 1, 1)) && SUCCEEDED(m_writer->AddStream(out, &m_stream));
        ok = ok && SUCCEEDED(MFCreateMediaType(&in)) && SUCCEEDED(in->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video)) &&
             SUCCEEDED(in->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_RGB32)) &&
             SUCCEEDED(in->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive)) &&
             SUCCEEDED(MFSetAttributeSize(in, MF_MT_FRAME_SIZE, m_width, m_height)) && SUCCEEDED(MFSetAttributeRatio(in, MF_MT_FRAME_RATE, num, den)) &&
             SUCCEEDED(MFSetAttributeRatio(in, MF_MT_PIXEL_ASPECT_RATIO, 1, 1)) && SUCCEEDED(m_writer->SetInputMediaType(m_stream, in, nullptr)) &&
             SUCCEEDED(m_writer->BeginWriting());
        release(out);
        release(in);
        if (!ok) return fail("the H.264 encoder cannot take this size");
        return true;
    }
    bool add(const QImage& frame) override {
        const QImage rgb = frame.convertToFormat(QImage::Format_RGB32);
        const DWORD stride = static_cast<DWORD>(m_width * 4), bytes = stride * static_cast<DWORD>(m_height);
        IMFMediaBuffer* buffer = nullptr;
        IMFSample* sample = nullptr;
        BYTE* data = nullptr;
        bool ok = SUCCEEDED(MFCreateMemoryBuffer(bytes, &buffer)) && SUCCEEDED(buffer->Lock(&data, nullptr, nullptr));
        if (ok) {
            // RGB32 goes bottom row first.
            for (int y = 0; y < m_height; ++y) std::memcpy(data + static_cast<std::size_t>(m_height - 1 - y) * stride, rgb.constScanLine(y), stride);
            buffer->Unlock();
        }
        const LONGLONG duration = static_cast<LONGLONG>(1e7 / m_fps);
        ok = ok && SUCCEEDED(buffer->SetCurrentLength(bytes)) && SUCCEEDED(MFCreateSample(&sample)) && SUCCEEDED(sample->AddBuffer(buffer)) &&
             SUCCEEDED(sample->SetSampleTime(static_cast<LONGLONG>(m_frames * 1e7 / m_fps))) && SUCCEEDED(sample->SetSampleDuration(duration)) &&
             SUCCEEDED(m_writer->WriteSample(m_stream, sample));
        release(sample);
        release(buffer);
        ++m_frames;
        return ok || fail("the encoder did not take a frame");
    }
    bool finish() override {
        const bool ok = m_writer != nullptr && SUCCEEDED(m_writer->Finalize());
        release(m_writer);
        return ok || fail("the MP4 file could not be finished");
    }

private:
    bool fail(const char* why) {
        m_error = QString::fromLatin1(why);
        return false;
    }
    int m_width, m_height;
    double m_fps;
    bool m_started = false;
    IMFSinkWriter* m_writer = nullptr;
    DWORD m_stream = 0;
    long long m_frames = 0;
};
#endif

QString ffmpegPath() {
    const QString found = QStandardPaths::findExecutable(QStringLiteral("ffmpeg"));
    return found;
}

}  // namespace

bool VideoWriter::canWriteMp4() {
#ifdef _WIN32
    return true;
#else
    return !ffmpegPath().isEmpty();
#endif
}

std::unique_ptr<VideoWriter> VideoWriter::open(const QString& path, int width, int height, double fps, QString* error) {
    const QString ext = QFileInfo(path).suffix().toLower();
    if (ext == QLatin1String("avi")) {
        auto writer = std::make_unique<AviWriter>(path, width, height, fps);
        if (!writer->start()) {
            if (error) *error = writer->error();
            return nullptr;
        }
        return writer;
    }
    if (ext == QLatin1String("mp4")) {
#ifdef _WIN32
        auto writer = std::make_unique<MediaFoundationWriter>(width, height, fps);
        if (writer->start(path)) return writer;
        if (error) *error = writer->error();
#endif
        const QString ffmpeg = ffmpegPath();
        if (!ffmpeg.isEmpty()) {
            if (auto sink = ctrl3d::view::ffmpegVideo(path.toStdString(), width, height, fps, ffmpeg.toStdString())) {
                return std::make_unique<FfmpegWriter>(std::move(sink));
            }
        }
        if (error && error->isEmpty()) *error = QStringLiteral("MP4 needs ffmpeg on this computer: choose AVI instead");
        return nullptr;
    }
    return std::make_unique<PngWriter>(path);
}
