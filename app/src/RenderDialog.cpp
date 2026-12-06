#include "RenderDialog.h"

#include <chrono>

#include <QCheckBox>
#include <QComboBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QPixmap>
#include <QProgressBar>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

RenderDialog::RenderDialog(ctrl3d::geom::Mesh mesh, ctrl3d::view::Surface surface,
                           std::function<ctrl3d::view::Camera(int, int)> cameraFor, QSize windowSize,
                           QString suggestedPath, QWidget* parent)
    : QDialog(parent),
      m_mesh(std::move(mesh)),
      m_surface(surface),
      m_cameraFor(std::move(cameraFor)),
      m_windowSize(windowSize),
      m_suggestedPath(std::move(suggestedPath)) {
    setWindowTitle(tr("Photorealistic Render"));
    resize(980, 720);
    auto* layout = new QVBoxLayout(this);

    auto* options = new QHBoxLayout;
    options->addWidget(new QLabel(tr("Quality:"), this));
    m_quality = new QComboBox(this);
    m_quality->addItem(tr("Preview (16 samples)"), 16);
    m_quality->addItem(tr("Good (64 samples)"), 64);
    m_quality->addItem(tr("High (256 samples)"), 256);
    m_quality->addItem(tr("Best (1024 samples)"), 1024);
    m_quality->setCurrentIndex(1);
    options->addWidget(m_quality);
    options->addWidget(new QLabel(tr("Size:"), this));
    m_size = new QComboBox(this);
    m_size->addItem(tr("As the window"), QSize());
    m_size->addItem(QStringLiteral("1280 × 720"), QSize(1280, 720));
    m_size->addItem(QStringLiteral("1920 × 1080"), QSize(1920, 1080));
    m_size->addItem(QStringLiteral("3840 × 2160"), QSize(3840, 2160));
    options->addWidget(m_size);
    m_floor = new QCheckBox(tr("Floor with shadow"), this);
    m_floor->setChecked(true);
    options->addWidget(m_floor);
    m_perspective = new QCheckBox(tr("Perspective"), this);
    m_perspective->setChecked(true);
    options->addWidget(m_perspective);
    m_smooth = new QCheckBox(tr("Smooth grain"), this);
    m_smooth->setToolTip(tr("Averages the light between neighbouring pixels of the same surface, so that a few "
                            "passes already give a clean picture; the more passes, the less it smooths"));
    m_smooth->setChecked(true);
    options->addWidget(m_smooth);
    options->addStretch(1);
    layout->addLayout(options);

    m_picture = new QLabel(this);
    m_picture->setAlignment(Qt::AlignCenter);
    m_picture->setMinimumSize(320, 200);
    m_picture->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    layout->addWidget(m_picture, 1);

    auto* bottom = new QHBoxLayout;
    m_progress = new QProgressBar(this);
    m_progress->setFormat(tr("%v of %m samples"));
    bottom->addWidget(m_progress, 1);
    m_render = new QPushButton(tr("Render"), this);
    m_render->setDefault(true);
    bottom->addWidget(m_render);
    m_save = new QPushButton(tr("Save PNG…"), this);
    m_save->setEnabled(false);
    bottom->addWidget(m_save);
    auto* close = new QPushButton(tr("Close"), this);
    bottom->addWidget(close);
    layout->addLayout(bottom);

    m_timer = new QTimer(this);
    m_timer->setInterval(150);
    connect(m_timer, &QTimer::timeout, this, &RenderDialog::refresh);
    connect(m_render, &QPushButton::clicked, this, [this] {
        if (m_running.load()) {
            stop();
            refresh();
        } else {
            start();
        }
    });
    connect(m_save, &QPushButton::clicked, this, &RenderDialog::save);
    connect(close, &QPushButton::clicked, this, &QDialog::accept);
    start();
}

RenderDialog::~RenderDialog() { stop(); }

void RenderDialog::start() {
    stop();
    QSize size = m_size->currentData().toSize();
    if (!size.isValid() || size.isEmpty()) {
        size = m_windowSize.expandedTo(QSize(320, 200));
    }
    ctrl3d::view::RenderOptions options;
    options.width = size.width();
    options.height = size.height();
    options.floor = m_floor->isChecked();
    options.perspective = m_perspective->isChecked();
    m_width = options.width;
    m_height = options.height;
    m_wanted = m_quality->currentData().toInt();
    // Every core but one works on the picture; the one left keeps this
    // window answering.
    const unsigned cores = std::max(1u, std::thread::hardware_concurrency());
    options.threads = cores > 2 ? cores - 1 : cores;
    const ctrl3d::view::Camera camera = m_cameraFor(options.width, options.height);
    m_tracer.reset();
    {
        const std::lock_guard<std::mutex> lock(m_mutex);
        m_pixels.clear();
        m_done = 0;
        m_pictureVersion = 0;
    }
    m_shown = -1;
    m_shownVersion = 0;
    m_progress->setRange(0, m_wanted);
    m_progress->setValue(0);
    m_render->setText(tr("Stop"));
    m_stop.store(false);
    m_running.store(true);
    m_worker = std::thread([this, options, camera, wanted = m_wanted, smooth = m_smooth->isChecked()] {
        // Sorting a large model into its tree of boxes takes a while too:
        // it is done here, not in the window's own thread.
        {
            auto tracer = std::make_unique<ctrl3d::view::PathTracer>(m_mesh, m_surface, camera, options);
            const std::lock_guard<std::mutex> lock(m_mutex);
            m_tracer = std::move(tracer);
        }
        using Clock = std::chrono::steady_clock;
        double sinceShown = 0.0, lastShowing = 0.0;  // seconds
        for (int pass = 0; pass < wanted && !m_stop.load(); ++pass) {
            const Clock::time_point began = Clock::now();
            if (!m_tracer->renderPass()) {
                break;  // stopped in the middle: the picture of the pass before stays
            }
            sinceShown += std::chrono::duration<double>(Clock::now() - began).count();
            // Making the picture to show costs time as well, at a large size
            // as much as a pass: it is made when the passes since the last
            // one took a few times longer than it does, and at the end.
            std::vector<std::uint32_t> picture;
            if (pass == 0 || pass + 1 == wanted || sinceShown >= 3.0 * lastShowing) {
                const Clock::time_point showing = Clock::now();
                picture = smooth ? m_tracer->smoothImage() : m_tracer->image();
                lastShowing = std::chrono::duration<double>(Clock::now() - showing).count();
                sinceShown = 0.0;
            }
            const std::lock_guard<std::mutex> lock(m_mutex);
            if (!picture.empty()) {
                m_pixels = std::move(picture);
                ++m_pictureVersion;
            }
            m_done = pass + 1;
        }
        m_running.store(false);
    });
    m_timer->start();
}

void RenderDialog::stop() {
    m_stop.store(true);
    {
        // A pass at a large size may take long: it is cut short. (The tracer
        // is made by the worker, so it may not be there yet.)
        const std::lock_guard<std::mutex> lock(m_mutex);
        if (m_tracer) {
            m_tracer->cancel();
        }
    }
    if (m_worker.joinable()) {
        m_worker.join();
    }
    m_running.store(false);
    m_timer->stop();
    if (m_render != nullptr) {
        m_render->setText(tr("Render"));
    }
}

void RenderDialog::refresh() {
    std::vector<std::uint32_t> pixels;
    int done = 0, version = 0;
    {
        const std::lock_guard<std::mutex> lock(m_mutex);
        done = m_done;
        version = m_pictureVersion;
        if (version != m_shownVersion) {
            pixels = m_pixels;
        }
    }
    // Before the first pass the model is sorted for the rays, which takes
    // a while when it is large.
    m_progress->setFormat(done == 0 && m_running.load() ? tr("Preparing the model…") : tr("%v of %m samples"));
    m_progress->setValue(done);
    if (version != m_shownVersion && !pixels.empty()) {
        m_shownVersion = version;
        m_shown = done;
        const QImage image(reinterpret_cast<const uchar*>(pixels.data()), m_width, m_height,
                           QImage::Format_RGB32);
        m_picture->setPixmap(QPixmap::fromImage(image).scaled(m_picture->size(), Qt::KeepAspectRatio,
                                                               Qt::SmoothTransformation));
        m_progress->setValue(done);
        m_save->setEnabled(true);
    }
    if (!m_running.load() && version == m_shownVersion) {
        if (m_worker.joinable()) {
            m_worker.join();
        }
        m_timer->stop();
        m_render->setText(tr("Render"));
    }
}

void RenderDialog::save() {
    std::vector<std::uint32_t> pixels;
    {
        const std::lock_guard<std::mutex> lock(m_mutex);
        pixels = m_pixels;
    }
    if (pixels.empty()) {
        return;
    }
    QString path = QFileDialog::getSaveFileName(this, tr("Save Render"), m_suggestedPath + QStringLiteral(".png"),
                                                tr("PNG (*.png)"));
    if (path.isEmpty()) {
        return;
    }
    if (QFileInfo(path).suffix().isEmpty()) {
        path += QStringLiteral(".png");
    }
    const QImage image(reinterpret_cast<const uchar*>(pixels.data()), m_width, m_height,
                       QImage::Format_RGB32);
    if (image.save(path, "PNG")) {
        setWindowTitle(tr("Photorealistic Render") + QStringLiteral(" – ") + QFileInfo(path).fileName());
    } else {
        setWindowTitle(tr("Photorealistic Render") + QStringLiteral(" – ") + tr("Export failed: %1").arg(path));
    }
}
