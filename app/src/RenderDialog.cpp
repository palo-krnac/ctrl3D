#include "RenderDialog.h"

#include <chrono>

#include <cmath>

#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QPainter>
#include <QPixmap>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

namespace {
// The brightness and softness sliders go by powers of two: a step is as much at either end.
float power(const QSlider* slider) { return std::pow(2.0f, static_cast<float>(slider->value()) / 10.0f); }
}  // namespace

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
    resize(1180, 740);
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
    auto* middle = new QHBoxLayout;
    middle->addWidget(m_picture, 1);
    auto* side = new QVBoxLayout;
    const QSettings settings;
    const auto slider = [&](QFormLayout* form, const QString& label, const char* key, int low, int high, int normal, const QString& tip, const std::function<QString(int)>& say) {
        auto* line = new QHBoxLayout;
        auto* one = new QSlider(Qt::Horizontal, this);
        one->setRange(low, high);
        one->setPageStep(std::max(1, (high - low) / 12));
        one->setValue(std::clamp(settings.value(QStringLiteral("render/") + QLatin1String(key), normal).toInt(), low, high));
        one->setMinimumWidth(120);
        one->setToolTip(tip);
        auto* said = new QLabel(say(one->value()), this);
        said->setMinimumWidth(said->fontMetrics().horizontalAdvance(QStringLiteral("0000 %")));
        said->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        connect(one, &QSlider::valueChanged, this, [this, said, say](int value) {
            said->setText(say(value));
            changed();
        });
        line->addWidget(one, 1);
        line->addWidget(said);
        form->addRow(label, line);
        return one;
    };
    const auto percent = [](int value) { return QStringLiteral("%1 %").arg(qRound(100.0 * std::pow(2.0, value / 10.0))); };
    auto* light = new QGroupBox(tr("Lights"), this);
    auto* lightForm = new QFormLayout(light);
    m_lighting = new QComboBox(this);
    m_lighting->addItem(tr("Studio"), static_cast<int>(ctrl3d::view::Lighting::Studio));
    m_lighting->addItem(tr("Daylight, sunny"), static_cast<int>(ctrl3d::view::Lighting::Daylight));
    m_lighting->addItem(tr("Daylight, overcast"), static_cast<int>(ctrl3d::view::Lighting::Overcast));
    m_lighting->addItem(tr("One lamp from the side"), static_cast<int>(ctrl3d::view::Lighting::Dramatic));
    m_lighting->setCurrentIndex(std::max(0, m_lighting->findData(settings.value(QStringLiteral("render/lighting"), 0).toInt())));
    lightForm->addRow(tr("Lighting:"), m_lighting);
    m_brightness = slider(lightForm, tr("Brightness:"), "brightness", -20, 20, 0, tr("Of all the light together"), percent);
    m_turn = slider(lightForm, tr("Direction:"), "turn", -180, 180, 0, tr("Turns the lamps or the sun about the model"), [](int value) { return QStringLiteral("%1°").arg(value); });
    m_lampHeight = slider(lightForm, tr("Height:"), "height", 0, 90, 0, tr("Of the main lamp or the sun over the floor; at 0 as the lighting has it"), [](int value) { return value == 0 ? tr("auto") : QStringLiteral("%1°").arg(value); });
    m_softness = slider(lightForm, tr("Soft shadows:"), "softness", -20, 25, 0, tr("A larger lamp has softer shadows"), percent);
    auto* usual = new QPushButton(tr("As usual"), this);
    usual->setToolTip(tr("The studio's light as it was at first"));
    connect(usual, &QPushButton::clicked, this, [this] {
        m_lighting->setCurrentIndex(0);
        for (QSlider* each : {m_brightness, m_turn, m_lampHeight, m_softness}) each->setValue(0);
    });
    lightForm->addRow(usual);
    side->addWidget(light);
    auto* back = new QGroupBox(tr("Background"), this);
    auto* backForm = new QFormLayout(back);
    m_backdrop = new QComboBox(this);
    m_backdrop->addItem(tr("Studio"), static_cast<int>(ctrl3d::view::Backdrop::Studio));
    m_backdrop->addItem(tr("One colour"), static_cast<int>(ctrl3d::view::Backdrop::Plain));
    m_backdrop->addItem(tr("Two colours"), static_cast<int>(ctrl3d::view::Backdrop::Gradient));
    m_backdrop->addItem(tr("Sky and ground"), static_cast<int>(ctrl3d::view::Backdrop::Sky));
    m_backdrop->addItem(tr("None, see-through"), static_cast<int>(ctrl3d::view::Backdrop::None));
    m_backdrop->setCurrentIndex(std::max(0, m_backdrop->findData(settings.value(QStringLiteral("render/backdrop"), 0).toInt())));
    backForm->addRow(m_backdrop);
    m_paint[0] = QColor(settings.value(QStringLiteral("render/top"), QStringLiteral("#ffffff")).toString());
    m_paint[1] = QColor(settings.value(QStringLiteral("render/bottom"), QStringLiteral("#c9d2da")).toString());
    const auto shown = [this] {
        const auto what = static_cast<ctrl3d::view::Backdrop>(m_backdrop->currentData().toInt());
        m_colour[0]->setEnabled(what == ctrl3d::view::Backdrop::Plain || what == ctrl3d::view::Backdrop::Gradient);
        m_colour[1]->setEnabled(what == ctrl3d::view::Backdrop::Gradient);
        for (int i = 0; i < 2; ++i) {
            QPixmap patch(40, 16);
            patch.fill(m_colour[i]->isEnabled() ? m_paint[i] : palette().color(QPalette::Window));
            m_colour[i]->setIcon(QIcon(patch));
        }
    };
    const QString names[2] = {tr("Colour, at the top:"), tr("At the bottom:")};
    for (int i = 0; i < 2; ++i) {
        m_colour[i] = new QToolButton(this);
        m_colour[i]->setIconSize(QSize(40, 16));
        connect(m_colour[i], &QToolButton::clicked, this, [this, i, shown] {
            const QColor picked = QColorDialog::getColor(m_paint[i], this, tr("Background"));
            if (!picked.isValid()) return;
            m_paint[i] = picked;
            shown();
            changed();
        });
        backForm->addRow(names[i], m_colour[i]);
    }
    shown();
    side->addWidget(back);
    side->addStretch(1);
    middle->addLayout(side);
    layout->addLayout(middle, 1);
    m_again = new QTimer(this);
    m_again->setSingleShot(true);
    m_again->setInterval(250);
    connect(m_again, &QTimer::timeout, this, &RenderDialog::start);
    connect(m_lighting, &QComboBox::currentIndexChanged, this, &RenderDialog::changed);
    connect(m_backdrop, &QComboBox::currentIndexChanged, this, [this, shown] {
        shown();
        changed();
    });
    connect(m_floor, &QCheckBox::toggled, this, &RenderDialog::changed);
    connect(m_perspective, &QCheckBox::toggled, this, &RenderDialog::changed);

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

void RenderDialog::changed() {
    keep();
    m_again->start();
}

void RenderDialog::keep() const {
    QSettings settings;
    settings.setValue(QStringLiteral("render/lighting"), m_lighting->currentData());
    settings.setValue(QStringLiteral("render/brightness"), m_brightness->value());
    settings.setValue(QStringLiteral("render/turn"), m_turn->value());
    settings.setValue(QStringLiteral("render/height"), m_lampHeight->value());
    settings.setValue(QStringLiteral("render/softness"), m_softness->value());
    settings.setValue(QStringLiteral("render/backdrop"), m_backdrop->currentData());
    settings.setValue(QStringLiteral("render/top"), m_paint[0].name());
    settings.setValue(QStringLiteral("render/bottom"), m_paint[1].name());
}

ctrl3d::view::RenderOptions RenderDialog::chosen() const {
    ctrl3d::view::RenderOptions options;
    options.floor = m_floor->isChecked();
    options.perspective = m_perspective->isChecked();
    options.lighting = static_cast<ctrl3d::view::Lighting>(m_lighting->currentData().toInt());
    options.brightness = power(m_brightness);
    options.lampTurn = static_cast<float>(m_turn->value());
    options.lampHeight = static_cast<float>(m_lampHeight->value());
    options.softness = power(m_softness);
    options.backdrop = static_cast<ctrl3d::view::Backdrop>(m_backdrop->currentData().toInt());
    options.backdropTop = m_paint[0].rgb();
    options.backdropBottom = m_paint[1].rgb();
    return options;
}

void RenderDialog::start() {
    stop();
    QSize size = m_size->currentData().toSize();
    if (!size.isValid() || size.isEmpty()) {
        size = m_windowSize.expandedTo(QSize(320, 200));
    }
    m_again->stop();
    ctrl3d::view::RenderOptions options = chosen();
    options.width = size.width();
    options.height = size.height();
    m_clear = options.backdrop == ctrl3d::view::Backdrop::None;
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
            if (pass == 0 || pass + 1 == wanted || sinceShown >= (pass < 8 ? 1.0 : 3.0) * lastShowing) {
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
        QImage image(reinterpret_cast<const uchar*>(pixels.data()), m_width, m_height,
                     m_clear ? QImage::Format_ARGB32 : QImage::Format_RGB32);
        if (m_clear) {
            // On a chequered ground, as see-through pictures are shown.
            QImage ground(image.size(), QImage::Format_RGB32);
            QPainter painter(&ground);
            const int square = std::max(8, m_height / 45);
            for (int y = 0; y * square < m_height; ++y) {
                for (int x = 0; x * square < m_width; ++x) painter.fillRect(x * square, y * square, square, square, (x + y) % 2 != 0 ? QColor(0xCC, 0xCC, 0xCC) : QColor(Qt::white));
            }
            painter.drawImage(0, 0, image);
            painter.end();
            image = ground;
        }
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
                       m_clear ? QImage::Format_ARGB32 : QImage::Format_RGB32);
    if (image.save(path, "PNG")) {
        setWindowTitle(tr("Photorealistic Render") + QStringLiteral(" – ") + QFileInfo(path).fileName());
    } else {
        setWindowTitle(tr("Photorealistic Render") + QStringLiteral(" – ") + tr("Export failed: %1").arg(path));
    }
}
