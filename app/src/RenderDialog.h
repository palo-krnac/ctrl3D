#pragma once

#include <QColor>
#include <QDialog>

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "ctrl3d/view/PathTracer.h"

class QCheckBox;
class QComboBox;
class QLabel;
class QProgressBar;
class QPushButton;
class QSlider;
class QToolButton;
class QTimer;

// The photorealistic picture of the model. It renders in the background,
// pass after pass, and shows the picture clearing up; the window stays free.
class RenderDialog : public QDialog {
    Q_OBJECT

public:
    // 'cameraFor' gives the camera that frames the model, as the modelling
    // window shows it, for a picture of the given size.
    RenderDialog(ctrl3d::geom::Mesh mesh, ctrl3d::view::Surface surface,
                 std::function<ctrl3d::view::Camera(int, int)> cameraFor, QSize windowSize,
                 QString suggestedPath, QWidget* parent = nullptr);
    ~RenderDialog() override;

private:
    void start();
    void stop();
    void refresh();
    void save();
    void changed();              // a light or the background: the picture is made anew in a moment
    void keep() const;           // the choices, for the next time
    ctrl3d::view::RenderOptions chosen() const;

    ctrl3d::geom::Mesh m_mesh;
    ctrl3d::view::Surface m_surface;
    std::function<ctrl3d::view::Camera(int, int)> m_cameraFor;
    QSize m_windowSize;
    QString m_suggestedPath;

    QComboBox* m_quality = nullptr;
    QComboBox* m_size = nullptr;
    QCheckBox* m_floor = nullptr;
    QCheckBox* m_perspective = nullptr;
    QCheckBox* m_smooth = nullptr;
    QComboBox* m_lighting = nullptr;
    QSlider *m_brightness = nullptr, *m_turn = nullptr, *m_lampHeight = nullptr, *m_softness = nullptr;
    QComboBox* m_backdrop = nullptr;
    QToolButton* m_colour[2] = {};
    QColor m_paint[2];
    QTimer* m_again = nullptr;
    bool m_clear = false;        // the picture on show has nothing behind the model
    QLabel* m_picture = nullptr;
    QProgressBar* m_progress = nullptr;
    QPushButton* m_render = nullptr;
    QPushButton* m_save = nullptr;
    QTimer* m_timer = nullptr;

    std::unique_ptr<ctrl3d::view::PathTracer> m_tracer;
    std::thread m_worker;
    std::atomic<bool> m_stop{false};
    std::atomic<bool> m_running{false};
    std::mutex m_mutex;                 // guards the three below
    std::vector<std::uint32_t> m_pixels;
    int m_done = 0;
    int m_shown = -1;
    int m_pictureVersion = 0;  // goes up with every picture the worker makes
    int m_shownVersion = 0;
    int m_wanted = 0;
    int m_width = 0;
    int m_height = 0;
};
