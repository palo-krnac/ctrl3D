#include <QApplication>
#include <QSurfaceFormat>

#include "MainWindow.h"
#include "Theme.h"

int main(int argc, char* argv[]) {
    // The 3D view draws with OpenGL: a depth buffer and smoothed edges.
    QSurfaceFormat format;
    format.setDepthBufferSize(24);
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);
    QApplication::setApplicationName("ctrl3D");
    QApplication::setOrganizationName("ctrl32");
    QApplication::setApplicationVersion(CTRL3D_VERSION);

    Theme::apply(app, Theme::Mode::Light);

    MainWindow window;
    window.resize(1440, 900);
    window.show();

    return QApplication::exec();
}
