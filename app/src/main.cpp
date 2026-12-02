#include <QApplication>

#include "MainWindow.h"
#include "Theme.h"

int main(int argc, char* argv[]) {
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
