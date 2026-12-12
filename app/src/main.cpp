#include <QApplication>
#include <QLibraryInfo>
#include <QTranslator>
#include <QSurfaceFormat>

#include "MainWindow.h"
#include "Settings.h"
#include "Theme.h"
#include "Translator.h"
#include "Units.h"

#ifdef _WIN32
// On a laptop with two graphics cards Windows starts a program on the weak
// one built into the processor unless the program asks for the other. These
// two names, exported from the program, are how the NVIDIA and AMD drivers
// are asked for the fast card.
extern "C" {
__declspec(dllexport) unsigned long NvOptimusEnablement = 0x00000001;
__declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;
}
#endif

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

    // The window is written in English; any other language comes from a table.
    const Settings settings = Settings::load();
    const QString language = TableTranslator::resolve(settings.language);
    TableTranslator translator;
    if (translator.loadLanguage(language)) {
        QApplication::installTranslator(&translator);
    }
    // Qt's own texts (OK, Cancel, the file dialogs), where they are installed.
    QTranslator qtTexts;
    if (qtTexts.load(QStringLiteral("qtbase_") + language,
                     QLibraryInfo::path(QLibraryInfo::TranslationsPath))) {
        QApplication::installTranslator(&qtTexts);
    }

    Units::set(settings.imperial ? Units::System::Imperial : Units::System::Metric);
    Theme::apply(app, settings.scheme);

    MainWindow window;
    window.resize(1440, 900);
    window.show();
    window.openFiles(QApplication::arguments().mid(1));

    return QApplication::exec();
}
