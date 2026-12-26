#include <QApplication>
#include <QListWidget>
#include <QTabWidget>
#include <QPushButton>
#include <QTimer>
#include <QTreeWidget>
#include <QWidget>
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
    // The first name of the program: the settings, the library and the caches lie under it.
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

    // The materials' names, on drawings and in lists.
    static const std::map<std::string, const char*> materials = {
        {"steel", QT_TRANSLATE_NOOP("Material", "Steel")},
        {"stainless", QT_TRANSLATE_NOOP("Material", "Stainless steel")},
        {"cast-iron", QT_TRANSLATE_NOOP("Material", "Cast iron")},
        {"aluminium", QT_TRANSLATE_NOOP("Material", "Aluminium")},
        {"brass", QT_TRANSLATE_NOOP("Material", "Brass")},
        {"copper", QT_TRANSLATE_NOOP("Material", "Copper")},
        {"bronze", QT_TRANSLATE_NOOP("Material", "Bronze")},
        {"titanium", QT_TRANSLATE_NOOP("Material", "Titanium")},
        {"abs", QT_TRANSLATE_NOOP("Material", "ABS plastic")},
        {"pla", QT_TRANSLATE_NOOP("Material", "PLA plastic")},
        {"petg", QT_TRANSLATE_NOOP("Material", "PETG plastic")},
        {"nylon", QT_TRANSLATE_NOOP("Material", "Polyamide (PA)")},
        {"pom", QT_TRANSLATE_NOOP("Material", "Polyacetal (POM)")},
        {"rubber", QT_TRANSLATE_NOOP("Material", "Rubber")},
        {"pe", QT_TRANSLATE_NOOP("Material", "Polyethylene (PE)")},
        {"pvc", QT_TRANSLATE_NOOP("Material", "PVC")},
        {"concrete", QT_TRANSLATE_NOOP("Material", "Concrete")},
        {"wood", QT_TRANSLATE_NOOP("Material", "Wood (beech)")},
        {"mineral-wool", QT_TRANSLATE_NOOP("Material", "Mineral wool")},
        {"glass", QT_TRANSLATE_NOOP("Material", "Glass")},
        {"insulating-glass", QT_TRANSLATE_NOOP("Material", "Insulating glass (4-16-4)")},
        {"acrylic", QT_TRANSLATE_NOOP("Material", "Acrylic glass (PMMA)")},
        {"polycarbonate", QT_TRANSLATE_NOOP("Material", "Polycarbonate (PC)")},
        {"elastomer", QT_TRANSLATE_NOOP("Material", "Rubber insulation (elastomer)")},
        {"pu-foam", QT_TRANSLATE_NOOP("Material", "Polyurethane foam (PUR)")},
    };
    ctrl3d::core::nameMaterials([](const std::string& id) {
        const auto found = materials.find(id);
        return found == materials.end() ? std::string() : QCoreApplication::translate("Material", found->second).toStdString();
    });

    Units::set(settings.imperial ? Units::System::Imperial : Units::System::Metric);
    Theme::apply(app, settings.scheme);

    MainWindow window;
    window.resize(1440, 900);
    window.show();
    window.openFiles(QApplication::arguments().mid(1));
    // For the documentation and its tests: CTRL3D_SCREENSHOT=<file.png> saves the windows shown after
    // a moment (the main one, then any dialog as <file>-1.png...) and quits; CTRL3D_SCREENSHOT_RUN
    // names a command (its object name, as in the settings) to run first.
    const QString shot = qEnvironmentVariable("CTRL3D_SCREENSHOT");
    if (!shot.isEmpty()) {
        const QString run = qEnvironmentVariable("CTRL3D_SCREENSHOT_RUN");
        const int row = qEnvironmentVariableIntValue("CTRL3D_SCREENSHOT_TREE");
        const int tab = qEnvironmentVariableIntValue("CTRL3D_SCREENSHOT_TAB");
        QTimer::singleShot(600, &window, [&window, row, tab] {
            for (auto* tree : window.findChildren<QTreeWidget*>()) {
                if (row <= 0 || tree->topLevelItemCount() != 1 || !tree->isVisible()) continue;
                QTreeWidgetItem* top = tree->topLevelItem(0);
                if (row <= top->childCount() && top->child(0)->text(0).contains(QStringLiteral("Plane"))) {
                    tree->setCurrentItem(top->child(row - 1));
                    top->child(row - 1)->setSelected(true);
                }
            }
            if (auto* ribbon = window.findChild<QTabWidget*>(); ribbon != nullptr && tab > 0) ribbon->setCurrentIndex(tab);
        });
        if (!run.isEmpty()) {
            QTimer::singleShot(800, &window, [&window, run] {
                if (auto* action = window.findChild<QAction*>(run)) action->trigger();
            });
        }
        const int page = qEnvironmentVariableIntValue("CTRL3D_SCREENSHOT_PAGE");
        QTimer::singleShot(1600, &window, [page] {
            for (QWidget* w : QApplication::topLevelWidgets()) {
                if (auto* menu = w->findChild<QListWidget*>(QStringLiteral("settingsMenu")); menu != nullptr && page > 0) menu->setCurrentRow(page);
            }
        });
        // CTRL3D_SCREENSHOT_CLICK presses dialogs' buttons by their texts (a|b, a second apart); CTRL3D_SCREENSHOT_DELAY (ms)
        // waits longer before the pictures.
        const QStringList clicks = qEnvironmentVariable("CTRL3D_SCREENSHOT_CLICK").split(QLatin1Char('|'), Qt::SkipEmptyParts);
        for (int k = 0; k < clicks.size(); ++k) {
            QTimer::singleShot(1800 + 1200 * k, &window, [click = clicks[k]] {
                for (QWidget* w : QApplication::topLevelWidgets()) {
                    for (auto* button : w->findChildren<QPushButton*>()) {
                        if (button->isVisible() && button->text().remove(QLatin1Char('&')) == click) {
                            button->click();
                            return;
                        }
                    }
                }
            });
        }
        const int delay = std::max(2500, qEnvironmentVariableIntValue("CTRL3D_SCREENSHOT_DELAY"));
        QTimer::singleShot(delay, &window, [shot] {
            int n = 0;
            for (QWidget* w : QApplication::topLevelWidgets()) {
                if (!w->isVisible()) continue;
                const QString name = n == 0 ? shot : QString(shot).replace(QStringLiteral(".png"), QStringLiteral("-%1.png").arg(n));
                w->grab().save(name);
                ++n;
            }
            QApplication::exit(0);
        });
    }

    return QApplication::exec();
}
