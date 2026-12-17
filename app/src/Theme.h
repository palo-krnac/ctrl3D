#pragma once

#include <QColor>
#include <QString>
#include <QStringList>

class QApplication;

// Colour schemes of the window. Icons stay monochrome in every one of them;
// the two plain schemes use no accent colour at all and show the active tool
// by inversion, the others mark what is active or selected with one accent.
class Theme {
public:
    enum class Mode { Light, Dark };

    // Scheme ids as they are stored in the settings, and their names for display.
    static QStringList schemeIds();
    static QString schemeName(const QString& id);

    // Applies a scheme; an unknown id gives the first one.
    static void apply(QApplication& app, const QString& schemeId);
    // Whether the active scheme is a dark or a light one.
    static Mode mode();

    static QColor background();   // window and viewport background
    static QColor panel();        // ribbon, tree and side panels
    static QColor foreground();   // text and icon strokes
    static QColor border();
    static QColor disabled();
    static QColor accent();       // what is active or selected
    static QColor accentText();   // text on the accent
    static QColor active();       // a checked tool's icon and frame: orange
};
