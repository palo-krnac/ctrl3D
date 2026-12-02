#pragma once

#include <QColor>

class QApplication;

// Monochrome theme: black, white and greys only. No accent colour.
// The active tool is shown by inversion, not by colour.
class Theme {
public:
    enum class Mode { Light, Dark };

    static void apply(QApplication& app, Mode mode);
    static Mode mode();

    static QColor background();   // window and viewport background
    static QColor panel();        // ribbon, tree and side panels
    static QColor foreground();   // text and icon strokes
    static QColor border();
    static QColor disabled();

private:
    static Mode s_mode;
};
