#include "Icons.h"

#include <QByteArray>
#include <QFile>
#include <QHash>
#include <QPainter>
#include <QPixmap>
#include <QSvgRenderer>

#include "Theme.h"

namespace {

void addPixmaps(QIcon& icon, const QByteArray& svg, const QColor& color,
                QIcon::Mode mode, QIcon::State state) {
    QByteArray colored = svg;
    colored.replace("currentColor", color.name().toLatin1());
    QSvgRenderer renderer(colored);
    if (!renderer.isValid()) {
        return;
    }
    for (const int size : {16, 24, 32, 48, 64}) {
        QPixmap pixmap(size, size);
        pixmap.fill(Qt::transparent);
        QPainter painter(&pixmap);
        painter.setRenderHint(QPainter::Antialiasing);
        renderer.render(&painter);
        painter.end();
        icon.addPixmap(pixmap, mode, state);
    }
}

}  // namespace

// Drawing an icon from its SVG in every size and state takes a few
// milliseconds; a tree of a thousand rows asks for the same few icons a
// thousand times. Each is drawn once per theme.
static QHash<QString, QIcon>& iconCache() {
    static QHash<QString, QIcon> cache;
    static QRgb drawnFor = 0;
    const QRgb now = Theme::foreground().rgba() ^ (Theme::background().rgba() << 1);
    if (now != drawnFor) {
        cache.clear();
        drawnFor = now;
    }
    return cache;
}

QIcon Icons::get(const QString& name) {
    QHash<QString, QIcon>& cache = iconCache();
    const auto known = cache.constFind(name);
    if (known != cache.constEnd()) {
        return *known;
    }
    QFile file(QStringLiteral(":/icons/%1.svg").arg(name));
    if (!file.open(QIODevice::ReadOnly)) {
        return {};
    }
    const QByteArray svg = file.readAll();

    QIcon icon;
    addPixmaps(icon, svg, Theme::foreground(), QIcon::Normal, QIcon::Off);
    addPixmaps(icon, svg, Theme::foreground(), QIcon::Active, QIcon::Off);
    addPixmaps(icon, svg, Theme::disabled(), QIcon::Disabled, QIcon::Off);
    // Checked (the tool or mode that is on): orange, on the button's own light field.
    addPixmaps(icon, svg, Theme::active(), QIcon::Normal, QIcon::On);
    addPixmaps(icon, svg, Theme::active(), QIcon::Active, QIcon::On);
    addPixmaps(icon, svg, Theme::background(), QIcon::Selected, QIcon::Off);
    cache.insert(name, icon);
    return icon;
}

QIcon Icons::forTree(const QString& name) {
    QHash<QString, QIcon>& cache = iconCache();
    const QString key = QStringLiteral("tree:") + name;
    const auto known = cache.constFind(key);
    if (known != cache.constEnd()) {
        return *known;
    }
    QFile file(QStringLiteral(":/icons/%1.svg").arg(name));
    if (!file.open(QIODevice::ReadOnly)) {
        return {};
    }
    const QByteArray svg = file.readAll();
    QIcon icon;
    for (const QIcon::State state : {QIcon::Off, QIcon::On}) {
        addPixmaps(icon, svg, Theme::foreground(), QIcon::Normal, state);
        addPixmaps(icon, svg, Theme::foreground(), QIcon::Active, state);
        addPixmaps(icon, svg, Theme::disabled(), QIcon::Disabled, state);
        addPixmaps(icon, svg, Theme::background(), QIcon::Selected, state);
    }
    cache.insert(key, icon);
    return icon;
}

QIcon Icons::get(const QString& name, const QColor& color) {
    QFile file(QStringLiteral(":/icons/%1.svg").arg(name));
    if (!file.open(QIODevice::ReadOnly)) {
        return {};
    }
    const QByteArray svg = file.readAll();
    QIcon icon;
    addPixmaps(icon, svg, color, QIcon::Normal, QIcon::Off);
    addPixmaps(icon, svg, color, QIcon::Active, QIcon::Off);
    addPixmaps(icon, svg, Theme::disabled(), QIcon::Disabled, QIcon::Off);
    return icon;
}
