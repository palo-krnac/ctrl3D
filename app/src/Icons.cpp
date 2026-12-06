#include "Icons.h"

#include <QByteArray>
#include <QFile>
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

QIcon Icons::get(const QString& name) {
    QFile file(QStringLiteral(":/icons/%1.svg").arg(name));
    if (!file.open(QIODevice::ReadOnly)) {
        return {};
    }
    const QByteArray svg = file.readAll();

    QIcon icon;
    addPixmaps(icon, svg, Theme::foreground(), QIcon::Normal, QIcon::Off);
    addPixmaps(icon, svg, Theme::foreground(), QIcon::Active, QIcon::Off);
    addPixmaps(icon, svg, Theme::disabled(), QIcon::Disabled, QIcon::Off);
    // Checked or selected: inverted, to sit on a foreground-coloured field.
    addPixmaps(icon, svg, Theme::background(), QIcon::Normal, QIcon::On);
    addPixmaps(icon, svg, Theme::background(), QIcon::Active, QIcon::On);
    addPixmaps(icon, svg, Theme::background(), QIcon::Selected, QIcon::Off);
    return icon;
}

QIcon Icons::forTree(const QString& name) {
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
