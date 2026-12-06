#pragma once

#include <QIcon>
#include <QString>

// Loads Tabler outline icons from the resources and paints them in the
// current theme colours. The SVG files use stroke="currentColor", which is
// replaced before rendering, so one file serves the light and dark theme.
namespace Icons {

// name is the Tabler icon name without extension, for example "cube".
QIcon get(const QString& name);
// The same for a row of a tree: an open row with children keeps the normal
// colour (Qt shows it in the "on" state, which get() inverts).
QIcon forTree(const QString& name);

// The same icon in one fixed colour, whatever the theme: for the few marks
// that carry a meaning by their colour, such as the green confirm tick.
QIcon get(const QString& name, const QColor& color);

}  // namespace Icons
