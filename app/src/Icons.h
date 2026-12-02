#pragma once

#include <QIcon>
#include <QString>

// Loads Tabler outline icons from the resources and paints them in the
// current theme colours. The SVG files use stroke="currentColor", which is
// replaced before rendering, so one file serves the light and dark theme.
namespace Icons {

// name is the Tabler icon name without extension, for example "cube".
QIcon get(const QString& name);

}  // namespace Icons
