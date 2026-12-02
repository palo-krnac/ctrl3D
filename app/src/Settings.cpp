#include "Settings.h"

#include <algorithm>

#include <QSettings>

Settings Settings::load() {
    QSettings store;
    Settings settings;
    settings.quality = std::clamp(store.value("display/quality", 1).toInt(), 0, 2);
    settings.smoothing = store.value("display/smoothing", true).toBool();
    settings.gridSnap = store.value("sketch/gridSnap", false).toBool();
    settings.dark = store.value("display/dark", false).toBool();
    return settings;
}

void Settings::save() const {
    QSettings store;
    store.setValue("display/quality", quality);
    store.setValue("display/smoothing", smoothing);
    store.setValue("sketch/gridSnap", gridSnap);
    store.setValue("display/dark", dark);
}

ctrl3d::geom::MeshQuality Settings::meshQuality() const {
    ctrl3d::geom::MeshQuality mesh;
    switch (quality) {
        case 0:  mesh.relativeDeflection = 0.004;  mesh.angle = 0.6;  break;
        case 2:  mesh.relativeDeflection = 0.0002; mesh.angle = 0.12; break;
        default: mesh.relativeDeflection = 0.001;  mesh.angle = 0.3;  break;
    }
    return mesh;
}
