#include "Settings.h"

#include <QStandardPaths>

#include <QDir>

#include <algorithm>

#include <QSettings>

namespace {

MouseBinding loadBinding(QSettings& store, const QString& key, const MouseBinding& fallback) {
    MouseBinding binding = fallback;
    const int button = store.value(key + "/button", static_cast<int>(fallback.button)).toInt();
    const int modifier = store.value(key + "/modifier", static_cast<int>(fallback.modifier)).toInt();
    if (button == static_cast<int>(Qt::MiddleButton) || button == static_cast<int>(Qt::RightButton)) {
        binding.button = static_cast<Qt::MouseButton>(button);
    }
    for (const Qt::KeyboardModifier each :
         {Qt::NoModifier, Qt::ControlModifier, Qt::ShiftModifier, Qt::AltModifier}) {
        if (modifier == static_cast<int>(each)) {
            binding.modifier = each;
        }
    }
    return binding;
}

void saveBinding(QSettings& store, const QString& key, const MouseBinding& binding) {
    store.setValue(key + "/button", static_cast<int>(binding.button));
    store.setValue(key + "/modifier", static_cast<int>(binding.modifier));
}

}  // namespace

QString Settings::templatesFolder() {
    const QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/templates");
    QDir().mkpath(folder);
    return folder;
}

Settings Settings::load() {
    QSettings store;
    Settings settings;
    settings.quality = std::clamp(store.value("display/quality", 1).toInt(), 0, 2);
    settings.smoothing = store.value("display/smoothing", true).toBool();
    settings.gridSnap = store.value("sketch/gridSnap", false).toBool();
    // Before colour schemes there was only a switch for the dark theme.
    const bool oldDark = store.value("display/dark", false).toBool();
    settings.scheme =
        store.value("display/scheme", oldDark ? QStringLiteral("dark") : QStringLiteral("light")).toString();
    settings.language = store.value("ui/language", QStringLiteral("auto")).toString();
    settings.imperial = store.value("ui/imperial", false).toBool();
    settings.standard = store.value("toolbox/standard", 0).toInt() == 1 ? 1 : 0;
    settings.contextBar = store.value("ui/contextBar", true).toBool();
    settings.hidePlanes = store.value("display/hidePlanes", true).toBool();
    settings.cubeCorner = store.value("display/cubeCorner", 0).toInt();
    settings.viewBar = store.value("display/viewBar", 0).toInt();
    settings.fitFirstDimension = store.value("sketch/fitFirstDimension", true).toBool();
    settings.drawingStandard = std::clamp(store.value("drawing/standard", 3).toInt(), 0, 4);
    settings.drawingProjection = std::clamp(store.value("drawing/projection", 0).toInt(), 0, 2);
    settings.drawingFormat = std::clamp(store.value("drawing/format", 1).toInt(), 0, 4);
    settings.drawingLandscape = store.value("drawing/landscape", true).toBool();
    settings.drawingHiddenLines = store.value("drawing/hiddenLines", false).toBool();
    settings.drawingTangentLines = store.value("drawing/tangentLines", true).toBool();
    settings.drawingIsometric = store.value("drawing/isometric", true).toBool();
    settings.drawingCompany = store.value("drawing/company").toString();
    settings.dwgConverter = store.value("drawing/dwgConverter").toString();
    settings.drawingTemplate = store.value("drawing/template").toString();
    settings.drawingAuthor = store.value("drawing/author").toString();
    settings.drawingTolerance = store.value("drawing/tolerance").toString();
    settings.drawingTitleLayout = store.value("drawing/titleLayout").toString();
    settings.ribbonLabels = std::clamp(store.value("window/ribbonLabels", 0).toInt(), 0, 2);
    settings.drawingFrameWidth = store.value("drawing/frame", 0.0).toDouble();
    settings.drawingCaptionHeight = store.value("drawing/captionHeight", 0.0).toDouble();
    settings.drawingTitleHeight = store.value("drawing/titleHeight", 0.0).toDouble();
    settings.drawingArrowLength = store.value("drawing/arrowLength", 0.0).toDouble();
    settings.drawingExtensionGap = store.value("drawing/extensionGap", 0.0).toDouble();
    settings.drawingExtensionOver = store.value("drawing/extensionOver", 0.0).toDouble();
    settings.drawingTextGap = store.value("drawing/textGap", 0.0).toDouble();
    settings.drawingTextPlacement = std::clamp(store.value("drawing/textPlacement", 0).toInt(), 0, 2);
    settings.drawingHatchByMaterial = store.value("drawing/hatchByMaterial", false).toBool();
    settings.drawingPartsList = store.value("drawing/partsList", true).toBool();
    settings.drawingLineThick = store.value("drawing/lineThick", 0.0).toDouble();
    settings.drawingLineThin = store.value("drawing/lineThin", 0.0).toDouble();
    settings.drawingTextHeight = store.value("drawing/textHeight", 0.0).toDouble();
    settings.drawingDecimal = std::clamp(store.value("drawing/decimal", 0).toInt(), 0, 2);
    settings.drawingArrows = std::clamp(store.value("drawing/arrows", 0).toInt(), 0, 4);

    settings.rotate = loadBinding(store, "mouse/rotate", settings.rotate);
    settings.pan = loadBinding(store, "mouse/pan", settings.pan);
    settings.zoom = loadBinding(store, "mouse/zoom", settings.zoom);
    settings.rotateSpeed = std::clamp(store.value("mouse/rotateSpeed", 0.5).toDouble(), 0.05, 2.0);
    settings.wheelStep = std::clamp(store.value("mouse/wheelStep", 15).toInt(), 2, 60);
    settings.invertWheel = store.value("mouse/invertWheel", false).toBool();
    settings.zoomToCursor = store.value("mouse/zoomToCursor", true).toBool();

    store.beginGroup("shortcuts");
    for (const QString& id : store.childKeys()) {
        settings.shortcuts[id] = QKeySequence(store.value(id).toString(), QKeySequence::PortableText);
    }
    store.endGroup();
    return settings;
}

void Settings::save() const {
    QSettings store;
    store.setValue("display/quality", quality);
    store.setValue("display/smoothing", smoothing);
    store.setValue("sketch/gridSnap", gridSnap);
    store.setValue("display/scheme", scheme);
    store.setValue("ui/language", language);
    store.setValue("ui/imperial", imperial);
    store.setValue("toolbox/standard", standard);
    store.setValue("ui/contextBar", contextBar);
    store.setValue("display/hidePlanes", hidePlanes);
    store.setValue("display/cubeCorner", cubeCorner);
    store.setValue("display/viewBar", viewBar);
    store.setValue("sketch/fitFirstDimension", fitFirstDimension);
    store.setValue("drawing/standard", drawingStandard);
    store.setValue("drawing/projection", drawingProjection);
    store.setValue("drawing/format", drawingFormat);
    store.setValue("drawing/landscape", drawingLandscape);
    store.setValue("drawing/hiddenLines", drawingHiddenLines);
    store.setValue("drawing/tangentLines", drawingTangentLines);
    store.setValue("drawing/isometric", drawingIsometric);
    store.setValue("drawing/company", drawingCompany);
    store.setValue("drawing/dwgConverter", dwgConverter);
    store.setValue("drawing/template", drawingTemplate);
    store.setValue("drawing/author", drawingAuthor);
    store.setValue("drawing/tolerance", drawingTolerance);
    store.setValue("drawing/titleLayout", drawingTitleLayout);
    store.setValue("window/ribbonLabels", ribbonLabels);
    store.setValue("drawing/frame", drawingFrameWidth);
    store.setValue("drawing/captionHeight", drawingCaptionHeight);
    store.setValue("drawing/titleHeight", drawingTitleHeight);
    store.setValue("drawing/arrowLength", drawingArrowLength);
    store.setValue("drawing/extensionGap", drawingExtensionGap);
    store.setValue("drawing/extensionOver", drawingExtensionOver);
    store.setValue("drawing/textGap", drawingTextGap);
    store.setValue("drawing/textPlacement", drawingTextPlacement);
    store.setValue("drawing/hatchByMaterial", drawingHatchByMaterial);
    store.setValue("drawing/partsList", drawingPartsList);
    store.setValue("drawing/lineThick", drawingLineThick);
    store.setValue("drawing/lineThin", drawingLineThin);
    store.setValue("drawing/textHeight", drawingTextHeight);
    store.setValue("drawing/decimal", drawingDecimal);
    store.setValue("drawing/arrows", drawingArrows);

    saveBinding(store, "mouse/rotate", rotate);
    saveBinding(store, "mouse/pan", pan);
    saveBinding(store, "mouse/zoom", zoom);
    store.setValue("mouse/rotateSpeed", rotateSpeed);
    store.setValue("mouse/wheelStep", wheelStep);
    store.setValue("mouse/invertWheel", invertWheel);
    store.setValue("mouse/zoomToCursor", zoomToCursor);

    store.remove("shortcuts");
    store.beginGroup("shortcuts");
    for (const auto& [id, sequence] : shortcuts) {
        store.setValue(id, sequence.toString(QKeySequence::PortableText));
    }
    store.endGroup();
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
