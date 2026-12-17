#pragma once

#include <map>

#include <QKeySequence>
#include <QString>
#include <Qt>

#include "ctrl3d/geom/Kernel.h"

// What a mouse drag in the 3D view does, and with which button and key.
struct MouseBinding {
    Qt::MouseButton button = Qt::MiddleButton;
    Qt::KeyboardModifier modifier = Qt::NoModifier;  // none, Ctrl, Shift or Alt

    bool operator==(const MouseBinding&) const = default;
};

// User settings, kept between sessions with QSettings.
struct Settings {
    int quality = 1;        // display quality: 0 low, 1 medium, 2 high
    bool smoothing = true;  // render at double size and scale down (smooth edges)
    bool gridSnap = false;  // snap sketch points to a round-number grid
    QString scheme = QStringLiteral("light");  // colour scheme id, see Theme
    QString language = QStringLiteral("auto"); // "auto" or a language code such as "en"
    bool imperial = false;  // lengths in inches instead of millimetres
    int standard = 0;       // whose numbers toolbox parts go by: 0 ISO, 1 DIN
    bool contextBar = true; // a small toolbar appears next to what was clicked
    // The three base planes leave the picture once the part has a sketch or a
    // body; they come back while one of them is chosen in the tree.
    bool hidePlanes = true;
    int viewBar = 0;     // the bar of view buttons: 0 at the top, 1 at the bottom, 2 hidden
    int cubeCorner = 0;  // the view cube: 0 bottom left, 1 bottom right, 2 top left, 3 top right, 4 hidden
    // The first dimension of a new part brings the whole sketch to its size
    // and fits it to the view.
    bool fitFirstDimension = true;

    // New drawings: the standard (0 ISO, 1 ASME, 2 DIN, 3 STN, 4 JIS), its projection unless
    // told otherwise (0 as the standard has it, 1 first angle, 2 third angle), the paper (0 A4
    // ... 4 A0) and what the title block starts with.
    // The ribbon: 0 small icons alone, 1 their names beside them, 2 larger icons with names under them.
    int ribbonLabels = 0;
    int drawingStandard = 3;
    int drawingProjection = 0;
    int drawingFormat = 1;
    bool drawingLandscape = true;
    bool drawingHiddenLines = false;
    bool drawingTangentLines = true;
    bool drawingIsometric = true;
    QString drawingCompany;
    QString drawingAuthor;
    QString drawingTolerance;
    // The program that turns DXF into DWG (ODA File Converter, dxf2dwg); empty: looked for.
    QString dwgConverter;
    // The template new drawings start from (*.ctrl3ddrt); empty: the settings above.
    QString drawingTemplate;
    // The title block layout new drawings get (JSON of a template); empty: the standard's.
    QString drawingTitleLayout;
    // One's own over the standard's in new drawings: 0 keeps the standard's.
    double drawingLineThick = 0.0, drawingLineThin = 0.0, drawingTextHeight = 0.0;
    int drawingDecimal = 0;  // 1 comma, 2 point
    int drawingArrows = 0;   // 1 filled, 2 open, 3 oblique stroke, 4 dot
    // More of one's own (0: the standard's): see Sheet; the dimension text 1 along its line, 2 level.
    double drawingFrameWidth = 0.0, drawingCaptionHeight = 0.0, drawingTitleHeight = 0.0, drawingArrowLength = 0.0;
    double drawingExtensionGap = 0.0, drawingExtensionOver = 0.0, drawingTextGap = 0.0;
    int drawingTextPlacement = 0;
    bool drawingHatchByMaterial = false;
    bool drawingPartsList = true;

    // Mouse in the 3D view.
    MouseBinding rotate{Qt::MiddleButton, Qt::NoModifier};
    MouseBinding pan{Qt::MiddleButton, Qt::ControlModifier};
    MouseBinding zoom{Qt::MiddleButton, Qt::ShiftModifier};
    double rotateSpeed = 0.5;   // degrees per pixel
    int wheelStep = 15;         // percent of zoom per wheel notch
    bool invertWheel = false;
    bool zoomToCursor = true;   // the point under the cursor stays put while zooming

    // Keyboard shortcuts the user changed, by command id. An empty sequence
    // means the command has none. Commands not listed keep their default.
    std::map<QString, QKeySequence> shortcuts;

    static Settings load();
    // Where drawing templates are kept by default (made when missing).
    static QString templatesFolder();
    void save() const;

    // Tessellation fineness for the chosen display quality.
    ctrl3d::geom::MeshQuality meshQuality() const;
};
