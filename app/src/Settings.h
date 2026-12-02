#pragma once

#include "ctrl3d/geom/Kernel.h"

// User settings, kept between sessions with QSettings.
struct Settings {
    int quality = 1;        // display quality: 0 low, 1 medium, 2 high
    bool smoothing = true;  // render at double size and scale down (smooth edges)
    bool gridSnap = false;  // snap sketch points to a round-number grid
    bool dark = false;      // dark theme

    static Settings load();
    void save() const;

    // Tessellation fineness for the chosen display quality.
    ctrl3d::geom::MeshQuality meshQuality() const;
};
