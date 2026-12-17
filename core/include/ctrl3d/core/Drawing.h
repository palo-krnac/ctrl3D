#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Sketch.h"

// A drawing: sheets of paper with views of parts and assemblies, a frame and a title block.
// Everything here is plain data in millimetres on the paper; the views' lines are worked out
// from the models by the geometry layer.
namespace ctrl3d::core {

using Vec3d = std::array<double, 3>;

// Paper sizes of ISO 216 (portrait width x height) and a size of one's own.
enum class SheetFormat { A4, A3, A2, A1, A0, Custom };

// Where the views go round the one they are projected from. First angle (ISO E, Europe): the
// view from above lies below it. Third angle (ISO A, America): the view from above lies above.
enum class Projection { FirstAngle, ThirdAngle };


// The drawing standard: line widths, lettering, frame and title block follow it.
enum class DrawingStandard { ISO, ASME, DIN, STN, JIS };

// How a standard draws: line widths (mm), dashes, lettering and the frame. ISO 128 and 3098 for
// ISO, DIN, STN and JIS (they follow them); ASME Y14.2 and Y14.1 for ASME.
struct DrawingStyle {
    double visible = 0.5;     // edges seen
    double thin = 0.25;       // hidden and smooth edges, centre lines, dimensions
    double frame = 0.7;       // the frame and the title block's outline
    double textHeight = 3.5;  // lettering in the title block and on the sheet
    double captionHeight = 1.8;
    double titleHeight = 7.0;  // the drawing's title
    std::array<double, 2> hiddenDash{3.0, 1.0};            // dash, gap (mm on paper)
    std::array<double, 4> centreDash{12.0, 1.5, 1.0, 1.5}; // long dash, gap, short dash, gap
    double leftMargin = 20.0, margin = 10.0;  // from the edge of the paper to the frame
    double zone = 50.0;                        // the grid reference zones along the frame
    const char* font = "osifont";             // ISO 3098 lettering; ASME uses a sans serif
    // Dimensions (ISO 129-1, ASME Y14.5): the arrowhead's length and half its width, the gap
    // between the part and an extension line and how far that runs past the dimension line,
    // the gap between the dimension line and its text. ISO writes the value over the line and
    // turned with it; ASME level, in a break of the line.
    double arrowLength = 3.0, arrowHalfWidth = 0.5;
    double extensionGap = 1.0, extensionOver = 2.0;
    double textGap = 1.0;
    bool textAlongLine = true;
    // How a dimension line ends: a filled arrowhead, an open one, an oblique stroke (building
    // drawings), a dot.
    enum class Arrow { Filled, Open, Stroke, Dot };
    Arrow arrow = Arrow::Filled;
};
DrawingStyle styleOf(DrawingStandard standard);

// Width and height of a sheet in mm, landscape or not; a custom sheet uses the given ones.
std::array<double, 2> sheetSize(SheetFormat format, bool landscape, double customWidth = 0.0,
                                double customHeight = 0.0);
const char* toString(SheetFormat format);
std::optional<SheetFormat> sheetFormatFrom(const std::string& name);
const char* toString(Projection projection);
std::optional<Projection> projectionFrom(const std::string& name);
const char* toString(DrawingStandard standard);
std::optional<DrawingStandard> standardFrom(const std::string& name);
// What a standard uses unless the sheet says otherwise: ASME third angle, the others first.
Projection defaultProjection(DrawingStandard standard);

// Where a viewer stands to see a model: 'eye' points from the model towards the viewer, 'right'
// is the paper's x. The paper's y is eye x right. Front looks along -Z with Y up, as in the 3D
// window.
struct ViewOrientation {
    Vec3d eye{0.0, 0.0, 1.0};
    Vec3d right{1.0, 0.0, 0.0};
    Vec3d up() const;
};

// The named ones: front, back, top, bottom, left, right, isometric, dimetric, trimetric.
std::optional<ViewOrientation> namedOrientation(const std::string& name);
// The name of an orientation, when it is one of the named ones; empty otherwise.
std::string orientationName(const ViewOrientation& orientation);

// Which side of its parent a projected view lies on, on the paper.
enum class ViewSide { Above, Below, Left, Right };
const char* toString(ViewSide side);
std::optional<ViewSide> viewSideFrom(const std::string& name);
// The orientation of a view projected from 'parent' and laid on 'side' of it.
ViewOrientation projectedOrientation(const ViewOrientation& parent, ViewSide side, Projection projection);

using ViewId = int;

// What a view shows: its model from a direction; a section through its parent's model along a
// line drawn on the parent; a detail of the parent inside a circle drawn on it, larger; the flat
// sheet of a sheet-metal part with its bend lines and a table of the bends; an auxiliary view of
// the parent's model seen square to an edge drawn on the parent (a slanted face in its true size).
enum class ViewKind { Model, Section, Detail, Flat, Auxiliary };
const char* toString(ViewKind kind);
std::optional<ViewKind> viewKindFrom(const std::string& name);

// A broken-out section (ISO 128-44, partial section): what lies inside a closed outline drawn on
// a view (in its plane) is cut away from the front down to 'depth' mm behind the model's nearest
// point, the cut faces hatched, the outline drawn thin where it crosses the part.
struct BrokenOut {
    std::vector<Point2> outline;
    double depth = 10.0;
};

// How the cut faces of one part of a view are hatched, instead of by the sheet: 'solid' the
// part's place among them (0 the first; -1 all), the angle in degrees (NaN: the usual 45°,
// the next part the other way), the spacing in mm on the paper (0: the usual), the pattern
// ("" by the sheet: general or by material; else one of hatchPatterns()).
struct HatchStyle {
    int solid = -1;
    double angle = std::numeric_limits<double>::quiet_NaN();
    double spacing = 0.0;
    std::string pattern;
};
// The hatch patterns (ISO 128-50 general, and the usual ones by material).
const std::vector<std::string>& hatchPatterns();
// The pattern of a material (an id of the material library): steel, non-ferrous, light metal,
// plastic, rubber, wood; general for cast iron and no material.
std::string hatchPatternOf(const std::string& material);

// A part of an assembly moved apart in an exploded view: the top-level component and how far
// (model mm).
struct Explode {
    std::uint64_t component = 0;
    Vec3d offset{0.0, 0.0, 0.0};
};

struct DrawingView {
    ViewId id = 0;
    std::string name;
    // A base view shows a model file (a part, an assembly or a STEP file) from its own
    // orientation; a projected view shows its parent's model from beside it and stays in line
    // with it.
    std::string source;
    ViewId parent = 0;
    ViewSide side = ViewSide::Right;
    ViewOrientation orientation;
    // Where the middle of the view lies on the sheet, mm. A projected view keeps in line with
    // its parent: only its distance from it along 'side' is its own (offset, mm between middles).
    Point2 position{};
    double offset = 0.0;
    // 0: the sheet's scale.
    double scale = 0.0;
    bool hiddenLines = false;   // hidden edges as thin dashes
    bool tangentLines = true;   // edges between faces that meet smoothly, thin
    bool centreMarks = true;    // a cross of centre lines on every whole circle
    bool centreLines = true;    // the axes of holes and shafts seen from their side
    std::vector<BrokenOut> brokenOuts;  // partial sections of a model view
    // A crop: only what lies inside this closed outline (in the view's plane) is drawn.
    std::vector<Point2> crop;
    // An exploded view of an assembly (a model view): its parts moved apart, with thin lines
    // from where each was when 'explodeLines'.
    std::vector<Explode> explode;
    bool explodeLines = true;
    // An assembly in a pose of its joints (by the pose's name; empty: as it is saved), and its
    // other positions drawn over it in double chain lines (ISO 128-2): the parts that move,
    // where each pose named puts them.
    std::string pose;
    std::vector<std::string> alternates;
    std::vector<HatchStyle> hatches;    // its cut faces' own hatching
    // How far the automatic centre marks and lines reach past their circles and outlines, in mm
    // on the paper (0: the usual 2.5, 1.5 on small holes); the ones not drawn, by their middles.
    double centreOvershoot = 0.0;
    std::vector<Point2> hiddenCentres;
    std::string label;          // written under the view; empty: none
    ViewKind kind = ViewKind::Model;
    // A section: the cutting line in the parent's plane, looked at the way its arrows point (to
    // the left of the line from the first point to the second, or the other way when 'flip').
    std::array<Point2, 2> cut{};
    bool flip = false;
    // An offset section: the line steps through these points between its two ends (its stretches
    // that cut run the way the first one does, the steps across them are not drawn in the section).
    std::vector<Point2> jogs;
    // A half section: the cut goes from the first point to the second (the axis) and turns there
    // towards the arrows' tails, so a quarter comes off and the other half is seen whole.
    bool half = false;
    // An aligned section: the line runs from the first point to the axis (the one jog) and on to
    // the second at an angle; the part along the second leg is turned into line with the first.
    bool aligned = false;
    // A removed section (ISO 128-44): only the cut face, nothing behind it. A revolved one:
    // that face turned about the cutting line and drawn on the parent in narrow lines.
    bool profileOnly = false, revolved = false;
    // A detail: the circle on the parent it enlarges.
    Point2 detailCentre{};
    double detailRadius = 0.0;
    // The letter of a section or a detail: "A" writes "A–A" under a section.
    std::string letter;
    // A flat view: its bend lines numbered with a table of the bends beside it.
    bool bendTable = true;
    // Where a long view is shortened: the stretch from 'from' to 'to' of its plane (along x, or
    // along y when 'alongY') left out and the ends drawn closer, with break lines between.
    struct Break {
        bool alongY = false;
        double from = 0.0, to = 0.0;
    };
    std::vector<Break> breaks;

    // A view seen beside its parent and kept in line with it.
    bool projected() const { return parent != 0 && kind == ViewKind::Model; }
};
// The orientation a section looks from, given its parent's and its cutting line.
ViewOrientation sectionOrientation(const ViewOrientation& parent, const std::array<Point2, 2>& cut, bool flip);
// Where on the parent's plane the cutting plane goes through, in 3D (model mm).
Vec3d sectionPoint(const ViewOrientation& parent, const std::array<Point2, 2>& cut);
// The whole cutting line of a section or an auxiliary view in its parent's plane: its ends, the
// steps of an offset section between them and, for a half section, the turn at the axis.
std::vector<Point2> sectionPath(const DrawingView& view);
// The same in 3D (model mm).
std::vector<Vec3d> sectionPath3d(const ViewOrientation& parent, const DrawingView& view);
// The next free letter on a drawing for a section or a detail (I, O, Q and X left out, ISO 128-40).
std::string nextViewLetter(const struct Drawing& drawing);

// A dimension or a note in a view. Its points are where the model is in the view's own plane
// (model mm, x along the view's right, y along its up, as the model projects), so it moves and
// scales with the view and keeps its value whatever the scale.
enum class AnnotationKind {
    Horizontal,  // the distance between two points along the paper's x
    Vertical,    // ... along its y
    Aligned,     // ... straight from one to the other
    Angle,       // between two lines: points a0, a1 and b0, b1
    Radius,      // of a circle or an arc: 'centre' and 'radius'
    Diameter,
    Note,        // text with a leader to points[0] (no points: no leader)
    Surface,     // the surface texture symbol (ISO 1302, ISO 21920-1) standing at 'place', its requirement in 'text'
    Balloon,     // an item number in a circle at 'place' with a leader to points[0] (ISO 6433)
    HoleTable,   // the holes of the view tagged, and a table of where they are from points[0] and how big, at 'place'
    // Ordinate dimensions (ISO 129-1 coordinate dimensioning): how far each point lies from
    // points[0] (written 0) along the paper's x, each value at the end of a line out to 'place'.
    OrdinateHorizontal,
    OrdinateVertical,  // ... along its y
    // A geometric tolerance (ISO 1101): its frame at 'place' with a leader to points[0] (none
    // without points) - the characteristic, the tolerance ('upper'), its zone and the datums.
    Geometric,
    // A datum feature (ISO 5459): its letter ('text') in a square at 'place', joined to a filled
    // triangle on the feature at points[0].
    Datum,
    // A chamfer's dimension: points[0..1] on the chamfer's edge, points[2..3] on the edge it cuts
    // (the reference: an axis or a face); its length along the reference and its angle to it,
    // "2 × 45°", by a leader from the chamfer's middle to 'place'.
    Chamfer,
    // A centre line drawn by hand (ISO 128-2): between two points (points[0..1], the middles of
    // two holes) or along the middle of two edges (points[0..1] on one, points[2..3] on the
    // other), a little past them; 'upper' how far past on the paper (0: the usual 2.5 mm).
    CentreLine,
    // A revision mark: the letter of a revision ('text') in a triangle at 'place', with a leader
    // to points[0] when it has one - where the drawing was changed.
    RevisionMark,
    // A welding symbol (ISO 2553, AWS A2.4): an arrow at points[0] on the joint, the reference
    // line from 'place' with what is welded on the arrow side and the other side, the tail
    // ('text': process, quality) at its far end.
    Weld,
    // A weld bead drawn on a view (ISO 2553 shows it this way where it helps): seen from the
    // side, ripples 'upper' wide (model mm) along the path points[...], on its left or, with
    // 'flip', its right; seen cut ('weldSection'), the closed outline points[...] filled black.
    WeldBead,
    // Drawn by hand on the sheet (view 0: in paper mm, else in the view's plane, moving with
    // it): a line or a polyline through points[...] ('closed' back to the first), a rectangle
    // with corners points[0..1], a circle ('centre', 'radius'), an arc from 'upper' to 'lower'
    // degrees counter-clockwise, or text at 'place' ('text', 'radius' its height, 0: the
    // sheet's; 'framed' in a box).
    Sketch,
    // A DXF or DWG drawing laid on the sheet (a company's title block, an old drawing): its
    // lines and texts ('underlay', in its own mm) with its origin at 'place', 'radius' times as
    // big (0: 1) and turned 'upper' degrees counter-clockwise.
    Underlay,
};
// What a DXF or DWG file draws, read once and kept in the drawing (in mm, as its units say): its
// lines, arcs and curves as polylines and its texts, each on its own layer and in its colour.
struct Underlay {
    struct Path {
        std::vector<Point2> points;
        bool closed = false, filled = false;
        std::string layer;
        int colour = -1;  // 0xRRGGBB, -1: black
        int line = 1;     // a PaperLine: 1 thin, 2 dashed, 3 chain, 4 double chain
        double width = 0.0;  // mm, 0: thin
    };
    struct Text {
        Point2 at{};
        double height = 2.5, angle = 0.0;  // mm, degrees
        std::string text;
        int align = 0, valign = 0;  // as a drawing item's
        std::string layer;
        int colour = -1;
    };
    std::vector<Path> paths;
    std::vector<Text> texts;
    std::string source;  // the file it came from
    // Its extent: lower left, upper right.
    Point2 low{}, high{};
    void measure();
};

// What a sketch on the sheet is.
enum class SketchShape { Line, Polyline, Rectangle, Circle, Arc, Text };
const char* toString(SketchShape shape);
std::optional<SketchShape> sketchShapeFrom(const std::string& name);
// The line it is drawn in (ISO 128-2): wide, narrow, dashed, chain, double chain.
enum class PaperLine { Visible, Thin, Hidden, Centre, Phantom };
const char* toString(PaperLine line);
std::optional<PaperLine> paperLineFrom(const std::string& name);
// The kinds of weld a welding symbol shows (ISO 2553 basic symbols).
enum class WeldKind { None, Fillet, SquareButt, V, Bevel, Y, BevelY, U, J, Plug, Spot, Seam };
enum class WeldContour { None, Flat, Convex, Concave };
const char* toString(WeldKind kind);
std::optional<WeldKind> weldKindFrom(const std::string& name);
const char* toString(WeldContour contour);
std::optional<WeldContour> weldContourFrom(const std::string& name);
// One side of a joint in a welding symbol: the weld, its size ("a5", "s8") before the symbol and
// its length after it ("50", "4×50 (100)"), and the face's contour.
struct WeldSide {
    WeldKind kind = WeldKind::None;
    std::string size, length;
    WeldContour contour = WeldContour::None;
};
// What a geometric tolerance holds a feature to (ISO 1101).
enum class GeometricCharacteristic {
    Straightness, Flatness, Circularity, Cylindricity, LineProfile, SurfaceProfile,
    Parallelism, Perpendicularity, Angularity,
    Position, Concentricity, Symmetry, CircularRunout, TotalRunout,
};
const char* toString(GeometricCharacteristic characteristic);
std::optional<GeometricCharacteristic> geometricCharacteristicFrom(const std::string& name);
// Its sign as a character (for lists and tool answers; the drawing draws it).
const char* signOf(GeometricCharacteristic characteristic);
// Whether it needs datums (form tolerances stand alone; profiles may have them).
bool takesDatums(GeometricCharacteristic characteristic);
// What a surface symbol asks of how the surface is made.
enum class SurfaceProcess { Any, RemoveMaterial, KeepMaterial };
const char* toString(AnnotationKind kind);
std::optional<AnnotationKind> annotationKindFrom(const std::string& name);

// What is written after a dimension's value.
enum class ToleranceKind {
    None,
    Symmetric,  // 20 ±0,1
    Deviation,  // 20 with +0,1 over -0,05
    Fit,        // 20 H7
    Basic,      // the value in a box (a theoretically exact dimension)
    Reference,  // the value in brackets (for information only)
};
const char* toString(ToleranceKind kind);
std::optional<ToleranceKind> toleranceKindFrom(const std::string& name);

// How a fit tolerance (ISO 286) is written: its code ("20 H7"), the code with its limit
// deviations stacked after it, the deviations alone, or the limits of size one over the other.
enum class FitDisplay { Code, CodeAndDeviations, Deviations, Limits };
const char* toString(FitDisplay display);
std::optional<FitDisplay> fitDisplayFrom(const std::string& name);

// ISO 286-1: the upper and lower limit deviations (mm) of a tolerance class - a hole's in
// capitals ("H7", "JS9", "K6"), a shaft's in small letters ("g6", "js7") - for a nominal size
// above 0 and up to 500 mm; nullopt for a class it does not know or a size out of range.
std::optional<std::array<double, 2>> isoDeviations(double nominal, const std::string& toleranceClass);
// The standard tolerance (ISO 286-1, IT1 to IT18) for a nominal size, mm; 0 when out of range.
double standardTolerance(double nominal, int grade);
// Fits that drawings mostly use (ISO 286-2 preferred hole-basis and shaft-basis fits).
const std::vector<std::string>& preferredFits();

using AnnotationId = int;

struct Annotation {
    AnnotationId id = 0;
    ViewId view = 0;
    AnnotationKind kind = AnnotationKind::Aligned;
    std::vector<Point2> points;
    // What each point was put on in its view: 1 a corner, 2 an edge, 3 a circle's centre, 0 not
    // known; good while the points are still those noted with them in 'anchored'.
    std::vector<std::uint8_t> anchors;
    std::vector<Point2> anchored;
    bool anchorsHold() const {
        if (anchors.size() != points.size() || anchored.size() != points.size()) {
            return false;
        }
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (anchored[i].x != points[i].x || anchored[i].y != points[i].y) {
                return false;
            }
        }
        return true;
    }
    Point2 centre{};
    double radius = 0.0;
    // Where the dimension line, the arc or the text goes (in the view's plane, like the points).
    Point2 place{};
    // The text: empty for the measured value; "<>" in it stands for the value. A note's text.
    std::string text;
    std::string prefix, suffix;  // e.g. "4× " before a diameter, " THRU" after it
    ToleranceKind tolerance = ToleranceKind::None;
    double upper = 0.0, lower = 0.0;  // Symmetric uses 'upper'; Deviation both (lower as signed)
    std::string fit;                  // "H7", "g6", "H7/g6"
    FitDisplay fitDisplay = FitDisplay::Code;
    int decimals = -1;                // -1: as many as the value needs, at most two
    SurfaceProcess process = SurfaceProcess::RemoveMaterial;  // a surface symbol's
    // A geometric tolerance's: what it holds, a cylindrical zone (⌀ before the value), the
    // material condition after it ("M", "L" or none) and up to three datums ("A", "B", "C(M)").
    GeometricCharacteristic characteristic = GeometricCharacteristic::Position;
    bool zoneDiameter = false;
    std::string modifier;
    std::vector<std::string> datums;
    // A weld bead's: seen cut (a filled outline) instead of from the side; on the other side of its path.
    bool weldSection = false, flip = false;
    // Its own layer (empty: the one its kind goes on), colour (0xRRGGBB, -1: the layer's) and
    // line width (mm on the paper, 0: the standard's for each line).
    std::string layer;
    int colour = -1;
    double lineWidth = 0.0;
    // A balloon's: more item numbers stacked beside it on the one leader (a bolt, its washer
    // and nut), towards 'stackSide' - 0 right, 1 down, 2 left, 3 up.
    std::vector<std::string> stack;
    int stackSide = 0;
    // An underlay's drawing, shared between the copies of the annotation (it can be big).
    std::shared_ptr<const Underlay> underlay;
    // A sketch's.
    SketchShape shape = SketchShape::Line;
    PaperLine line = PaperLine::Visible;
    bool closed = false, framed = false;
    // A welding symbol's: the arrow side and the other side, welded all round, welded on site.
    WeldSide weldArrow, weldOther;
    bool allAround = false, fieldWeld = false;
};

// The measured value of a dimension: mm, or degrees for an angle; nullopt for a note or when its
// points do not make one (two lines that are parallel, two points at the same place).
std::optional<double> measuredValue(const Annotation& annotation);
// The value written: rounded, with the standard's decimal sign (a comma except in ASME and JIS).
std::string formatValue(double value, int decimals, DrawingStandard standard);
// The whole text of a dimension as written: prefix, symbol, value (or the text given), suffix and
// the tolerance after it in one line ("4× ⌀10 H7"). Deviations are written apart (formatDeviation).
std::string dimensionText(const Annotation& annotation, DrawingStandard standard);
std::string formatDeviation(double value, DrawingStandard standard);
// What is written stacked after a dimension's value, the upper over the lower: its deviations,
// those of its fit class or the limits of size; nullopt for nothing.
std::optional<std::array<std::string, 2>> dimensionStack(const Annotation& annotation, DrawingStandard standard);
// The limit deviations of a dimension's fit when it is of one class and its size is known.
std::optional<std::array<double, 2>> fitDeviations(const Annotation& annotation);
// Text with properties linked in: each $PRP:"Key" (the key in any case) is replaced by that
// property's value, or nothing when there is none.
std::string expandProperties(const std::string& text, const std::map<std::string, std::string>& properties);
// Whether a text links any property in.
bool linksProperties(const std::string& text);

// The two rays of an angle dimension, from where its lines meet towards the sector its place lies
// in, and that point. nullopt when the lines are parallel.
std::optional<std::array<Point2, 2>> angleRays(const Annotation& annotation, Point2* vertex = nullptr);

// Dimensions in a row along x (or y when 'vertical'), from the points in their plane: from the
// first point to each of the others, one line over another 'spacing' apart (baseline, ISO 129-1
// parallel dimensioning), or from each point to the next on one line (chain). The nearest line
// goes through 'place'.
std::vector<Annotation> dimensionSet(bool chain, bool vertical, std::vector<Point2> points, Point2 place, double spacing);
bool isOrdinate(AnnotationKind kind);

struct Sheet;
// The letter a new datum on a sheet gets: the first not taken (skipping I, O and Q).
std::string nextDatumLetter(const Sheet& sheet);
// The letter of the next revision of a sheet: the one after its last (A, B, ... Y, AA, AB ...,
// skipping I, O, Q, S, X and Z as ASME Y14.35 does).
std::string nextRevisionLetter(const Sheet& sheet);
// A chamfer dimension's length along its reference edge and its angle to it (degrees, to a
// tenth); nothing when its points make none.
std::optional<std::array<double, 2>> chamferSize(const Annotation& annotation);
// The number a new balloon on a sheet gets: one past the highest there.
int nextBalloonNumber(const Sheet& sheet);

// The fields of the title block, by key: title, number, material, mass, drawnBy, checkedBy,
// approvedBy, date, company, revision, tolerance, surface. Empty material and mass are filled in
// from the model of the first view.
// A box of a title block: what it shows and where, in mm from the block's lower left corner.
struct TitleCell {
    double x = 0.0, y = 0.0, width = 30.0, height = 9.0;
    // The key of what it shows: a field (title, number, drawnBy, ... or one of one's own), or
    // "projection" (the symbol), "logo" (the picture) or empty for an empty box.
    std::string field;
    // Printed over the value; empty: the field's own caption, "-": none.
    std::string caption;
    double textHeight = 0.0;  // the value's lettering in mm; 0: the standard's
    bool centred = false;     // the value in the middle of the box, else at its lower left
};
// How a title block is laid out (ISO 7200 and others, or one's own).
struct TitleLayout {
    std::string name;
    double width = 180.0, height = 36.0;
    std::vector<TitleCell> cells;
    // The logo: a picture as PNG bytes, and as rows of RGB pixels for PDF (both base64).
    std::string logoPng, logoRgb;
    int logoWidth = 0, logoHeight = 0;
};
// Title block layouts after the standards: "ISO 7200", "ASME Y14.1", "Simple".
std::vector<TitleLayout> titleLayoutPresets();
// The layout a sheet of a standard has unless it has one of its own.
TitleLayout defaultTitleLayout(DrawingStandard standard);

// A change of the drawing, listed in the revision table (ISO 7200, ASME Y14.35): its letter, what
// was changed, when and by whom (or who approved it).
struct Revision {
    std::string letter, description, date, by;
};

struct TitleBlock {
    std::map<std::string, std::string> fields;
    // The captions printed over the fields, by the same keys; empty: the English ones.
    std::map<std::string, std::string> captions;
    // One's own layout; no cells: the standard's.
    TitleLayout layout;
};

// A column of a parts list: what it shows - "item", "quantity", "name", "file", "material",
// "prop:Key" (a property of the part) or a key of one's own filled in by hand - its caption
// (empty: the usual one, or the key) and its width on the paper (0: a share of what is left).
struct PartsColumn {
    std::string key;
    std::string caption;
    double width = 0.0;
};
enum class PartsLevel { TopLevel, PartsOnly, Indented };
const char* toString(PartsLevel level);
std::optional<PartsLevel> partsLevelFrom(const std::string& name);
// The usual columns: item, quantity, name, file, material.
std::vector<PartsColumn> defaultPartsColumns();
// A line of a parts list changed by hand: the part's (by its file) cells written over or added,
// by column key, or the line left out.
struct PartsEdit {
    std::string file;
    std::map<std::string, std::string> cells;
    bool hidden = false;
};

// A table of one's own on the sheet: its lower left corner on the paper, its columns' widths
// and its rows of cells from the top (the first row its header when 'header'). Cells may link
// properties in ($PRP:"Key").
struct DrawingTable {
    int id = 0;
    Point2 at{20.0, 20.0};
    std::vector<double> widths;
    std::vector<std::vector<std::string>> cells;
    bool header = true;
    double rowHeight = 7.0;
};

struct Sheet {
    std::string name = "Sheet1";
    SheetFormat format = SheetFormat::A3;
    bool landscape = true;
    double customWidth = 0.0, customHeight = 0.0;
    // The scale of the sheet as model mm : paper mm, e.g. 1:2 is {1, 2}.
    double scaleNumerator = 1.0, scaleDenominator = 1.0;
    Projection projection = Projection::FirstAngle;
    DrawingStandard standard = DrawingStandard::ISO;
    TitleBlock titleBlock;
    // One's own choices over the standard's (0: the standard's): line widths, lettering, the
    // decimal sign (1 a comma, 2 a point) and the ends of dimension lines (1 filled, 2 open,
    // 3 an oblique stroke, 4 a dot).
    double lineThick = 0.0, lineThin = 0.0, textHeight = 0.0;
    int decimalSign = 0;
    int arrowKind = 0;
    // More of one's own over the standard's (0: the standard's): the frame's line, the views'
    // captions and the drawing's title, the arrowheads' length, the extension lines' gap from the
    // part and run past the dimension line, the gap of a dimension's text from its line, and where
    // the text stands (1 over the line and turned with it as ISO, 2 level in a break as ASME).
    double frameWidth = 0.0, captionHeight = 0.0, titleHeight = 0.0, arrowLength = 0.0;
    double extensionGap = 0.0, extensionOver = 0.0, textGap = 0.0;
    int textPlacement = 0;
    std::vector<DrawingView> views;
    std::vector<Annotation> annotations;
    // The parts list (ISO 7573) over the title block: the parts of the model of 'listView' (0: the
    // first view's), numbered from the bottom up.
    // Cut faces hatched by their material (steel, bronze, plastic ...), not all alike (ISO 128-50).
    bool hatchByMaterial = false;
    bool partsList = false;
    bool fitTable = false;  // a table of the fits of its dimensions with their limit deviations (ISO 286)
    ViewId listView = 0;
    // The parts list's own columns (none: the usual ones), the column it is sorted by (empty: as
    // the assembly has them), falling, items numbered anew in the order shown (balloons follow),
    // lines changed by hand and lines of its own (bought items, glue...: cells by column key).
    std::vector<PartsColumn> partsColumns;
    // What lines a parts list has for a sub-assembly: one for it (the top level), the parts in
    // it instead (counted with it), or its line and then its parts numbered 2.1, 2.2...
    PartsLevel partsLevel = PartsLevel::TopLevel;
    std::string partsSort;
    bool partsDescending = false;
    bool partsRenumber = false;
    std::vector<PartsEdit> partsEdits;
    std::vector<std::map<std::string, std::string>> partsExtra;
    std::vector<DrawingTable> tables;
    // The revision table in the upper right corner of the frame, oldest first.
    std::vector<Revision> revisions;

    std::array<double, 2> size() const { return sheetSize(format, landscape, customWidth, customHeight); }
    // Changes the projection keeping what each view shows: a view from above moves from below its
    // parent to above it (or back), a view from the left to the other side.
    void setProjection(Projection to);
    double scale() const { return scaleNumerator / scaleDenominator; }
    // The standard's style with one's own choices over it.
    DrawingStyle style() const;
    // The standard numbers are written by (its decimal sign).
    DrawingStandard numbers() const;
};

// The scales of ISO 5455 from 1:1000 to 50:1, in order.
const std::vector<std::array<double, 2>>& standardScales();
// "1:2", "5:1", "1:1".
std::string scaleText(double numerator, double denominator);
// The largest standard scale at which something 'width' x 'height' (model mm) fits into
// 'roomWidth' x 'roomHeight' (paper mm).
std::array<double, 2> fittingScale(double width, double height, double roomWidth, double roomHeight);
struct Sheet;
// After a sheet's paper changed from 'before' (width, height in mm): its views moved to the same
// places in the frame, and when the paper is smaller, the sheet's scale (and the views' own ones)
// brought down to the standard scale that keeps them on it.
void fitViewsToPaper(Sheet& sheet, const std::array<double, 2>& before);

// A layer of a drawing: one the program draws on (VISIBLE, HIDDEN, CENTER, HATCH, DIMENSIONS,
// SKETCH, TITLE...) or one of one's own; its colour (0xRRGGBB, -1: as drawn, black), its line
// width (mm, 0: the standard's), whether it is shown and whether it goes into what is printed
// and exported.
struct DrawingLayer {
    std::string name;
    int colour = -1;
    double width = 0.0;
    bool shown = true, printed = true;
};

struct Drawing {
    std::vector<Sheet> sheets{Sheet{}};
    std::vector<DrawingLayer> layers;
    const DrawingLayer* findLayer(const std::string& name) const {
        for (const DrawingLayer& layer : layers) {
            if (layer.name == name) return &layer;
        }
        return nullptr;
    }
    ViewId nextViewId = 1;
    AnnotationId nextAnnotationId = 1;

    const Annotation* findAnnotation(AnnotationId id) const;
    Annotation* findAnnotation(AnnotationId id);
    // Takes a view away with every view projected from it and every annotation in them.
    // The ids of the views taken; empty when there is no such view.
    std::vector<ViewId> removeView(ViewId id);

    const DrawingView* findView(ViewId id) const;
    DrawingView* findView(ViewId id);
    // Which sheet holds a view.
    std::optional<std::size_t> sheetOf(ViewId id) const;
    // The sheet an annotation is on (also one on the sheet itself, of view 0).
    std::optional<std::size_t> sheetOfAnnotation(AnnotationId id) const;
    // The scale a view is drawn at.
    double viewScale(const DrawingView& view) const;
    // Where a view's middle lies: a projected one in line with its parent.
    Point2 viewPosition(const DrawingView& view) const;
    // The orientation a view is drawn in: a projected one's follows its parent's.
    ViewOrientation viewOrientation(const DrawingView& view) const;
    // The model a view shows: a projected one shows its parent's.
    std::string viewSource(const DrawingView& view) const;
    // What a view shows for the drawing builder: its source, and for an exploded view the moves
    // after a '#explode:' mark, for one in a pose its name after '#pose:'.
    std::string modelKey(const DrawingView& view) const;
    // The model of one of a view's other positions: the parts that move between the view's own
    // pose and 'pose', placed as 'pose' has them (after a '#pose:' and '#against:' mark).
    std::string alternateKey(const DrawingView& view, const std::string& pose) const;
};

// A drawing as a template for new ones: its sheets' paper, scale, standard, lines, title block
// (layout, captions and what stays from drawing to drawing - the company, who draws, the
// general tolerances, the material when written), parts list and fit table settings, and what
// is drawn on the sheets themselves (frames of text, tables, shapes); no views, no annotations
// on views, no revisions, and the title, drawing number and date left empty.
Drawing templateOf(const Drawing& drawing);
// A new drawing from a template: as it is, the views to be added.
Drawing fromTemplate(const Drawing& templ);

}  // namespace ctrl3d::core
