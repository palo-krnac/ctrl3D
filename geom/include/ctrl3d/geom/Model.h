#pragma once

#include <cstdint>
#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/SheetMetal.h"
#include "ctrl3d/core/Weldment.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

struct WeldBody;

// Result of building a document's feature tree into geometry.
struct BuildResult {
    Shape shape;                      // null when nothing was built
    std::vector<std::string> errors;  // one entry per feature that failed, in English
    // Sketches that moved with the body they are tied to (drawn on a face,
    // dimensioned from its edges), as they are now. The build used these;
    // the caller stores them in the document so that it shows the same.
    std::map<core::FeatureId, core::Sketch> sketches;
    // A build for a drawing (BuildOptions::cosmeticThreads): the threads it left out, to be drawn
    // the way ISO 6410 draws them.
    struct ThreadMark {
        std::array<double, 3> origin{};  // where the thread starts, on its axis
        std::array<double, 3> axis{};    // unit, the way it runs
        double major = 0.0, minor = 0.0; // diameters: the crests of a bolt, the roots of a nut
        double length = 0.0;             // as far as it could run; the body may end it sooner
        bool internal = false;
        bool through = false;            // open at both ends: seen end on from either side
    };
    std::vector<ThreadMark> threads;
    // The bars, caps and gussets of a welded frame, each as it stands (see Weldment.h).
    std::vector<WeldBody> bodies;

    BuildResult();
    ~BuildResult();
    BuildResult(const BuildResult&);
    BuildResult(BuildResult&&) noexcept;
    BuildResult& operator=(const BuildResult&);
    BuildResult& operator=(BuildResult&&) noexcept;
};

struct BuildOptions {
    // Threads are not cut: a tapped hole is the tap drill, a thread on a shank leaves it plain,
    // and each is noted in BuildResult::threads instead. Quicker, and what a drawing shows.
    bool cosmeticThreads = false;
};

// Name of the Extrude parameter that holds the id of its sketch feature.
inline constexpr const char* kParamSketch = "sketch";
inline constexpr const char* kParamDepth = "depth";
inline constexpr const char* kParamFlip = "flip";        // Extrude, Cut: 1 reverses the direction
inline constexpr const char* kParamThrough = "through";  // Cut: 1 cuts through everything
// Revolve: the angle in degrees (360 by default); the axis as a point and a
// direction in sketch coordinates; "cut" = 1 removes material instead of
// adding it. "flip" turns the other way round the axis and "symmetric"
// spreads the angle to both sides of the sketch plane.
inline constexpr const char* kParamAngle = "angle";
inline constexpr const char* kParamAxisX = "axisX";
inline constexpr const char* kParamAxisY = "axisY";
inline constexpr const char* kParamAxisDirX = "axisDirX";
inline constexpr const char* kParamAxisDirY = "axisDirY";
inline constexpr const char* kParamRevolveCut = "cut";
// Extrude, Cut, Revolve: 1 spreads the depth evenly to both sides of the sketch plane.
inline constexpr const char* kParamSymmetric = "symmetric";
// Patterns and Mirror, in model coordinates. "dirX/Y/Z" is the direction of a
// linear pattern, the axis of a circular one or the normal of a mirror plane;
// "pointX/Y/Z" is a point on that axis or plane. "count" includes the
// original. Linear: "spacing" between instances, and optionally a second
// direction "dir2X/Y/Z" with "count2" and "spacing2". Circular: "angle" is
// the whole spread in degrees; 360 spaces the instances evenly all round.
inline constexpr const char* kParamCount = "count";
inline constexpr const char* kParamSpacing = "spacing";
inline constexpr const char* kParamCount2 = "count2";
inline constexpr const char* kParamSpacing2 = "spacing2";
// Shell: wall thickness in mm; "outward" = 1 grows the walls outwards.
inline constexpr const char* kParamThickness = "thickness";
inline constexpr const char* kParamOutward = "outward";
// Hole: drilled at the centre of every circle of its sketch, square to the
// sketch plane. "diameter" and "depth" of the bore ("through" = 1 goes
// through everything); "holeType" 0 plain, 1 counterbore, 2 countersink;
// "headDiameter" of the counterbore or countersink, "headDepth" of the
// counterbore, "headAngle" of the countersink in degrees (90 by default).
// "flip" drills the other way.
inline constexpr const char* kParamRuled = "ruled";  // Loft
// Draft: "angle" in degrees and "neutral", the id of the flat face the
// tilted faces rise from; feature.faces lists the faces (empty: all sides).
inline constexpr const char* kParamNeutral = "neutral";
inline constexpr const char* kParamDiameter = "diameter";
inline constexpr const char* kParamHoleType = "holeType";
inline constexpr const char* kParamHeadDiameter = "headDiameter";
inline constexpr const char* kParamHeadDepth = "headDepth";
inline constexpr const char* kParamHeadAngle = "headAngle";
inline constexpr const char* kParamPitch = "pitch";  // Hole: a thread of this pitch; 0 or absent: a plain bore
// Rib: "thickness" of the wall, half to each side of the sketch plane;
// "flip" = 1 fills to the other side of the sketched line first.
inline constexpr const char* kParamRadius = "radius";      // Fillet; BaseFlange: inside bend radius
// BaseFlange: "thickness" of the sheet, "radius" inside every bend,
// "kFactor" (0.44 by default) for the flat length, "depth" across the bends,
// "flip" puts the thickness on the other side of the sketched line,
// "symmetric" spreads the depth to both sides of the sketch plane.
inline constexpr const char* kParamKFactor = "kFactor";
// EdgeFlange: a wall bent up from a straight outer edge of the plate a base
// flange made. "ax", "ay", "bx", "by" are the ends of that edge in the
// plate's sketch plane, "side" the height above the plane of the edge that
// was picked (the wall rises from the face that edge is on), "reverse" = 1
// sends it the other way; "height" of the wall measured outside, "angle" in
// degrees (90 by default), "radius" inside the bend.
inline constexpr const char* kParamEdgeAx = "ax";
// Says the edge is a round one (an arc or a whole circle): a note for whoever shows the wall's
// settings, which need no gaps or mitres then. The wall itself finds its edge by a and b.
inline constexpr const char* kParamEdgeRound = "edgeRound";
inline constexpr const char* kParamEdgeAy = "ay";
inline constexpr const char* kParamEdgeBx = "bx";
inline constexpr const char* kParamEdgeBy = "by";
inline constexpr const char* kParamSide = "side";
inline constexpr const char* kParamReverse = "reverse";
// A wall on a side of a straight piece of a sheet drawn from its edge: which piece (from 1) and
// which of its two sides (1 where the sheet was drawn, 2 at its depth).
inline constexpr const char* kParamChainPiece = "chainPiece";
inline constexpr const char* kParamChainSide = "chainSide";
// A wall on a side of a rolled part of such a sheet (an arc drawn in its sketch, from 1), with
// kParamChainSide for which side.
inline constexpr const char* kParamChainArc = "chainArc";
// A teardrop hem (an edge flange bent past 180 degrees) whose straight end is as long as brings
// it back to the sheet: its height is then not used.
inline constexpr const char* kParamToSheet = "toSheet";
// EdgeFlange on the end of another wall: "parent" is that wall's feature id
// (0 or absent: the plate), and "side" is then 0 for the wall's outer face
// or the sheet thickness for its inner one. "start" and "end" are gaps left
// at the two ends of the edge, for a wall narrower than its edge.
inline constexpr const char* kParamParent = "parent";
// EdgeFlange on a sheet drawn from its edge: "chainEnd" = 1 stands the wall
// on the edge where the sketched chain starts, 2 where it ends; "side" is
// then 0 for the sketched face or the sheet thickness for the other one.
inline constexpr const char* kParamChainEnd = "chainEnd";
// EdgeFlange on a plate: "closeCorners" = 1 makes the wall longer at an end
// where the next side of the plate already has a wall bent the same way, so
// that the corner between the two is closed.
inline constexpr const char* kParamCloseCorners = "closeCorners";
// SketchedBend as a jog: two bends, there and back, that leave the far side
// parallel to the plate and this much above it (same face to same face).
inline constexpr const char* kParamJog = "jog";
// EdgeFlange with its ends cut at a slant, in degrees from square, over the
// straight part beyond the bend: 45 lets two returned lips meet in a corner.
inline constexpr const char* kParamMitreStart = "mitreStart";
inline constexpr const char* kParamMitreEnd = "mitreEnd";
// Form: presses the closed outline of its sketch, drawn on a flat face of
// the sheet, "depth" out of the sheet, away from that face ("flip" = 1
// towards it): a pocket as large as the outline with walls square to the
// sheet. The sheet's thickness is the base flange's, or "thickness" for a
// body without one. The flat pattern stays whole there.
// Form as a louver ("louver" = 1): the outline is a rectangle; the sheet in
// it is cut loose along one long side and tilted about the other until that
// side stands "depth" out of the sheet, with a wall closing each short end.
// "reverse" = 1 opens the other long side.
inline constexpr const char* kParamLouver = "louver";
// EdgeFlange on a side of a plate, bent square: where it stands across the
// side. 0 the bend starts at the side and the wall stands outside it; 1 the
// wall's outer face is flush with the side (the part stays as long as the
// plate); 2 its inner face is. For 1 and 2 the plate is cut back for the bend.
inline constexpr const char* kParamPosition = "position";
// EdgeFlange set into the plate (position 1 or 2): the width of the relief
// cut beside each end of its bend that is not at a corner of the plate. 0 is
// a slit of no width.
inline constexpr const char* kParamRelief = "relief";
// Gussets of an edge flange: stiffening ribs pressed across its bend, 'gussets' of them spread
// evenly along the wall, each 'gussetWidth' wide and reaching 'gussetDepth' from the inside
// corner of the bend along the plate and up the wall.
// Set on an end of a wall that shares an inner corner of the plate with another wall: the gap
// there is never less than its bend takes up, whatever the thickness and radius become later.
inline constexpr const char* kParamCornerStart = "cornerStart";
inline constexpr const char* kParamCornerEnd = "cornerEnd";
// The gap the corner was given when the walls were made: while the wall's gap is still that
// one, it is worked out again from the sheet as it is now (a thickness or a radius changed
// since); a gap the user has set since is left alone.
inline constexpr const char* kParamCornerStartGap = "cornerStartGap";
inline constexpr const char* kParamCornerEndGap = "cornerEndGap";
inline constexpr const char* kParamGussets = "gussets";
inline constexpr const char* kParamGussetWidth = "gussetWidth";
inline constexpr const char* kParamGussetDepth = "gussetDepth";
// EdgeFlange on a side of another wall rather than on its free end: with
// "parent" naming the wall, "wallSide" = 1 is the side where its edge starts,
// 2 the side where it ends.
inline constexpr const char* kParamWallSide = "wallSide";
// SketchedBend: bends a plate along the line of its sketch, which must
// cross the whole plate. "angle" in degrees (90 by default), "radius" inside
// the bend; the smaller side moves, "flip" = 1 moves the other; the sheet
// bends towards the face the line was drawn on, "reverse" = 1 the other way.
inline constexpr const char* kParamStart = "start";
inline constexpr const char* kParamEnd = "end";
// StructuralMember: "profile" is a core::MemberKind, with "width", "height"
// and "wall" in mm; "miter" = 0 cuts every end square.
inline constexpr const char* kParamProfile = "profile";
inline constexpr const char* kParamWidth = "width";
inline constexpr const char* kParamHeight = "height";
inline constexpr const char* kParamWall = "wall";
inline constexpr const char* kParamMiter = "miter";
inline constexpr const char* kParamInternal = "internal";  // Thread: 1 for the thread of a hole
inline constexpr const char* kParamDistance = "distance";  // Chamfer

// Sketch features an Extrude or Cut uses; empty for other feature types.
std::vector<core::FeatureId> sketchesOf(const core::Feature& feature);

// Walks the active features in order and builds the solid. Supported so far:
//   Extrude  feature.sketches (or param "sketch") and "depth"; adds material
//            away from the face the sketch lies on; "flip" reverses it
//   Cut      same; removes material into the body, picking the side where
//            there is material unless "flip" is given; "through" = 1 cuts
//            through everything on both sides
//   Fillet   param "radius", feature.edges (empty = all edges)
//   Chamfer  param "distance", feature.edges (empty = all edges)
//   Revolve  turns the profiles about an axis; see the parameters above
//   LinearPattern, CircularPattern, Mirror
//            repeat the solids that feature.sources (extrudes, cuts,
//            revolves, other patterns) added or removed. A Mirror without
//            sources mirrors the whole body and unites the halves.
//   Sweep    feature.sketches: the profile, then the path it runs along;
//            "cut" = 1 removes the swept solid
//   Loft     feature.sketches: the sections in order; "ruled" = 1 joins them
//            with straight faces; "cut" = 1 removes the solid
//   Hole     a bore, counterbore or countersink at every circle of its sketch
//   Draft    tilts feature.faces by "angle" from the face "neutral"
//   Rib      a wall "thickness" thick from the open line of its sketch to
//            the body: the line is the free edge of the rib, which fills
//            the space between it and the body, in the sketch plane
//   BaseFlange
//            sheet metal. A sketch with one open chain of straight lines is
//            the sheet seen from its edge: every corner becomes a bend and
//            the section is pulled out by "depth". A sketch with closed
//            profiles is a flat plate "thickness" thick.
//   FlatPattern
//            while it is active the body is the sheet of the base flange
//            before it rolled out flat; suppressed, the part is bent again.
//            Cuts and holes made square through a flat face of the bent
//            sheet, clear of the bends, are cut out of the flat sheet too.
//   StructuralMember
//            a welded frame: a bar of the given profile along every line of
//            the sketch, centred on the line, the width of the profile in
//            the sketch plane. Where two bars meet they are mitred.
//   Thread   a helical thread groove of "pitch" on a cylinder of "diameter",
//            "depth" long, at every circle of its sketch: it starts at the
//            sketch plane and runs into the body ("flip": the other way).
//            "internal" = 1 cuts the thread of a hole or a nut, whose bore
//            is the tap drill size.
//   Shell    param "thickness", feature.faces (the faces left open)
//   Import   feature.path, a STEP file; becomes the body or is united with it
//   Sketch   builds nothing; one tied to the body is brought up to date
//            with the body as it is at that point (see SketchFollow.h)
// With 'stopBefore' the walk ends just before that feature, which gives the
// body the feature was made on.
// What a build leaves behind for the next one: the body after every
// feature. A build given the cache of the one before starts at the first
// feature that differs, so changing the last feature of a long history
// costs one feature, not all of them. It may be used for different
// documents in turn; what does not match is simply built.
class BuildCache {
public:
    BuildCache();
    ~BuildCache();
    BuildCache(const BuildCache&) = delete;
    BuildCache& operator=(const BuildCache&) = delete;
    void clear();

    struct Steps;
    std::unique_ptr<Steps> steps;
};

BuildResult buildModel(Kernel& kernel, const core::Document& document,
                       core::FeatureId stopBefore = 0,
                       BuildCache* cache = nullptr, const BuildOptions& options = {});
// The threads a cosmetic build noted, each cut to how far it really runs in 'body' (the
// material between its diameters over its length, divided by that ring's area); those that run
// in nothing are left out.
std::vector<BuildResult::ThreadMark> measuredThreads(Kernel& kernel, const Shape& body,
                                                     std::vector<BuildResult::ThreadMark> marks);

// The sheet of the first active base flange as a flat drawing to cut: the
// rolled-out strip with its bend lines, or the outline of a plate with its
// holes, and what later cuts and holes take out of it. Nothing, with 'error' set, when the part has no base flange or the
// flange cannot be made.
// An edge of a sheet-metal part that an edge flange can stand on: a straight
// outer side of the plate, or the free end of a wall.
struct SheetEdge {
    core::FeatureId parent = 0;      // the wall it is the end of; 0 for the plate
    int chainEnd = 0;                // a sheet drawn from its edge: 1 its first edge, 2 its last
    int wallSide = 0;                // 0 the free end of the wall 'parent'; 1 and 2 its two sides
    // A sheet drawn from its edge: a side of one of its straight pieces (counted from 1 along the
    // drawn line), where the piece's own shape ends: 1 where the sheet was drawn, 2 at its depth.
    int chainPiece = 0, chainSide = 0;
    // Or a side of one of its rolled parts (an arc drawn in its sketch, counted from 1 along the
    // line), with chainSide as above. Such an edge is 'round' too: an arc about the roll's axis.
    int chainArc = 0;
    std::array<double, 3> a{}, b{};  // its ends on the lower (for a wall: outer) face
    std::array<double, 3> up{};      // unit, across the sheet to the other face
    double thickness = 0.0;
    core::Point2 a2, b2;             // the plate: the ends in its sketch plane
    double lowerSide = 0.0, upperSide = 0.0;  // what "side" is for the lower and the upper face
    // A round side of the plate (an arc of its outline, or the whole of a round plate, where
    // a and b are one point): the middle of its arc on the lower face, and its radius.
    bool round = false;
    std::array<double, 3> centre{};
    double radius = 0.0;
    // A side of an opening in the plate (a window), not of its outline.
    bool opening = false;
};
std::vector<SheetEdge> sheetEdgesOf(const core::Document& document);

// Two walls on the sides of an inner corner of the plate (square or slanted, hems, set into the
// plate or not) need the same piece of the sheet.
// For a wall about to be added with 'params' (an edge of the plate by its ends): where it would
// share such a corner with a wall already there, both get a gap at the corner a little longer than
// the bend takes up and a 45 degree mitre, so that the two lie side by side along the diagonal in
// the flat sheet with a cut between them.
// 'params' is changed for the new wall; returned are the walls already there with their new
// parameters. Ends that already have a gap or a mitre are left as they are.
// Likewise two hems folded the same way on the sides of an outer corner lie on each other there:
// both get a 45 degree mitre ('hem' is then true).
struct CornerMitre {
    core::FeatureId wall = 0;
    std::map<std::string, double> params;
    bool hem = false;
};
std::vector<CornerMitre> mitreInnerCorners(const core::Document& document, std::map<std::string, double>& params);

// Where the flat drawing of flatPatternOf lies on the flat sheet in the
// model: its x and y in this frame, on the upper face of the sheet.
std::optional<core::SketchFrame> flatPatternFrame(const core::Document& document);

// The flat sheet of a part, however it was made: of its base flange, as
// flatPatternOf gives it, or, for a part without one (an imported body, say),
// its body unfolded by the kernel with the k-factor of its FlatPattern
// feature. 'frame' is where the drawing lies on the flat sheet in the model.
struct FlatSheet {
    core::FlatDrawing drawing;
    core::SketchFrame frame;
    bool fromBody = false;  // unfolded from the shape of the body
    bool ownSheet = false;  // the part has a base flange (its k-factor is the flange's)
};
// 'fromBody' unfolds the built body with the kernel even where the sheet's own book-keeping
// could lay it out: a second way to the same drawing, to check one against the other.
std::optional<FlatSheet> flatSheetOf(Kernel& kernel, const core::Document& document, std::string* error = nullptr,
                                     bool fromBody = false);

std::optional<core::FlatDrawing> flatPatternOf(const core::Document& document,
                                               std::string* error = nullptr);

// A part whose body is a flat plate of even thickness, however it was made (several extrudes,
// cuts into its outline, rounded corners, an imported file), as what a sheet of it needs: the
// plate's outline with its openings as a sketch on its face, its thickness, and the features
// that made the body, which the sheet replaces. Nothing, with 'reason', when the part has a
// base flange already or its body is not such a plate.
struct PlateOfBody {
    core::Sketch outline;
    double thickness = 0.0;
    bool flip = false;  // the plate lies on the far side of the sketch
    std::vector<core::FeatureId> made;
};
std::optional<PlateOfBody> plateOfBody(Kernel& kernel, const core::Document& document, std::string* reason = nullptr);

// The profile a StructuralMember feature is made of.
core::MemberProfile memberProfileOf(const core::Feature& feature);

// The bars of every active structural member of the part, equal ones
// together, for the saw.
std::vector<core::CutRow> cutListOf(const core::Document& document);

// The half section of a hole: radius across, depth downwards (negative), as a
// closed outline to revolve about the vertical axis through the origin.
// Empty with 'error' set when the sizes make no sense.
// With "pitch" the hole is tapped: its wall is a thread of that pitch whose
// nominal size is "diameter". 'reach' is how deep the thread of a hole
// through everything runs: the size of the body.
std::vector<core::Point2> holeSection(const core::Feature& feature, std::string& error,
                                      double reach = 0.0);

// Where a pattern or mirror feature puts its copies, the original left out.
// Empty with 'error' set when its parameters make no sense.
std::vector<core::Transform> patternPlacements(const core::Feature& feature, std::string& error);

// Whether the part builds into the same solid as the B-rep file holds:
// equal volume, surface area and centre of mass. Used to check a part
// converted from another program against that program's own result.
bool sameSolid(Kernel& kernel, const core::Document& part, const std::string& brepPath);

// Colours given to single faces follow their faces. Faces are numbered by their place in the
// body, and a change of the model renumbers them: 'track' remembers where each coloured face
// lay when it was last seen, and followFaceColors moves a colour to the face that lies there
// now (the same plane and the nearest middle, or for a round face the nearest middle of about
// the same size). True when 'colors' changed. Colours that were set or loaded since the last
// call are taken as they are.
struct FaceColorTrack {
    struct Mark {
        std::array<double, 3> centre{}, normal{};
        double area = 0.0;
        bool flat = false;
    };
    std::map<int, Mark> marks;
    std::map<int, std::uint32_t> seen;
};
bool followFaceColors(const Mesh& mesh, FaceColorTrack& track, std::map<int, std::uint32_t>& colors);

}  // namespace ctrl3d::geom
