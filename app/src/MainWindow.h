#pragma once

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include <QPointer>
#include <QElapsedTimer>
#include <functional>
#include <QMainWindow>
#include <QVector3D>
#include <QString>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/MotionStudy.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/core/SteelStudy.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/DrawingModel.h"
#include "ctrl3d/geom/NcExport.h"

#include "Settings.h"
#include "Viewport.h"

class DrawingWidget;
class QStackedWidget;

class QPushButton;
class QDoubleSpinBox;
class QTimer;
class QSlider;
class QAction;
class QCloseEvent;
class QFormLayout;
class QFrame;
class QLabel;
class QTabBar;
class QTabWidget;
class QToolBar;
class QTreeWidget;
class QSplitter;
class QTreeWidgetItem;

// Main window with the layout common in mechanical CAD programs:
//   top     command ribbon with tabs
//   left    feature tree, with the properties of the selection below it
//   centre  3D view with the view pictograms floating at its top
//   right   task pane (library, materials, appearances)
//   bottom  status bar
//
// Every change of the document goes through a command in m_history, so undo
// and redo cover everything the user does.
class MotionTimeline;
class QToolButton;
class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    // Opens the files given when the program was started (or a file double-clicked).
    void openFiles(const QStringList& paths);

protected:
    void closeEvent(QCloseEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    void buildMenus();
    QWidget* buildRibbon();
    QWidget* buildLeftPanel();
    QWidget* buildTaskPane();

    // Creates an action with a Tabler icon that follows the theme.
    QAction* makeAction(const QString& id, const QString& icon, const QString& text,
                        const QString& tip = {});
    // Same, wired to a "not implemented yet" status message.
    QAction* makeStub(const QString& id, const QString& icon, const QString& text,
                      const QString& milestone);
    QToolBar* addRibbonTab(const QString& title);
    void styleRibbonBar(QToolBar* bar);
    void styleRibbon();

    // Runs a command and refreshes the tree, the model and the view.
    bool execute(std::unique_ptr<ctrl3d::core::Command> command);
    void refreshAll(bool fit = false);
    void refreshTree();
    void refreshIcons();
    void rebuildModel(bool fit);
    // Where each coloured face lay when it was last seen: by that it is found again after a
    // change of the model has renumbered the faces.
    ctrl3d::geom::FaceColorTrack m_faceColours;
    // The part's sheet laid flat (of its base flange, or of its body
    // unfolded), worked out once after every rebuild, when first asked for.
    const std::optional<ctrl3d::geom::FlatSheet>& flatSheet();
    std::optional<ctrl3d::geom::FlatSheet> m_flatSheet;
    bool m_flatSheetKnown = false;
    std::string m_flatSheetError;
    void updateSketchView();
    std::vector<int> facesOfSelection() const;
    void updateProperties();
    void updateActions();
    void updateTitle();
    void applySettings();

    void newPart();
    // Drawings: a document of its own, shown in the drawing window instead of the 3D view.
    bool isDrawing() const { return m_document.type() == ctrl3d::core::DocumentType::Drawing; }
    void newDrawing();
    void connectDrawingWidget();
    void buildDrawingTab();
    void drawingTreeSelectionChanged();
    void refreshDrawingBuilder();
    void nameDrawingViews(ctrl3d::core::Drawing& drawing) const;
    ctrl3d::core::Drawing freshDrawing(const QString& source);
    std::optional<std::array<double, 2>> halfSizeOnSheet(ctrl3d::core::DrawingView view);
    void refreshDrawing();
    void refreshDrawingTree();
    void drawingProperties();
    void commitDrawing(ctrl3d::core::Drawing drawing, const QString& name);
    void addStandardViews();
    void addModelView();
    void addProjectedView(ctrl3d::core::ViewId parent = 0);
    void editSheet();
    void addSheet();
    void removeSheet(int index);
    void removeDrawingView(ctrl3d::core::ViewId id);
    void showDrawingMenu(ctrl3d::core::ViewId id, const QPoint& globalPosition);
    void exportDrawing(const QString& kind);
    void printDrawing();
    void openViewModel(ctrl3d::core::ViewId id);
    void autoDimension(bool ordinate = false);
    // The title block editor for the shown sheet.
    void editTitleBlock();
    void addFlatView();
    void placeNewView(const ctrl3d::core::DrawingView& view);
    void removeAnnotation(ctrl3d::core::AnnotationId id);
    // The geometric characteristics with their names in the window's language.
    std::vector<std::pair<ctrl3d::core::GeometricCharacteristic, QString>> geometricCharacteristics() const;
    // Asks what a new geometric tolerance holds: false when cancelled.
    bool askGeometricTolerance(ctrl3d::core::Annotation& tolerance);
    // The welding symbol's sides, all round, on site and tail; false when cancelled.
    bool askWeld(ctrl3d::core::Annotation& weld);
    // The hatching of a view's cut faces, part by part.
    void editHatching(ctrl3d::core::ViewId view);
    void editExplode(ctrl3d::core::ViewId view);
    void editPartsList(int sheet);
    void editTable(int id);
    void editProperties();
    void modelDimensions();
    void saveDrawingTemplate();
    void editLayers();
    void insertUnderlay();
    void checkDrawing();
    void editPositions(ctrl3d::core::ViewId id);
    QString annotationName(const ctrl3d::core::Annotation& annotation) const;
    QString sketchName(ctrl3d::core::SketchShape shape) const;
    void annotationProperties();
    // The model file a new view of the open part or assembly shows; asks to save it first.
    QString modelFileForDrawing();
    std::vector<ctrl3d::geom::SheetPicture> drawingPictures(int onlySheet = -1);
    void openDocument();
    bool saveDocument();
    bool saveDocumentAs();
    // Asks to save unsaved changes. False means the user cancelled.
    bool confirmDiscard();
    void importStep();
    void importStepFile(const QString& path, bool ask = true);
    // Of a STEP file with an assembly in it: whether to take it apart, and that done.
    enum class StepChoice { OneBody, Apart, Cancelled };
    StepChoice takeApartStep(const QString& path, QString& assembly);
    void exportStep();
    void exportStl();
    void exportNc();
    void exportIfc();
    void showNcResult(const ctrl3d::geom::NcJob& job, const QString& folder, QWidget* over);
    void exportFlatPattern();
    void showRender();
    void insertToolboxPart(int kind);
    // A pipe, fitting or flange made to its standard, chosen field by field.
    void insertPipingPart(const QString& kind);
    void pipeRoute(const QString& system = QString());
    void pipeFlow();
    void pipePid();
    void routeLines();
    void cableSchedule();
    void panelLayout();
    void linearAxis();
    void motionModel();
    void sensorsDialog();
    void driveSizing();
    void motionStudy();
    QString robotFolder(const QString& id);
    void placeRobot(const QString& id);
    void robotJog(const QString& name = QString());
    void robotProgram();
    void importUrdf();
    void exportRos();
    void rosLink();
    void robotLink();  // the live link with a real robot controller (RSI, EGM, Stream Motion, URScript)
    void signalBus();  // the signal bus: the machine's signals to and from its PLC
    void virtualDrive();  // a virtual CiA 402 / PROFIdrive drive moving a joint
    void virtualCommissioning();
    void gearDesigner(const QString& mode);  // one gear, a pair or a planetary set worked out and made
    // The names of a gear body's choices, in the order of their numbers (core::gear).
    static QStringList gearDirections();
    static QStringList gearShafts();
    static QStringList gearHubs();
    static QStringList gearScrews(bool setScrew);  // "None" / "By the module", then M3 ... M16
    void gcodeRun();  // a G-code program run on the machine's axes  // the machine served over Modbus TCP to the real PLC
    void layoutDrawing();
    void hydraulicSchematic();
    void pipeRack();
    // A piping text (a field, a standard, an end) in the window's language.
    static QString pipingText(const std::string& text);
    void showSettings();
    void showMaterial();
    void showDriveSizing();
    static QString formatMass(double grams);
    void undo();
    void redo();
    void deleteSelected();
    // The green tick: finishes the sketch or the measuring in progress and
    // clears every selection, so the plain model is on show.
    void confirmAll();
    void updateConfirm();
    void clearTreeSelection();
    // The menu of the right mouse button in the tree.
    void showTreeMenu(const QPoint& position);
    void duplicateSelected();
    void renameSelected();
    void suppressSelected(bool suppressed);
    void toggleMeasuring();

    // Sketching.
    void toggleSketch();
    void startSketch(ctrl3d::core::FeatureId existing);
    void finishSketch();
    void chooseTool(Viewport::SketchTool tool);
    void appendToSketch(const ctrl3d::core::Sketch& fragment);
    // Solves the edited sketch and stores it; reports contradicting dimensions.
    bool commitSketch(ctrl3d::core::Sketch sketch);
    void placeDimension(ctrl3d::core::SketchConstraint dimension);
    void editDimension(int constraintIndex);
    // Sets the length of a line or the diameter of a circle of the edited
    // sketch through a driving dimension, adding one when there is none.
    void setEntitySize(Viewport::Entity entity, double value);
    // Adds a relation between the entities selected in the sketch.
    void addRelation(ctrl3d::core::ConstraintType type);
    // Rounds the corner between the two selected lines of the sketch.
    void filletSketchCorner();

    // Features.
    void sweep(bool cut);    // extrude or cut
    void revolve();
    bool askRevolve(const ctrl3d::core::Sketch& sketch, std::map<std::string, double>& params,
                    bool editing);
    bool askRepeat(ctrl3d::core::FeatureType type, const QString& what,
                   std::map<std::string, double>& params, bool editing,
                   const ctrl3d::core::SketchFrame* drawn = nullptr);
    void addReferencePlane();
    void addShell();
    void addHole();
    void addThread();
    void addDraft();
    void addRib();
    void addBaseFlange();
    void addEdgeFlange(bool hem = false);
    void addSketchedBend(bool jog = false);
    // A plate made as a plain solid (extruded) is offered to be turned into a sheet; true
    // when the part has a base flange in the end.
    bool sheetFromSolid();
    // A line of guidance over the model while a sheet metal command waits for a click:
    // what to click next. Empty text takes it away.
    int placeFormingTool(double sheet);
    void showSheetHint(const QString& text);
    void endSheetGuide();
    void addForm();
    void toggleFlatPattern();
    bool sheetShownFlat() const;
    void addStructuralMember();
    void showCutList();
    void showJointCheck();  // bolts and fillet welds by EN 1993-1-8
    void showSteelStructures();  // frames, purlins, bracing, trusses... with their models
    // What the study's structure takes and costs, with the user's own prices; saved as a workbook.
    void showSteelBill(ctrl3d::core::SteelStudy& study, QWidget* over);
    bool askMember(std::map<std::string, double>& params);
    bool askEndCap(std::map<std::string, double>& params);
    bool askGusset(std::map<std::string, double>& params);
    void addWeldPlate(bool gusset);
    // Asks for the sizes of a sheet; 'bent' also for its bends and depth.
    bool askFlange(std::map<std::string, double>& params, bool bent);
    void toggleConstruction();
    void mirrorSketch();
    void offsetSketch();
    void addSweepOrLoft(bool loft);
    bool askHole(std::map<std::string, double>& params);
    bool askThread(std::map<std::string, double>& params);
    void measureSelection();
    void repeatFeatures(ctrl3d::core::FeatureType type);  // patterns and mirror
    bool sketchesForFeature(std::vector<ctrl3d::core::FeatureId>& sketchIds);
    void blend(bool bevel);  // fillet or chamfer
    void editFeature(QTreeWidgetItem* item);
    bool askSweep(bool cut, double& depth, bool& through, bool& flip);

    std::vector<ctrl3d::core::FeatureId> selectedFeatures() const;
    ctrl3d::core::FeatureId selectedFeature() const;
    void selectFeature(ctrl3d::core::FeatureId id, bool add);
    QString displayName(const ctrl3d::core::Feature& feature) const;

    ctrl3d::core::Document m_document;
    ctrl3d::core::History m_history;
    std::unique_ptr<ctrl3d::geom::Kernel> m_kernel;
    ctrl3d::geom::Shape m_shape;
    ctrl3d::core::FeatureId m_activeSketch = 0;  // sketch being edited, 0 for none
    Settings m_settings;
    QString m_filePath;  // empty until the document is saved or opened

    // Several documents can be open, one per tab. The members above belong to
    // the document of the current tab; the others wait here.
    struct OpenDocument {
        OpenDocument() = default;
        // Move only: the undo history cannot be copied. Spelled out so that
        // std::vector moves the slots instead of trying to copy them.
        OpenDocument(OpenDocument&&) noexcept = default;
        OpenDocument& operator=(OpenDocument&&) noexcept = default;
        OpenDocument(const OpenDocument&) = delete;
        OpenDocument& operator=(const OpenDocument&) = delete;

        ctrl3d::core::Document document;
        ctrl3d::core::History history;
        QString path;
        bool hasView = false;
        Viewport::ViewState view;
    };
    std::vector<OpenDocument> m_open;  // one per tab; the current one is parked empty
    int m_current = 0;
    int m_partCounter = 1;             // for the names Part1, Part2...
    QTabBar* m_tabs = nullptr;
    bool m_switching = false;          // tabs are being changed by the program

    // Assemblies.
    bool isAssembly() const { return m_document.type() == ctrl3d::core::DocumentType::Assembly; }
    void newAssembly();
    void importFreeCad();
    void insertComponents();
    void insertComponentFiles(const QStringList& paths);
    // The user's own parts in the library panel.
    QString ownLibraryFolder() const;
    void refreshOwnLibrary();
    void addOwnLibraryParts(QStringList files);
    void addCurrentToLibrary();
    void useOwnLibraryPart(const QString& path);
    void showLibraryMenu(const QPoint& position);
    void moveComponent();
    void rotateComponent();
    void toggleComponentFlag(bool hidden);
    void openComponent();
    std::vector<ctrl3d::core::ComponentId> selectedComponents() const;
    void selectComponent(ctrl3d::core::ComponentId id);
    void refreshComponentTree();
    void componentProperties();
    // Mates.
    void startMate(ctrl3d::core::Mate::Type type);
    void pickForMate();
    std::optional<ctrl3d::core::MateAnchor> anchorOfSelectedFace();
    // The same of whatever is selected: a corner, an edge or a face.
    std::optional<ctrl3d::core::MateAnchor> anchorOfSelection();
    std::optional<ctrl3d::core::MateAnchor> anchorOn(std::optional<ctrl3d::core::MateAnchor> anchor, ctrl3d::core::ComponentId component) const;
    std::vector<ctrl3d::core::MateId> selectedMates() const;
    // Joints: motion of one component against another.
    void startJoint(ctrl3d::core::Joint::Type type);
    void pickForJoint();
    std::vector<ctrl3d::core::JointId> selectedJoints() const;
    // The rows that move a joint: a slider, the value, the limits, Play.
    void jointRows(const ctrl3d::core::Joint& joint);
    // Shows the assembly with these joint values without changing the
    // document; only the components that moved are touched in the view.
    // 'held' is for what the user moves by hand: with Stop at Collision on,
    // the joints go only as far as nothing new is hit.
    void previewJoints(std::vector<ctrl3d::core::Joint> joints, bool held = false);
    // A motion study's frame in the view: its joints, and the parts a robot carries then.
    // Gravity for robot program runs: a part let go falls onto what is under it.
    std::function<double(ctrl3d::core::ComponentId, const std::vector<ctrl3d::core::Component>&)> gravity();
    void previewFrame(const ctrl3d::core::study::Frame& frame);
    std::vector<ctrl3d::geom::CollisionPair> collisionsAt(const std::vector<ctrl3d::core::Component>& now,
                                                           bool everything = false);
    std::vector<ctrl3d::core::Joint> clearOfCollision(const std::vector<ctrl3d::core::Joint>& from,
                                                      std::vector<ctrl3d::core::Joint> to);
    void setJointValue(ctrl3d::core::JointId id, double value, bool commit);
    void playJoint(ctrl3d::core::JointId id);
    // Collisions: components that run into each other are shown red. While a
    // joint moves, what the joints carry is checked against everything else.
    void checkCollisions(const std::vector<ctrl3d::core::Component>& now,
                         const std::vector<ctrl3d::core::Component>& shown, bool everything = false);
    void showCollisions(std::vector<ctrl3d::geom::CollisionPair> pairs);
    void markFaces();
    void showInterference();
    void showClashes();
    // Poses: joint values kept by name; in a row they are a motion.
    std::vector<ctrl3d::core::PoseId> selectedPoses() const;
    void savePose();
    void goToPose(ctrl3d::core::PoseId id);
    void playMotion();
    // The timeline under the view (MainWindowTimeline.cpp).
    QWidget* buildTimeline(QWidget* parent);
    void showTimeline(bool on);
    void refreshTimeline();
    void timelineText();
    void timelineTo(double time, bool stay);
    bool changePoses(std::vector<ctrl3d::core::Pose> poses, const char* name);
    void selectPose(ctrl3d::core::PoseId id);
    void addPoseAt(double time, bool standing);
    void fitTimes();
    void checkMotionCollisions();
    // The tool of an arm: brought to a place and a direction by the joints.
    ctrl3d::core::ToolPoint toolPoint() const;
    void moveTool();
    // A component held by a joint, dragged with the mouse: the joint follows the cursor.
    bool dragJoint(const QVector3D& offset);
    void stopJointPlay();
    // Moves each component's run of the mesh from where the view has it
    // ('shown') to where it is in 'now'.
    void showComponents(const std::vector<ctrl3d::core::Component>& now,
                        std::vector<ctrl3d::core::Component>& shown);
    // Solves the mates for the given components and, when they hold, makes
    // the result the document's (one undo step). 'held' stays put if it can.
    bool applyAssembly(std::vector<ctrl3d::core::Component> components,
                       std::vector<ctrl3d::core::Mate> mates, ctrl3d::core::ComponentId held,
                       const char* name);
    void dragComponent(const QVector3D& offset);
    void finishComponentDrag();

    struct PendingMate {
        bool active = false;
        ctrl3d::core::Mate::Type type = ctrl3d::core::Mate::Type::Coincident;
        std::optional<ctrl3d::core::MateAnchor> first;
    };
    PendingMate m_pendingMate;
    struct PendingJoint {
        bool active = false;
        ctrl3d::core::Joint::Type type = ctrl3d::core::Joint::Type::Revolute;
        std::optional<ctrl3d::core::MateAnchor> axis;  // on the base component
    };
    PendingJoint m_pendingJoint;
    // A sheet metal command waiting for a click on the model: 1 an edge for an edge flange,
    // 2 for a hem; 3 a face to draw the line of a sketched bend on, 4 of a jog, 5 the outline of a form.
    int m_sheetPick = 0;
    // The sketch being drawn is the line of a sketched bend (1) or a jog (2), the outline of a
    // form (3) or of the sheet itself (4): the command goes on by itself when the sketch is confirmed.
    int m_bendAfterSketch = 0;
    QLabel* m_sheetHint = nullptr;
    std::vector<ctrl3d::core::Component> m_jointShown;  // where a joint preview has the components
    std::vector<ctrl3d::core::Joint> m_jointPreview;    // the values of that preview
    QTimer* m_jointTimer = nullptr;
    ctrl3d::core::JointId m_playedJoint = 0;
    QTimer* m_motionTimer = nullptr;
    double m_motionTime = -1.0;  // seconds into the motion being played; below 0 when none is
    QElapsedTimer m_motionClock;
    double m_motionFactor = 1.0;
    bool m_motionLoop = false;
    QWidget* m_timelinePanel = nullptr;
    MotionTimeline* m_timeline = nullptr;
    QLabel* m_timelineLabel = nullptr;
    QToolButton* m_timelinePlay = nullptr;
    QAction* m_timelineAction = nullptr;
    bool m_timelineWanted = false;
    QPointer<QDialog> m_toolWindow;
    std::function<void()> m_toolPick;  // what a click on the model is for, while Move Tool waits for one
    bool m_keepDirection = false;      // an arm dragged by its end keeps the direction of what is dragged
    ctrl3d::core::JointId m_draggedJoint = 0;
    double m_dragJointStart = 0.0;
    double m_dragJointTurn = 0.0;  // degrees turned since the drag began, counted through whole turns
    double m_dragJointValue = 0.0;
    QVector3D m_dragGrab;
    int m_motionTab = -1;
    std::vector<int> m_assemblyOnlyTabs;  // piping, HVAC, electrical, hydraulics
    std::vector<QToolBar*> m_ribbonBars;
    ctrl3d::geom::CollisionChecker m_collisions;
    std::string m_collisionKey;  // the components the checker knows
    std::vector<ctrl3d::geom::CollisionPair> m_collisionShown;
    bool m_collisionCheck = true;
    bool m_collisionStop = false;
    // An arm dragged by one of its links: the joints above it are solved so
    // that the grabbed point follows the cursor.
    ctrl3d::core::ComponentId m_reachTip = 0;
    std::array<double, 3> m_reachLocal = {0, 0, 0};
    ctrl3d::core::Transform m_reachStart;  // where the grabbed link stood, with the point as its origin
    std::vector<ctrl3d::core::Joint> m_reachJoints;
    double m_playStep = 0.0;
    QPointer<QDialog> m_rosWindow;  // the live link with ROS, while it is open
    QPointer<QDialog> m_robotLinkWindow;  // the live link with a robot controller, while it is open
    QPointer<QSlider> m_jointSlider;
    QPointer<QDoubleSpinBox> m_jointSpin;
    QPointer<QPushButton> m_jointPlay;
    // A component being dragged with the mouse: where everything was when the
    // drag began, and where the mates have put it since.
    ctrl3d::core::ComponentId m_dragged = 0;
    std::vector<ctrl3d::core::Component> m_dragStart;
    std::vector<ctrl3d::core::Component> m_dragNow;
    std::vector<ctrl3d::core::Component> m_dragShown;  // where the view has the components now
    std::vector<ctrl3d::geom::AssemblyPart> m_assemblyParts;  // where each lies in the mesh

    std::unique_ptr<ctrl3d::geom::AssemblyBuilder> m_assemblyBuilder;
    QTreeWidget* m_library = nullptr;        // the library panel
    QTreeWidgetItem* m_ownRoot = nullptr;    // "My parts" in it
    ctrl3d::geom::BuildCache m_buildCache;  // the part after every feature, from the last build
    std::vector<ctrl3d::core::ComponentId> m_faceComponent;  // per face of the shown mesh
    double m_assemblyVolume = 0.0;
    double m_assemblyMass = 0.0;
    int m_assemblyCounter = 0;
    int m_featuresTab = -1;  // ribbon tab indices
    int m_sketchTab = -1;
    int m_assemblyTab = -1;

    void stashCurrent();
    void loadSlot(int index);
    void switchTo(int index);
    void addDocument(ctrl3d::core::Document document, const QString& path);
    bool closeDocument(int index);
    bool isPristine() const;
    bool openFile(const QString& path);

    QTabWidget* m_ribbon = nullptr;
    QTreeWidget* m_tree = nullptr;
    QFormLayout* m_properties = nullptr;
    QSplitter* m_leftSplitter = nullptr;  // the tree above the parameters
    Viewport* m_viewport = nullptr;
    QStackedWidget* m_centre = nullptr;
    DrawingWidget* m_drawingWidget = nullptr;
    std::unique_ptr<ctrl3d::geom::DrawingBuilder> m_drawingBuilder;
    int m_sheet = 0;                       // the sheet shown of the open drawing
    ctrl3d::core::ViewId m_drawingView = 0; // the view chosen on it
    ctrl3d::core::AnnotationId m_drawingAnnotation = 0;  // the dimension or note chosen
    QAction* m_drawingDimensionAction = nullptr;
    QAction* m_drawingBaselineAction = nullptr;
    QAction* m_drawingChainAction = nullptr;
    QAction* m_drawingOrdinateAction = nullptr;
    QAction* m_drawingNoteAction = nullptr;
    QAction* m_drawingSurfaceAction = nullptr;
    QAction* m_drawingSectionAction = nullptr;
    QAction* m_drawingDetailAction = nullptr;
    QAction* m_drawingOffsetSectionAction = nullptr;
    QAction* m_drawingHalfSectionAction = nullptr;
    QAction* m_drawingAlignedSectionAction = nullptr;
    QAction* m_drawingAuxiliaryAction = nullptr;
    QAction* m_drawingBreakAction = nullptr;
    QAction* m_drawingHoleTableAction = nullptr;
    QAction* m_drawingGeometricAction = nullptr;
    QAction* m_drawingWeldAction = nullptr;
    QAction* m_drawingRevisionMarkAction = nullptr;
    QAction* m_drawingHoleCalloutAction = nullptr;
    QAction* m_drawingChamferAction = nullptr;
    QAction* m_drawingBrokenOutAction = nullptr;
    QAction* m_drawingCentreLineAction = nullptr;
    QAction* m_drawingWeldBeadAction = nullptr;
    QAction* m_drawingWeldSectionAction = nullptr;
    double m_lastWeldWidth = 4.0;
    std::vector<std::pair<QAction*, int>> m_drawingSketchTools;  // drawing by hand (DrawingWidget::Tool)
    ctrl3d::core::PaperLine m_lastSketchLine = ctrl3d::core::PaperLine::Visible;
    bool m_ownDwgConverter = false;  // CTRL3D_DWG_CONVERTER was set from the settings  // a new weld bead is as wide as the last one set
    QAction* m_drawingHideCentreAction = nullptr;
    QAction* m_drawingCropAction = nullptr;
    double m_lastBrokenOutDepth = 10.0;
    QAction* m_drawingDatumAction = nullptr;
    QAction* m_drawingBalloonAction = nullptr;
    QString m_lastSurface = QStringLiteral("Ra 3,2");
    ctrl3d::core::Annotation m_lastWeld;  // what the last welding symbol held, to start the next
    ctrl3d::core::Annotation m_lastGeometric;  // what the last geometric tolerance held, to start the next
    // What a view being placed will be once it is put down.
    struct PendingView {
        bool active = false;
        ctrl3d::core::DrawingView view;
        int sheet = 0;
    } m_pendingView;
    int m_drawingTab = -1;  // the Drawing tab of the ribbon
    std::vector<QAction*> m_drawingActions;  // its commands that need an open drawing
    int m_drawingCounter = 0;
    std::map<ctrl3d::core::FeatureId, QTreeWidgetItem*> m_items;
    std::vector<ctrl3d::core::FeatureId> m_shownSketches;  // order given to the viewport
    bool m_refreshing = false;

    QAction* m_undoAction = nullptr;
    QAction* m_redoAction = nullptr;
    QAction* m_sketchAction = nullptr;
    QAction* m_selectAction = nullptr;
    QAction* m_lineAction = nullptr;
    QAction* m_rectangleAction = nullptr;
    QAction* m_circleAction = nullptr;
    QAction* m_arcAction = nullptr;
    QAction* m_trimAction = nullptr;
    QAction* m_slotAction = nullptr;
    QAction* m_dimensionAction = nullptr;
    QAction* m_dxfAction = nullptr;

    struct IconAction {
        QAction* action;
        QString icon;
    };
    std::vector<IconAction> m_iconActions;
    // Every command, for the keyboard shortcuts; its id is its object name.
    std::vector<QAction*> m_commands;
    std::map<QString, QKeySequence> m_standardShortcuts;  // by command id
    void applyShortcuts();
    QLabel* m_unitLabel = nullptr;
    QLabel* m_sketchStateLabel = nullptr;  // "fully defined" and the like, while sketching
    void updateSketchState();
    // The small toolbar that appears next to what was clicked.
    QFrame* m_contextBar = nullptr;
    void showContextBar(const QPointF& position);
    void hideContextBar();
    QAction* command(const QString& id) const;  // the unit of length, in the status bar
};
