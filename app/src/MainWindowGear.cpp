// The gear designer: one gear, a pair or a planetary set worked out (ISO 21771 geometry, the cut
// involute and root, ISO 6336 rating) with the gears drawn in mesh, made into parts and an
// assembly, or the outline written for a cutting machine.

#include "MainWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabWidget>
#include <QTextBrowser>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <initializer_list>

#include "ctrl3d/core/Gear.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/GearFiles.h"

namespace gr = ctrl3d::core::gear;

namespace {

// The gears as they mesh, seen along their axes: each outline filled, the first one darker; with
// one gear, beside it its section through the axis as a drawing shows it (hatched, the axis and the
// reference circle dash-dotted).
class GearPreview : public QWidget {
public:
    explicit GearPreview(QWidget* parent) : QWidget(parent) { setMinimumSize(420, 420); }
    void show(std::vector<gr::Placed> gears, const gr::Spec* single = nullptr) {
        m_paths.clear();
        m_section = QPainterPath();
        m_axis = {};
        m_dark = 1;
        if (std::any_of(gears.begin(), gears.end(), [](const gr::Placed& g) {
                return g.gear.kind == gr::Kind::Worm || g.gear.kind == gr::Kind::WormWheel;
            })) {
            wormView(gears);
            update();
            return;
        }
        if (std::any_of(gears.begin(), gears.end(), [](const gr::Placed& g) { return g.gear.kind == gr::Kind::Bevel; })) {
            bevelView(gears);
            m_dark = 2;
            update();
            return;
        }
        for (const gr::Placed& g : gears) {
            QPainterPath path;
            path.setFillRule(Qt::OddEvenFill);
            if (!gr::problem(g.gear).empty()) continue;
            const ctrl3d::core::Profile p = gr::outline(g.gear, 0.01);
            const auto add = [&](const ctrl3d::core::Loop& loop) {
                const std::vector<ctrl3d::core::Point2> points =
                    loop.isCircle ? ctrl3d::core::outline(loop, 0.02) : loop.points;
                for (std::size_t i = 0; i < points.size(); ++i) {
                    const auto m = g.placement.apply({points[i].x, points[i].y, 0.0});
                    if (i == 0) path.moveTo(m[0], -m[1]);
                    else path.lineTo(m[0], -m[1]);
                }
                path.closeSubpath();
            };
            add(p.outer);
            for (const auto& hole : p.holes) add(hole);
            // The web's lightening holes.
            const gr::Body b = gr::body(g.gear);
            for (int i = 0; i < b.webHoles; ++i) {
                const double a = M_PI / 2.0 + 2.0 * M_PI * (i + 0.5) / b.webHoles;
                const auto m = g.placement.apply({b.webHoleCircle / 2.0 * std::cos(a), b.webHoleCircle / 2.0 * std::sin(a), 0.0});
                path.addEllipse(QPointF(m[0], -m[1]), b.webHoleDiameter / 2.0, b.webHoleDiameter / 2.0);
            }
            m_paths.push_back(path);
        }
        if (single != nullptr && single->kind == gr::Kind::External && gr::problem(*single).empty()) {
            sectionOf(*single);
        }
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.fillRect(rect(), Qt::white);
        if (m_paths.empty()) return;
        QRectF box;
        for (const auto& p : m_paths) box = box.united(p.boundingRect());
        const bool section = !m_section.isEmpty();
        QRectF all = box;
        const double gap = 0.25 * box.height();
        QRectF sectionBox;
        if (section) {
            sectionBox = m_section.boundingRect();
            all = box.united(sectionBox.translated(box.right() + gap - sectionBox.left(), 0.0));
        }
        const double scale = 0.92 * std::min(width() / all.width(), height() / all.height());
        painter.translate(width() / 2.0, height() / 2.0);
        painter.scale(scale, scale);
        painter.translate(-all.center());
        QPen pen(QColor(20, 20, 20));
        pen.setCosmetic(true);
        pen.setWidthF(1.2);
        painter.setPen(pen);
        for (std::size_t i = 0; i < m_paths.size(); ++i) {
            painter.setBrush(static_cast<int>(i) < m_dark ? QColor(160, 165, 172) : QColor(214, 217, 221));
            painter.drawPath(m_paths[i]);
        }
        if (!section) {
            // Bevel gears: their axes and pitch cones over the sections.
            QPen thin(QColor(40, 40, 40));
            thin.setCosmetic(true);
            thin.setWidthF(0.8);
            thin.setStyle(Qt::DashDotLine);
            painter.setPen(thin);
            painter.setBrush(Qt::NoBrush);
            for (const QLineF& line : m_axis) painter.drawLine(line);
            return;
        }
        painter.translate(box.right() + gap - sectionBox.left(), 0.0);
        QBrush hatch(QColor(60, 60, 60), Qt::BDiagPattern);
        hatch.setTransform(QTransform::fromScale(1.0 / scale, 1.0 / scale));
        painter.setBrush(Qt::white);
        painter.drawPath(m_section);
        painter.setBrush(hatch);
        painter.drawPath(m_section);
        QPen thin(QColor(40, 40, 40));
        thin.setCosmetic(true);
        thin.setWidthF(0.8);
        thin.setStyle(Qt::DashDotLine);
        painter.setPen(thin);
        painter.setBrush(Qt::NoBrush);
        for (const QLineF& line : m_axis) painter.drawLine(line);
    }

private:
    // A worm and its wheel seen along the wheel's axis: the wheel's teeth in its middle plane, the
    // worm's axial section (its threads as a rack) below it.
    void wormView(const std::vector<gr::Placed>& gears) {
        for (const gr::Placed& g : gears) {
            if (!gr::problem(g.gear).empty()) continue;
            const gr::WormGeometry w = gr::worm(g.gear);
            if (g.gear.kind == gr::Kind::WormWheel) {
                const gr::Spec h = gr::wormWheelAsHelical(g.gear);
                // Its section in the middle plane: the helical gear's, its tips back to the throat.
                gr::Spec mid = h;
                mid.addendum = (w.wheelThroat - w.wheelPitch) / (2.0 * h.module) - h.shift;
                const ctrl3d::core::Profile p = gr::profile(mid);
                const auto o = g.placement.apply({0.0, 0.0, g.gear.width / 2.0});
                const double turn = std::atan2(g.placement.apply({1.0, 0.0, 0.0})[1] - g.placement.apply({0.0, 0.0, 0.0})[1],
                                               g.placement.apply({1.0, 0.0, 0.0})[0] - g.placement.apply({0.0, 0.0, 0.0})[0]);
                const double c = std::cos(turn), sn = std::sin(turn);
                QPainterPath path;
                const auto add = [&](const ctrl3d::core::Loop& loop) {
                    QPolygonF poly;
                    for (const auto& q : loop.points) poly << QPointF(o[0] + q.x * c - q.y * sn, -(o[1] + q.x * sn + q.y * c));
                    path.addPolygon(poly);
                    path.closeSubpath();
                };
                add(p.outer);
                for (const auto& hole : p.holes) add(hole);
                path.setFillRule(Qt::OddEvenFill);
                m_paths.push_back(path);
                m_axis.push_back(QLineF(o[0] - 5.0, -o[1], o[0] + 5.0, -o[1]));
            } else {
                // The worm along X: its core and, top and bottom, its threads' axial section.
                const auto o = g.placement.apply({0.0, 0.0, 0.0});
                const double half = g.gear.width / 2.0, ra = w.wormTip / 2.0, rf = w.wormRoot / 2.0, r1 = w.wormPitch / 2.0;
                const double ta = std::tan(g.gear.pressureAngle * M_PI / 180.0), px = w.axialPitch;
                QPolygonF top, bottom;
                for (const double side : {1.0, -1.0}) {
                    QPolygonF& poly = side > 0 ? top : bottom;
                    // Threads in the plane of the axes: on top at x = k px, below half a pitch on for an odd start count.
                    const double offset = side > 0 ? 0.0 : (g.gear.teeth % 2 == 1 ? px / 2.0 : 0.0);
                    poly << QPointF(o[0] - half, -(o[1] + side * rf));
                    for (double x = -half - px + std::fmod(offset + 100.0 * px, px); x < half + px; x += px) {
                        const double a0 = x - px / 4.0 - (r1 - rf) * ta, a1 = x - px / 4.0 + (ra - r1) * ta;
                        const double b1 = x + px / 4.0 - (ra - r1) * ta, b0 = x + px / 4.0 + (r1 - rf) * ta;
                        for (const auto& [px0, r] : {std::pair{a0, rf}, std::pair{a1, ra}, std::pair{b1, ra}, std::pair{b0, rf}}) {
                            poly << QPointF(o[0] + std::clamp(px0, -half, half), -(o[1] + side * r));
                        }
                    }
                    poly << QPointF(o[0] + half, -(o[1] + side * rf));
                }
                QPolygonF body = top;
                for (auto it = bottom.rbegin(); it != bottom.rend(); ++it) body << *it;
                QPainterPath path;
                path.addPolygon(body);
                path.closeSubpath();
                m_paths.insert(m_paths.begin(), path);
                m_axis.push_back(QLineF(o[0] - half - 5.0, -o[1], o[0] + half + 5.0, -o[1]));
            }
        }
    }

    // Bevel gears in the plane of their axes (X across, Z up): each one's section through its axis,
    // its pitch cone and axis dash-dotted, all meeting at the apex.
    void bevelView(const std::vector<gr::Placed>& gears) {
        for (const gr::Placed& g : gears) {
            if (!gr::problem(g.gear).empty()) continue;
            const gr::BevelGeometry bv = gr::bevel(g.gear);
            const gr::Body b = gr::body(g.gear);
            const double d = bv.pitchAngle * M_PI / 180.0, sd = std::sin(d), cd = std::cos(d);
            const double re = bv.coneDistance, ri = bv.innerConeDistance, toe = ri / re, m = g.gear.module;
            const auto along = [&](double r0, double t) { return std::pair{r0 * sd + t * cd, r0 * cd - t * sd}; };
            const double hole = g.gear.bore / 2.0;
            std::vector<std::pair<double, double>> half;  // (radius, height)
            half.push_back({hole, bv.front});
            half.push_back(along(ri, -bv.dedendum * toe));
            half.push_back(along(ri, bv.addendum * toe));
            half.push_back(along(re, bv.addendum));
            half.push_back(along(re, -(bv.dedendum + m)));
            if (b.frontHub > 0.0 && b.hubDiameter > 0.0) {
                half.push_back({b.hubDiameter / 2.0, bv.back});
                half.push_back({b.hubDiameter / 2.0, bv.back + b.frontHub});
                half.push_back({hole, bv.back + b.frontHub});
            } else {
                half.push_back({hole, bv.back});
            }
            // The gear's axis in the plane of the axes, and the radius across it in that plane.
            const auto o = g.placement.apply({0.0, 0.0, 0.0}), tip = g.placement.apply({0.0, 0.0, 1.0});
            const double ax = tip[0] - o[0], az = tip[2] - o[2];
            const auto map = [&](double r, double z) { return QPointF(o[0] + r * az + z * ax, -(o[2] - r * ax + z * az)); };
            for (const double side : {1.0, -1.0}) {
                QPolygonF poly;
                for (const auto& [r, z] : half) poly << map(side * r, z);
                QPainterPath path;
                path.addPolygon(poly);
                path.closeSubpath();
                m_paths.push_back(path);
            }
            m_axis.push_back(QLineF(map(0.0, 0.0), map(0.0, bv.back + b.frontHub + 5.0)));
            for (const double side : {1.0, -1.0}) m_axis.push_back(QLineF(map(0.0, 0.0), map(side * re * sd, re * cd)));
        }
    }

    // The section through the axis, the gear's axis horizontal: both halves of the half section.
    void sectionOf(const gr::Spec& g) {
        const gr::Body b = gr::body(g);
        const gr::Geometry geo = gr::geometry(g);
        const double ra = geo.tip / 2.0, rh = b.hubDiameter / 2.0;
        const double low = b.from - b.backHub, high = b.to + b.frontHub;
        double inner = 0.0;
        const ctrl3d::core::Loop hole = gr::shaftLoop(g);
        if (hole.isCircle) inner = hole.radius;
        for (const auto& q : hole.points) inner = inner > 0.0 ? std::min(inner, std::hypot(q.x, q.y)) : std::hypot(q.x, q.y);
        const double ct = g.toothChamfer, cb = inner > 0.0 ? g.boreChamfer : 0.0, ch = g.hubChamfer;
        const double recess = g.web ? (g.width - b.webThickness) / 2.0 : 0.0;
        QPolygonF half;  // (height, radius): the axis horizontal
        const auto put = [&](double r, double z) { half << QPointF(z, -r); };
        put(inner + cb, low);
        if (b.backHub > 0.0) {
            put(rh - ch, low);
            put(rh, low + ch);
            put(rh, b.from);
        }
        if (g.web) {
            put(b.webInner / 2.0, b.from);
            put(b.webInner / 2.0, b.from + recess);
            put(b.webOuter / 2.0, b.from + recess);
            put(b.webOuter / 2.0, b.from);
        }
        put(ra - ct, b.from);
        put(ra, b.from + ct);
        put(ra, b.to - ct);
        put(ra - ct, b.to);
        if (g.web) {
            put(b.webOuter / 2.0, b.to);
            put(b.webOuter / 2.0, b.to - recess);
            put(b.webInner / 2.0, b.to - recess);
            put(b.webInner / 2.0, b.to);
        }
        if (b.frontHub > 0.0) {
            put(rh, b.to);
            put(rh, high - ch);
            put(rh - ch, high);
        }
        put(inner + cb, high);
        put(inner, high - cb);
        put(inner, low + cb);
        m_section.addPolygon(half);
        m_section.closeSubpath();
        QPolygonF other;
        for (const QPointF& p : half) other << QPointF(p.x(), -p.y());
        m_section.addPolygon(other);
        m_section.closeSubpath();
        // The axis, and the reference circle's line on both sides.
        const double rp = geo.reference / 2.0;
        m_axis.push_back(QLineF(low - 3.0, 0.0, high + 3.0, 0.0));
        m_axis.push_back(QLineF(b.from - 2.0, -rp, b.to + 2.0, -rp));
        m_axis.push_back(QLineF(b.from - 2.0, rp, b.to + 2.0, rp));
    }

    std::vector<QPainterPath> m_paths;
    QPainterPath m_section;
    std::vector<QLineF> m_axis;
    int m_dark = 1;  // how many paths are the first gear's
};

// The fields of one gear.
struct GearFields {
    QComboBox* kind = nullptr;
    QDoubleSpinBox* module = nullptr;
    QSpinBox* teeth = nullptr;
    QDoubleSpinBox* pressure = nullptr;
    QDoubleSpinBox* helix = nullptr;
    QDoubleSpinBox* shift = nullptr;
    QDoubleSpinBox* width = nullptr;
    QDoubleSpinBox* thinning = nullptr;
    QDoubleSpinBox* bore = nullptr;
    QDoubleSpinBox* rim = nullptr;
    QDoubleSpinBox* addendum = nullptr;
    QDoubleSpinBox* dedendum = nullptr;
    QDoubleSpinBox* rootRadius = nullptr;
    // The body.
    QComboBox* direction = nullptr;
    QComboBox* shaft = nullptr;
    QDoubleSpinBox* flat = nullptr;
    QComboBox* series = nullptr;
    QDoubleSpinBox* splineModule = nullptr;
    QComboBox* hub = nullptr;
    QDoubleSpinBox* hubDiameter = nullptr;
    QDoubleSpinBox* hubLength = nullptr;
    QComboBox* setScrew = nullptr;
    QDoubleSpinBox* setScrewAngle = nullptr;
    QDoubleSpinBox* toothChamfer = nullptr;
    QDoubleSpinBox* boreChamfer = nullptr;
    QDoubleSpinBox* hubChamfer = nullptr;
    QCheckBox* web = nullptr;
    QDoubleSpinBox* webThickness = nullptr;
    QDoubleSpinBox* rimThickness = nullptr;
    QSpinBox* webHoles = nullptr;
    QDoubleSpinBox* webHoleDiameter = nullptr;
    QSpinBox* rackHoles = nullptr;
    QComboBox* rackScrew = nullptr;
    QSpinBox* mateTeeth = nullptr;       // a bevel gear's mate
    QDoubleSpinBox* shaftAngle = nullptr;
    QDoubleSpinBox* quotient = nullptr;  // a worm's and its wheel's q

    gr::Spec spec() const {
        gr::Spec g;
        g.kind = static_cast<gr::Kind>(kind->currentIndex());
        g.module = module->value();
        g.teeth = teeth->value();
        g.pressureAngle = pressure->value();
        g.helixAngle = helix->value();
        g.shift = shift->value();
        g.width = width->value();
        g.thinning = thinning->value();
        g.bore = bore->value();
        g.rim = rim->value();
        g.addendum = addendum->value();
        g.dedendum = dedendum->value();
        g.rootRadius = rootRadius->value();
        static const double screws[] = {0, 3, 4, 5, 6, 8, 10, 12, 16};
        g.direction = static_cast<gr::Direction>(direction->currentIndex());
        g.shaft = static_cast<gr::Shaft>(shaft->currentIndex());
        g.flat = flat->value();
        g.splineSeries = series->currentIndex();
        g.splineModule = splineModule->value();
        g.hub = static_cast<gr::Hub>(hub->currentIndex());
        g.hubDiameter = hubDiameter->value();
        g.hubLength = hubLength->value();
        g.setScrew = screws[std::max(0, setScrew->currentIndex())];
        g.setScrewAngle = setScrewAngle->value();
        g.toothChamfer = toothChamfer->value();
        g.boreChamfer = boreChamfer->value();
        g.hubChamfer = hubChamfer->value();
        g.web = web->isChecked();
        g.webThickness = webThickness->value();
        g.rimThickness = rimThickness->value();
        g.webHoles = webHoles->value();
        g.webHoleDiameter = webHoleDiameter->value();
        g.rackHoles = rackHoles->value();
        g.rackScrew = screws[std::max(0, rackScrew->currentIndex())];
        g.mateTeeth = mateTeeth->value();
        g.shaftAngle = shaftAngle->value();
        g.diameterQuotient = quotient->value();
        if (g.kind == gr::Kind::Worm || g.kind == gr::Kind::WormWheel) g.helixAngle = 0.0;
        return g;
    }
    // Which of the body's fields mean something for this kind and shaft.
    void enable() const {
        const int k = kind->currentIndex();
        const bool rack = k == 2, bevel = k == 3, wormed = k == 4, wheel = k == 5;
        const bool external = k == 0 || wheel;  // a worm wheel's body is a helical gear's
        for (QWidget* w : std::initializer_list<QWidget*>{shaft, hub, hubDiameter, hubLength, setScrew, setScrewAngle,
                                                          toothChamfer, boreChamfer, hubChamfer, web, webThickness,
                                                          rimThickness, webHoles, webHoleDiameter, bore}) {
            w->setEnabled(external);
        }
        // A bevel gear: a hole and a hub on its back; no web or chamfers; straight or spiral teeth.
        for (QWidget* w : std::initializer_list<QWidget*>{shaft, bore, hub, hubDiameter, hubLength, setScrew, setScrewAngle}) {
            if (bevel) w->setEnabled(true);
        }
        mateTeeth->setEnabled(bevel || wormed || wheel);
        shaftAngle->setEnabled(bevel);
        quotient->setEnabled(wormed || wheel);
        if (wormed || wheel) helix->setEnabled(false);
        if (wormed) {
            // A worm: a hole and shaft stubs (the hub's choice and size).
            for (QWidget* w : std::initializer_list<QWidget*>{shaft, bore, hub, hubDiameter, hubLength}) w->setEnabled(true);
        }
        direction->setEnabled(external || rack);
        rackHoles->setEnabled(rack);
        rackScrew->setEnabled(rack);
        const auto s = static_cast<gr::Shaft>(shaft->currentIndex());
        const bool holed = external || bevel;
        flat->setEnabled(holed && (s == gr::Shaft::DFlat || s == gr::Shaft::DoubleD));
        series->setEnabled(holed && s == gr::Shaft::SplineIso14);
        splineModule->setEnabled(holed && s == gr::Shaft::SplineDin5480);
        const bool hubbed = holed && hub->currentIndex() != 0;
        hubDiameter->setEnabled(hubbed);
        hubLength->setEnabled(hubbed);
        hubChamfer->setEnabled(hubbed && !bevel);
        const bool webbed = external && web->isChecked();
        webThickness->setEnabled(webbed);
        rimThickness->setEnabled(webbed);
        webHoles->setEnabled(webbed);
        webHoleDiameter->setEnabled(webbed && webHoles->value() > 0);
        setScrewAngle->setEnabled(holed && setScrew->currentIndex() > 0);
    }
};

QDoubleSpinBox* spin(QWidget* parent, double low, double high, double value, int decimals, const QString& suffix = {}) {
    auto* s = new QDoubleSpinBox(parent);
    s->setRange(low, high);
    s->setDecimals(decimals);
    s->setValue(value);
    if (!suffix.isEmpty()) s->setSuffix(suffix);
    return s;
}

QString fixed(double v, int digits = 3) { return QString::number(v, 'f', digits); }

}  // namespace

QStringList MainWindow::gearDirections() {
    return {tr("From the plane"), tr("Back from the plane"), tr("Both sides of the plane")};
}

QStringList MainWindow::gearShafts() {
    return {tr("Round bore"), tr("Keyway (DIN 6885)"), tr("Two keyways"), tr("D flat"), tr("Double D"), tr("Square"),
            tr("Hexagon"), tr("Straight spline (ISO 14)"), tr("Involute spline (DIN 5480)")};
}

QStringList MainWindow::gearHubs() { return {tr("None"), tr("On the front"), tr("On the back"), tr("On both sides")}; }

QStringList MainWindow::gearScrews(bool setScrew) {
    return {setScrew ? tr("None") : tr("By the module"), QStringLiteral("M3"), QStringLiteral("M4"), QStringLiteral("M5"),
            QStringLiteral("M6"), QStringLiteral("M8"), QStringLiteral("M10"), QStringLiteral("M12"), QStringLiteral("M16")};
}

void MainWindow::gearDesigner(const QString& mode) {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Gear Designer"));
    dialog.resize(1180, 760);
    auto* top = new QHBoxLayout(&dialog);
    auto* left = new QVBoxLayout;
    top->addLayout(left, 0);
    auto* modes = new QComboBox(&dialog);
    modes->addItems({tr("One gear"), tr("Gear pair"), tr("Planetary set")});
    left->addWidget(modes);

    const auto gearBox = [&](const QString& title, int teeth, int kind, bool kinds) {
        auto* box = new QGroupBox(title, &dialog);
        auto* form = new QFormLayout;
        GearFields f;
        f.kind = new QComboBox(box);
        f.kind->addItems({tr("External"), tr("Internal (ring)"), tr("Rack"), tr("Bevel"), tr("Worm (ZA)"), tr("Worm wheel")});
        f.kind->setCurrentIndex(kind);
        f.kind->setEnabled(kinds);
        form->addRow(tr("Kind:"), f.kind);
        f.module = spin(box, 0.05, 100.0, 2.0, 3, tr(" mm"));
        form->addRow(tr("Module mn:"), f.module);
        f.teeth = new QSpinBox(box);
        f.teeth->setRange(1, 2000);
        f.teeth->setValue(teeth);
        form->addRow(tr("Teeth z:"), f.teeth);
        f.pressure = spin(box, 10.0, 35.0, 20.0, 2, QStringLiteral("°"));
        form->addRow(tr("Pressure angle αn:"), f.pressure);
        f.helix = spin(box, -45.0, 45.0, 0.0, 3, QStringLiteral("°"));
        f.helix->setToolTip(tr("Above zero a right-hand helix, below zero a left-hand one"));
        form->addRow(tr("Helix angle β:"), f.helix);
        f.shift = spin(box, -3.0, 3.0, 0.0, 4);
        form->addRow(tr("Profile shift x:"), f.shift);
        f.width = spin(box, 0.1, 5000.0, 20.0, 2, tr(" mm"));
        form->addRow(tr("Face width b:"), f.width);
        f.thinning = spin(box, -1.0, 5.0, 0.0, 3, tr(" mm"));
        f.thinning->setToolTip(tr("How much thinner each tooth is cut than the nominal one, for backlash"));
        form->addRow(tr("Tooth thinning:"), f.thinning);
        f.rim = spin(box, 0.0, 10000.0, 0.0, 2, tr(" mm"));
        f.rim->setToolTip(tr("A ring: its outer diameter (0: six modules below the root); a rack: its height under the root"));
        form->addRow(tr("Ring outside / rack height:"), f.rim);
        f.addendum = spin(box, 0.3, 2.0, kind == 1 ? 0.8 : 1.0, 3, QStringLiteral(" mn"));
        form->addRow(tr("Addendum haP*:"), f.addendum);
        f.dedendum = spin(box, 0.5, 2.5, 1.25, 3, QStringLiteral(" mn"));
        form->addRow(tr("Dedendum hfP*:"), f.dedendum);
        f.rootRadius = spin(box, 0.0, 0.6, 0.38, 3, QStringLiteral(" mn"));
        form->addRow(tr("Root radius ρfP*:"), f.rootRadius);
        f.mateTeeth = new QSpinBox(box);
        f.mateTeeth->setRange(0, 2000);
        f.mateTeeth->setValue(40);
        f.mateTeeth->setToolTip(tr("A bevel gear: the mate's number of teeth, for its pitch cone"));
        form->addRow(tr("Bevel: mate's teeth:"), f.mateTeeth);
        f.shaftAngle = spin(box, 10.0, 170.0, 90.0, 2, QStringLiteral("°"));
        f.shaftAngle->setToolTip(tr("A bevel gear: the angle between the two shafts"));
        form->addRow(tr("Bevel: shaft angle Σ:"), f.shaftAngle);
        f.quotient = spin(box, 5.0, 25.0, 10.0, 2, QString());
        f.quotient->setToolTip(tr("A worm and its wheel: the worm's diameter over the axial module (DIN 3976: 6 ... 20)"));
        form->addRow(tr("Worm: diameter quotient q:"), f.quotient);
        // The body, on a tab of its own.
        auto* bodyPage = new QWidget(box);
        auto* bodyForm = new QFormLayout(bodyPage);
        f.direction = new QComboBox(bodyPage);
        f.direction->addItems(MainWindow::gearDirections());
        bodyForm->addRow(tr("Direction:"), f.direction);
        f.shaft = new QComboBox(bodyPage);
        f.shaft->addItems(MainWindow::gearShafts());
        bodyForm->addRow(tr("Shaft:"), f.shaft);
        f.bore = spin(bodyPage, 0.0, 5000.0, 0.0, 2, tr(" mm"));
        f.bore->setToolTip(tr("The shaft's diameter; a square or a hexagon: across flats; ISO 14: the minor diameter d; "
                              "DIN 5480: the reference diameter dB. 0: no hole."));
        bodyForm->addRow(tr("Shaft size:"), f.bore);
        f.flat = spin(bodyPage, 0.0, 5000.0, 0.0, 2, tr(" mm"));
        f.flat->setSpecialValueText(tr("Usual"));
        bodyForm->addRow(tr("Across the flat(s):"), f.flat);
        f.series = new QComboBox(bodyPage);
        f.series->addItems({tr("Light"), tr("Medium")});
        bodyForm->addRow(tr("ISO 14 series:"), f.series);
        f.splineModule = spin(bodyPage, 0.0, 20.0, 0.0, 2, tr(" mm"));
        f.splineModule->setSpecialValueText(tr("Usual"));
        bodyForm->addRow(tr("DIN 5480 module:"), f.splineModule);
        f.hub = new QComboBox(bodyPage);
        f.hub->addItems(MainWindow::gearHubs());
        bodyForm->addRow(tr("Hub:"), f.hub);
        f.hubDiameter = spin(bodyPage, 0.0, 5000.0, 0.0, 2, tr(" mm"));
        f.hubDiameter->setSpecialValueText(tr("Usual"));
        bodyForm->addRow(tr("Hub diameter:"), f.hubDiameter);
        f.hubLength = spin(bodyPage, 0.0, 5000.0, 0.0, 2, tr(" mm"));
        f.hubLength->setSpecialValueText(tr("Usual"));
        bodyForm->addRow(tr("Hub length:"), f.hubLength);
        f.setScrew = new QComboBox(bodyPage);
        f.setScrew->addItems(MainWindow::gearScrews(true));
        bodyForm->addRow(tr("Set screw:"), f.setScrew);
        f.setScrewAngle = spin(bodyPage, -360.0, 360.0, 0.0, 1, QStringLiteral("°"));
        f.setScrewAngle->setToolTip(tr("Where it points, from the keyway"));
        bodyForm->addRow(tr("Set screw angle:"), f.setScrewAngle);
        f.toothChamfer = spin(bodyPage, 0.0, 50.0, 0.0, 2, tr(" mm"));
        bodyForm->addRow(tr("Tooth chamfer:"), f.toothChamfer);
        f.boreChamfer = spin(bodyPage, 0.0, 50.0, 0.0, 2, tr(" mm"));
        bodyForm->addRow(tr("Bore chamfer:"), f.boreChamfer);
        f.hubChamfer = spin(bodyPage, 0.0, 50.0, 0.0, 2, tr(" mm"));
        bodyForm->addRow(tr("Hub chamfer:"), f.hubChamfer);
        f.web = new QCheckBox(tr("Recessed web"), bodyPage);
        bodyForm->addRow(tr("Web:"), f.web);
        f.webThickness = spin(bodyPage, 0.0, 5000.0, 0.0, 2, tr(" mm"));
        f.webThickness->setSpecialValueText(tr("Usual"));
        bodyForm->addRow(tr("Web thickness:"), f.webThickness);
        f.rimThickness = spin(bodyPage, 0.0, 5000.0, 0.0, 2, tr(" mm"));
        f.rimThickness->setSpecialValueText(tr("Usual"));
        bodyForm->addRow(tr("Rim under the root:"), f.rimThickness);
        f.webHoles = new QSpinBox(bodyPage);
        f.webHoles->setRange(0, 36);
        bodyForm->addRow(tr("Lightening holes:"), f.webHoles);
        f.webHoleDiameter = spin(bodyPage, 0.0, 5000.0, 0.0, 2, tr(" mm"));
        f.webHoleDiameter->setSpecialValueText(tr("As large as fits"));
        bodyForm->addRow(tr("Lightening hole diameter:"), f.webHoleDiameter);
        f.rackHoles = new QSpinBox(bodyPage);
        f.rackHoles->setRange(0, 100);
        bodyForm->addRow(tr("Rack: mounting holes:"), f.rackHoles);
        f.rackScrew = new QComboBox(bodyPage);
        f.rackScrew->addItems(MainWindow::gearScrews(false));
        bodyForm->addRow(tr("Their screws:"), f.rackScrew);
        auto* tabs = new QTabWidget(box);
        auto* teethPage = new QWidget(box);
        teethPage->setLayout(form);
        tabs->addTab(teethPage, tr("Teeth"));
        tabs->addTab(bodyPage, tr("Body"));
        auto* outerLayout = new QVBoxLayout(box);
        outerLayout->addWidget(tabs);
        return std::make_pair(box, f);
    };

    auto* stack = new QStackedWidget(&dialog);
    left->addWidget(stack, 1);
    // One gear.
    auto onePair = gearBox(tr("Gear"), 20, mode == QStringLiteral("internal") ? 1 : mode == QStringLiteral("rack") ? 2 : 0, true);
    const GearFields one = onePair.second;
    stack->addWidget(onePair.first);
    // A pair.
    auto* pairPage = new QWidget(&dialog);
    auto* pairLayout = new QHBoxLayout(pairPage);
    pairLayout->setContentsMargins(0, 0, 0, 0);
    const auto pinionPair = gearBox(tr("Pinion"), 19, 0, false);
    const auto wheelPair = gearBox(tr("Wheel"), 43, 0, true);
    const GearFields pinion = pinionPair.second;
    const GearFields wheel = wheelPair.second;
    // The wheel takes the pinion's module, pressure angle and helix.
    for (QWidget* same : {static_cast<QWidget*>(wheel.module), static_cast<QWidget*>(wheel.pressure), static_cast<QWidget*>(wheel.helix)}) {
        same->setEnabled(false);
        same->setToolTip(tr("As the pinion's"));
    }
    pairLayout->addWidget(pinionPair.first);
    auto* wheelSide = new QVBoxLayout;
    wheelSide->addWidget(wheelPair.first);
    auto* loadBox = new QGroupBox(tr("Mounting and load"), pairPage);
    auto* load = new QFormLayout(loadBox);
    auto* centre = spin(loadBox, 0.0, 100000.0, 0.0, 3, tr(" mm"));
    centre->setToolTip(tr("0: the one the shifts give"));
    load->addRow(tr("Centre distance:"), centre);
    auto* fit = new QPushButton(tr("Fit Shifts to It"), loadBox);
    load->addRow(fit);
    auto* torque = spin(loadBox, 0.0, 1e7, 0.0, 2, tr(" N·m"));
    load->addRow(tr("Torque on the pinion:"), torque);
    auto* speed = spin(loadBox, 0.0, 1e6, 1450.0, 0, tr(" rpm"));
    load->addRow(tr("Pinion speed:"), speed);
    auto* material1 = new QComboBox(loadBox);
    auto* material2 = new QComboBox(loadBox);
    for (const gr::Material& m : gr::materials()) {
        material1->addItem(QString::fromStdString(m.name));
        material2->addItem(QString::fromStdString(m.name));
    }
    load->addRow(tr("Pinion material:"), material1);
    load->addRow(tr("Wheel material:"), material2);
    auto* application = spin(loadBox, 1.0, 3.0, 1.0, 2);
    load->addRow(tr("Application factor KA:"), application);
    auto* quality = new QSpinBox(loadBox);
    quality->setRange(6, 12);
    quality->setValue(7);
    load->addRow(tr("Accuracy grade (ISO 1328):"), quality);
    wheelSide->addWidget(loadBox);
    pairLayout->addLayout(wheelSide);
    stack->addWidget(pairPage);
    // A planetary set.
    auto* planetBox = new QGroupBox(tr("Planetary set"), &dialog);
    auto* planetForm = new QFormLayout(planetBox);
    const auto teethSpin = [&](int v) {
        auto* s = new QSpinBox(planetBox);
        s->setRange(4, 1000);
        s->setValue(v);
        return s;
    };
    auto* sun = teethSpin(20);
    auto* planet = teethSpin(16);
    auto* ring = teethSpin(52);
    auto* planets = new QSpinBox(planetBox);
    planets->setRange(1, 12);
    planets->setValue(3);
    planetForm->addRow(tr("Sun teeth:"), sun);
    planetForm->addRow(tr("Planet teeth:"), planet);
    planetForm->addRow(tr("Ring teeth:"), ring);
    planetForm->addRow(tr("Planets:"), planets);
    auto* pModule = spin(planetBox, 0.05, 50.0, 1.0, 3, tr(" mm"));
    planetForm->addRow(tr("Module mn:"), pModule);
    auto* pWidth = spin(planetBox, 0.1, 2000.0, 10.0, 2, tr(" mm"));
    planetForm->addRow(tr("Face width b:"), pWidth);
    auto* pThin = spin(planetBox, 0.0, 2.0, 0.03, 3, tr(" mm"));
    planetForm->addRow(tr("Tooth thinning:"), pThin);
    auto* ringAdd = spin(planetBox, 0.3, 1.0, 0.8, 3, QStringLiteral(" mn"));
    planetForm->addRow(tr("Ring addendum:"), ringAdd);
    auto* held = new QComboBox(planetBox);
    held->addItems({tr("Ring gear (sun in, carrier out)"), tr("Carrier (sun in, ring out)"), tr("Sun (ring in, carrier out)")});
    held->setToolTip(tr("The member that stands still in the assembly; the others turn on their joints"));
    planetForm->addRow(tr("Held:"), held);
    stack->addWidget(planetBox);

    auto* right = new QVBoxLayout;
    top->addLayout(right, 1);
    auto* preview = new GearPreview(&dialog);
    right->addWidget(preview, 3);
    auto* report = new QTextBrowser(&dialog);
    right->addWidget(report, 2);
    auto* buttons = new QHBoxLayout;
    auto* makeParts = new QPushButton(tr("Create Part"), &dialog);
    auto* dxf = new QPushButton(tr("Export DXF..."), &dialog);
    auto* close = new QPushButton(tr("Close"), &dialog);
    buttons->addWidget(makeParts);
    buttons->addWidget(dxf);
    buttons->addStretch(1);
    buttons->addWidget(close);
    right->addLayout(buttons);
    connect(close, &QPushButton::clicked, &dialog, &QDialog::reject);

    // The pinion takes the wheel's module, pressure angle and (opposite or same) helix.
    const auto pairOf = [&] {
        gr::Pair pair;
        pair.pinion = pinion.spec();
        pair.wheel = wheel.spec();
        pair.wheel.module = pair.pinion.module;
        pair.wheel.pressureAngle = pair.pinion.pressureAngle;
        pair.wheel.helixAngle = pair.wheel.kind == gr::Kind::External ? -pair.pinion.helixAngle : pair.pinion.helixAngle;
        pinion.kind->setCurrentIndex(pair.wheel.kind == gr::Kind::Bevel ? 3 : pair.wheel.kind == gr::Kind::WormWheel ? 4 : 0);
        if (pair.wheel.kind == gr::Kind::WormWheel) {
            // A worm drives the wheel: the pinion's teeth are its starts, its face width its length.
            pair.pinion.kind = gr::Kind::Worm;
            pair.pinion.helixAngle = pair.wheel.helixAngle = 0.0;
            pair.pinion.mateTeeth = pair.wheel.teeth;
            pair.wheel.mateTeeth = pair.pinion.teeth;
            pair.wheel.diameterQuotient = pair.pinion.diameterQuotient;
        }
        if (pair.wheel.kind == gr::Kind::Bevel) {
            // A bevel pair: the pinion is a bevel gear too, each knows the other's teeth; a spiral
            // pair has the same spiral angle of the other hand.
            pair.pinion.kind = gr::Kind::Bevel;
            pair.wheel.helixAngle = -pair.pinion.helixAngle;
            pair.pinion.mateTeeth = pair.wheel.teeth;
            pair.wheel.mateTeeth = pair.pinion.teeth;
            pair.pinion.shaftAngle = pair.wheel.shaftAngle;
        }
        wheel.module->setValue(pair.wheel.module);
        wheel.pressure->setValue(pair.wheel.pressureAngle);
        wheel.helix->setValue(pair.wheel.helixAngle);
        pair.centreDistance = centre->value();
        pair.torque = torque->value();
        pair.speed = speed->value();
        pair.pinionMaterial = material1->currentText().toStdString();
        if (pair.wheel.kind == gr::Kind::WormWheel && pair.wheelMaterial != material2->currentText().toStdString() &&
            material2->currentText().indexOf(QStringLiteral("ronze")) < 0) {
            // A worm wheel is bronze: chosen once when the wheel becomes one, any other still choosable.
            static bool offered = false;
            if (!offered) {
                offered = true;
                const int bronze = material2->findText(QStringLiteral("CuSn12Ni2 bronze centrifugally cast"));
                if (bronze >= 0) {
                    const QSignalBlocker quiet(material2);
                    material2->setCurrentIndex(bronze);
                }
            }
        }
        pair.wheelMaterial = material2->currentText().toStdString();
        pair.application = application->value();
        pair.quality = quality->value();
        return pair;
    };
    const auto setOf = [&] {
        gr::Planetary set;
        set.sun = sun->value();
        set.planet = planet->value();
        set.ring = ring->value();
        set.planets = planets->value();
        set.module = pModule->value();
        set.width = pWidth->value();
        set.thinning = pThin->value();
        set.ringAddendum = ringAdd->value();
        return set;
    };
    const auto list = [](const std::vector<std::string>& items, const char* colour) {
        QString html;
        for (const std::string& each : items) {
            html += QStringLiteral("<p style=\"color:%1\">%2</p>").arg(QLatin1String(colour), QString::fromStdString(each).toHtmlEscaped());
        }
        return html;
    };
    const auto geometryRows = [&](const gr::Spec& g) {
        QString html = QStringLiteral("<table cellspacing=\"0\" cellpadding=\"2\">");
        for (const auto& [label, value] : gr::dataRows(g)) {
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2</b></td></tr>")
                        .arg(QString::fromStdString(label).toHtmlEscaped(), QString::fromStdString(value).toHtmlEscaped());
        }
        const gr::Geometry x = gr::geometry(g);
        if (g.kind != gr::Kind::Rack) {
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Base diameter db"), fixed(x.base));
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Involute from diameter dFf"), fixed(x.form));
        }
        html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Tooth thickness sn"), fixed(x.toothThickness));
        html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Tip thickness san"), fixed(x.tipThickness));
        if (g.kind == gr::Kind::External) {
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(tr("Least shift without undercut"), fixed(x.minShift, 4));
        }
        const gr::Body b = gr::body(g);
        const auto line = [&](const QString& label, const QString& value) {
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\">%2</td></tr>").arg(label, value);
        };
        if (b.hubDiameter > 0.0) {
            line(tr("Hub"), QStringLiteral("Ø%1 x %2").arg(fixed(b.hubDiameter, 2), fixed(std::max(b.frontHub, b.backHub), 2)));
        }
        if (b.webOuter > 0.0) {
            line(tr("Web"), tr("%1 thick, Ø%2 to Ø%3").arg(fixed(b.webThickness, 2), fixed(b.webInner, 2), fixed(b.webOuter, 2)));
            if (b.webHoles > 0) {
                line(tr("Lightening holes"), QStringLiteral("%1 x Ø%2 on Ø%3").arg(b.webHoles).arg(fixed(b.webHoleDiameter, 1), fixed(b.webHoleCircle, 1)));
            }
        }
        if (b.tapDrill > 0.0) line(tr("Set screw"), QStringLiteral("M%1 (Ø%2)").arg(g.setScrew).arg(fixed(b.tapDrill, 1)));
        return html + QStringLiteral("</table>");
    };

    const auto refresh = [&] {
        const int m = modes->currentIndex();
        stack->setCurrentIndex(m);
        one.enable();
        pinion.enable();
        wheel.enable();
        makeParts->setText(m == 0 ? tr("Create Part") : tr("Create Assembly"));
        QString html;
        if (m == 0) {
            const gr::Spec g = one.spec();
            const std::string why = gr::problem(g);
            preview->show(why.empty() ? std::vector<gr::Placed>{{g, {}, ""}} : std::vector<gr::Placed>{}, &g);
            html = QStringLiteral("<h3>%1</h3>").arg(QString::fromStdString(gr::designation(g)).toHtmlEscaped());
            html += list(why.empty() ? std::vector<std::string>{} : std::vector<std::string>{why}, "#b00020");
            if (why.empty()) {
                const gr::Geometry x = gr::geometry(g);
                std::vector<std::string> notes;
                if (x.undercut) notes.push_back(tr("Undercut: a larger shift avoids it.").toStdString());
                if (x.pointed) notes.push_back(tr("The tip is narrow (under 0.2 mn).").toStdString());
                html += list(notes, "#a05a00") + geometryRows(g);
            }
            makeParts->setEnabled(why.empty());
            dxf->setEnabled(why.empty() && (g.kind == gr::Kind::External || g.kind == gr::Kind::Internal || g.kind == gr::Kind::Rack));
        } else if (m == 1) {
            const gr::Pair pair = pairOf();
            const gr::Rating r = gr::rate(pair);
            preview->show(r.problems.empty() || r.centreDistance > 0.0 ? gr::layout(pair) : std::vector<gr::Placed>{});
            html = QStringLiteral("<h3>%1 + %2</h3>")
                       .arg(QString::fromStdString(gr::designation(pair.pinion)).toHtmlEscaped(),
                            QString::fromStdString(gr::designation(pair.wheel)).toHtmlEscaped());
            html += list(r.problems, "#b00020") + list(r.warnings, "#a05a00");
            html += QStringLiteral("<table cellspacing=\"0\" cellpadding=\"2\">");
            const auto row = [&](const QString& label, const QString& value) {
                html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2</b></td></tr>").arg(label, value);
            };
            if (r.ratio > 0.0) row(tr("Ratio"), fixed(r.ratio, 4));
            const bool wormed = pair.wheel.kind == gr::Kind::WormWheel;
            const bool cones = pair.wheel.kind == gr::Kind::Bevel || wormed;
            if (pair.wheel.kind == gr::Kind::Bevel) {
                row(tr("Outer cone distance Re"), fixed(r.centreDistance));
            } else if (wormed) {
                row(tr("Centre distance a"), fixed(r.centreDistance));
                row(tr("Lead angle γ"), fixed(r.leadAngle, 4) + QStringLiteral("°"));
                if (pair.speed > 0.0) row(tr("Sliding speed vg"), fixed(r.slidingSpeed, 2) + QStringLiteral(" m/s"));
                row(tr("Friction μ (steel on bronze)"), fixed(r.friction, 4));
                row(tr("Efficiency η"), fixed(100.0 * r.efficiency, 1) + QStringLiteral(" %"));
                row(tr("Self-locking"), r.selfLocking ? tr("Yes") : tr("No"));
                if (pair.torque > 0.0) row(tr("Torque on the wheel"), fixed(r.outputTorque, 1) + QStringLiteral(" N·m"));
                if (r.powerLoss > 0.0) row(tr("Power lost to heat"), fixed(r.powerLoss, 0) + QStringLiteral(" W"));
                if (r.allowedForce > 0.0) {
                    row(tr("Wheel force allowed (AGMA 6034)"), fixed(r.allowedForce, 0) + QStringLiteral(" N"));
                    row(tr("Safety of the flanks"), fixed(r.contactSafety2, 2));
                    row(tr("Root stress / safety of the wheel"),
                        fixed(r.bendingStress2, 1) + QStringLiteral(" N/mm² / ") + fixed(r.bendingSafety2, 2));
                }
            } else {
                row(tr("Centre distance aw"), fixed(r.centreDistance));
                row(tr("Shift sum"), fixed(r.shiftSum, 4));
                row(tr("Working pressure angle"), fixed(r.workingPressureAngle) + QStringLiteral("°"));
            }
            row(tr("Contact ratio εα"), fixed(r.contactRatio));
            if (!cones || (!wormed && std::fabs(pair.pinion.helixAngle) > 1e-9)) row(tr("Overlap ratio εβ"), fixed(r.overlapRatio));
            row(tr("Tip clearance"), fixed(r.clearance1) + QStringLiteral(" / ") + fixed(r.clearance2));
            row(tr("Backlash jt / jbn"), fixed(r.backlash) + QStringLiteral(" / ") + fixed(r.normalBacklash));
            if (pair.torque > 0.0 && wormed) {
                row(tr("Force round the worm (= along the wheel)"), fixed(r.tangentialForce, 0) + QStringLiteral(" N"));
                row(tr("Force round the wheel (= along the worm)"), fixed(r.axialForce, 0) + QStringLiteral(" N"));
                row(tr("Radial force"), fixed(r.radialForce, 0) + QStringLiteral(" N"));
            } else if (pair.torque > 0.0) {
                row(tr("Tangential force Ft"), fixed(r.tangentialForce, 0) + QStringLiteral(" N"));
                row(tr("Pitch line speed"), fixed(r.pitchSpeed, 2) + QStringLiteral(" m/s"));
                row(tr("Dynamic factor KV"), fixed(r.dynamic));
                row(tr("Contact stress σH"), fixed(r.contactStress, 0) + QStringLiteral(" N/mm²"));
                row(tr("Contact safety SH"), fixed(r.contactSafety1, 2) + QStringLiteral(" / ") + fixed(r.contactSafety2, 2));
                row(tr("Root stress σF"), fixed(r.bendingStress1, 0) + QStringLiteral(" / ") + fixed(r.bendingStress2, 0) + QStringLiteral(" N/mm²"));
                row(tr("Bending safety SF"), fixed(r.bendingSafety1, 2) + QStringLiteral(" / ") + fixed(r.bendingSafety2, 2));
            }
            html += QStringLiteral("</table><p><b>%1</b></p>").arg(tr("Pinion")) + geometryRows(pair.pinion);
            html += QStringLiteral("<p><b>%1</b></p>").arg(tr("Wheel")) + geometryRows(pair.wheel);
            makeParts->setEnabled(r.centreDistance > 0.0 && gr::problem(pair.pinion).empty() && gr::problem(pair.wheel).empty());
            centre->setEnabled(!cones);
            fit->setEnabled(!cones);
            dxf->setEnabled(gr::problem(pair.pinion).empty() && !cones);
        } else {
            const gr::Planetary set = setOf();
            const gr::PlanetaryCheck c = gr::checkPlanetary(set);
            preview->show(c.sunPlanet > 0.0 ? gr::layout(set) : std::vector<gr::Placed>{});
            html = QStringLiteral("<h3>%1</h3>").arg(tr("Planetary set %1 / %2 / %3").arg(set.sun).arg(set.planet).arg(set.ring));
            html += list(c.problems, "#b00020");
            html += QStringLiteral("<table cellspacing=\"0\" cellpadding=\"2\">");
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2 : 1</b></td></tr>").arg(tr("Ratio (ring held)"), fixed(c.ratio, 4));
            if (held->currentIndex() != 0 && c.sunPlanet > 0.0) {
                const gr::Train t = gr::train(set, static_cast<gr::Held>(held->currentIndex()));
                html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2 : 1</b></td></tr>").arg(tr("Ratio as held"), fixed(t.ratio, 4));
            }
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2</b></td></tr>").arg(tr("Carrier radius"), fixed(c.sunPlanet));
            html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2</b></td></tr>").arg(tr("Gap between planets"), fixed(c.planetGap));
            html += QStringLiteral("</table>");
            makeParts->setEnabled(c.problems.empty());
            dxf->setEnabled(false);
        }
        report->setHtml(html);
    };
    // Everything recalculates as it is typed.
    for (QWidget* w : dialog.findChildren<QWidget*>()) {
        if (auto* s = qobject_cast<QDoubleSpinBox*>(w)) connect(s, &QDoubleSpinBox::valueChanged, &dialog, refresh);
        if (auto* s = qobject_cast<QSpinBox*>(w)) connect(s, &QSpinBox::valueChanged, &dialog, refresh);
        if (auto* c = qobject_cast<QComboBox*>(w)) connect(c, &QComboBox::currentIndexChanged, &dialog, refresh);
        if (auto* c = qobject_cast<QCheckBox*>(w)) connect(c, &QCheckBox::toggled, &dialog, refresh);
    }
    connect(fit, &QPushButton::clicked, &dialog, [&] {
        const gr::Pair pair = pairOf();
        if (pair.centreDistance <= 0.0 || pair.wheel.kind == gr::Kind::Bevel) return;
        const double sum = gr::shiftSumFor(pair.pinion, pair.wheel, pair.centreDistance);
        if (pair.wheel.kind == gr::Kind::Rack) {
            pinion.shift->setValue(sum);
            return;
        }
        const double share = static_cast<double>(pair.pinion.teeth) / (pair.pinion.teeth + pair.wheel.teeth);
        const double rest = sum - pair.pinion.shift - pair.wheel.shift;
        pinion.shift->setValue(pair.pinion.shift + rest * (1.0 - share));
        wheel.shift->setValue(pair.wheel.shift + rest * share);
    });
    connect(dxf, &QPushButton::clicked, &dialog, [&] {
        const gr::Spec g = modes->currentIndex() == 0 ? one.spec() : pairOf().pinion;
        const QString path = QFileDialog::getSaveFileName(&dialog, tr("Export DXF"),
                                                          QString::fromStdString(gr::designation(g)) + QStringLiteral(".dxf"),
                                                          tr("DXF (*.dxf)"));
        if (path.isEmpty()) return;
        std::string error;
        if (!ctrl3d::io::writeGearDxf(g, path.toStdString(), error)) {
            QMessageBox::warning(&dialog, tr("Export DXF"), QString::fromStdString(error));
        } else {
            statusBar()->showMessage(tr("Saved: %1").arg(path), 5000);
        }
    });
    QString made;
    connect(makeParts, &QPushButton::clicked, &dialog, [&] {
        QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
        if (isAssembly() && !m_filePath.isEmpty()) {
            folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
        }
        QDir().mkpath(folder);
        std::string error;
        const int m = modes->currentIndex();
        if (m == 0) {
            const gr::Spec g = one.spec();
            QString file = QString::fromStdString(gr::designation(g));
            file.replace(QStringLiteral("β"), QStringLiteral("b")).remove(QStringLiteral("°")).replace(QLatin1Char(' '), QLatin1Char('_'));
            const QString path = QDir(folder).filePath(file + QStringLiteral(".ctrl3d"));
            if (!ctrl3d::io::save(gr::part(g, nullptr, 0.0, 7), path.toStdString(), error)) {
                QMessageBox::warning(&dialog, tr("Gear Designer"), QString::fromStdString(error));
                return;
            }
            made = path;
        } else {
            const QString name = m == 1 ? tr("Gear pair") : tr("Planetary set");
            const QString assembly = QFileDialog::getSaveFileName(&dialog, tr("Save Assembly"),
                                                                  QDir(folder).filePath(name + QStringLiteral(".ctrl3dasm")),
                                                                  tr("Assembly (*.ctrl3dasm)"));
            if (assembly.isEmpty()) return;
            // Gears that turn: each on its joint, coupled to the input; a frame and a carrier round them.
            const gr::Train t = m == 1 ? gr::train(pairOf()) : gr::train(setOf(), static_cast<gr::Held>(held->currentIndex()));
            const QString parts = QFileInfo(assembly).dir().filePath(QFileInfo(assembly).completeBaseName());
            if (ctrl3d::io::saveGearTrain(t, parts.toStdString(), assembly.toStdString(), error).empty()) {
                QMessageBox::warning(&dialog, tr("Gear Designer"), QString::fromStdString(error));
                return;
            }
            made = assembly;
        }
        dialog.accept();
    });
    modes->setCurrentIndex(mode == QStringLiteral("pair") ? 1 : mode == QStringLiteral("planetary") ? 2 : 0);
    refresh();
    if (dialog.exec() != QDialog::Accepted || made.isEmpty()) return;
    if (isAssembly() && made.endsWith(QStringLiteral(".ctrl3d"))) {
        insertComponentFiles({made});
    } else if (openFile(made)) {
        statusBar()->showMessage(tr("Opened: %1").arg(made), 5000);
    }
}
