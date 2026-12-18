#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "ctrl3d/core/Piping.h"
#include "ctrl3d/core/Sensor.h"

using namespace ctrl3d::core;
using namespace ctrl3d::core::sensor;
using Catch::Approx;

namespace {

Sensor inductive(double sn) {
    Sensor s;
    s.type = SensorType::Inductive;
    s.kind = "flush";
    s.output = "PNP NO";
    s.params = {{"Sn", sn}, {"H", 0.1}, {"d", 12.0}, {"ton", 0.5}, {"toff", 0.5}, {"f", 1000.0}};
    return s;
}

}  // namespace

TEST_CASE("a proximity sensor's distances by its target's material, its hysteresis") {
    const Sensor s = inductive(4.0);
    const Distances steel = distancesOf(s, "steel");
    CHECK(steel.rated == Approx(4.0));
    CHECK(steel.real == Approx(4.0));
    CHECK(steel.assured == Approx(3.24));  // 0.81 Sn (EN 60947-5-2)
    CHECK(steel.release == Approx(4.4));
    CHECK(distancesOf(s, "aluminium").real == Approx(1.6));
    CHECK(distancesOf(s, "stainless").real == Approx(2.8));
    CHECK(distancesOf(s, "pvc").real == 0.0);  // not a metal
    CHECK(materialFactor(SensorType::Capacitive, "pvc") < 1.0);
    CHECK(materialFactor(SensorType::Capacitive, "steel") == 1.0);
    // On within its real distance, off only past its release distance.
    CHECK(sensing(s, 3.9, false));
    CHECK_FALSE(sensing(s, 4.2, false));
    CHECK(sensing(s, 4.2, true));
    CHECK_FALSE(sensing(s, 4.5, true));
    CHECK_FALSE(sensing(s, 1.0, false, "pe"));
    // A position switch: on when pressed past its pretravel, off when let back past its differential travel.
    Sensor limit;
    limit.type = SensorType::Limit;
    CHECK(sensing(limit, 1.6, false));
    CHECK_FALSE(sensing(limit, 1.4, false));
    CHECK(sensing(limit, 1.3, true));
    CHECK_FALSE(sensing(limit, 1.1, true));
}

TEST_CASE("a sensor's text, its defaults and its signals") {
    Sensor s = inductive(2.0);
    s.tag = "-B4";
    const auto back = sensorFromText(sensorText(s));
    REQUIRE(back);
    CHECK(back->type == SensorType::Inductive);
    CHECK(back->kind == "flush");
    CHECK(back->output == "PNP NO");
    CHECK(back->param("Sn") == 2.0);
    CHECK_FALSE(sensorFromText("thermometer|x|y"));
    Sensor plain;
    plain.type = SensorType::Optical;
    CHECK(plain.param("Sn") == 400.0);  // the type's default
    CHECK(allTypes().size() == 8);
    for (const SensorType t : allTypes()) CHECK(typeFromName(typeName(t)) == t);
    const auto sig = signalsOf(s, "limit-");
    REQUIRE(sig.size() == 1);
    CHECK(sig[0].name == "B4_limit_minus");
    CHECK(sig[0].type == "BOOL");
    Sensor enc;
    enc.type = SensorType::Encoder;
    enc.kind = "incremental";
    enc.tag = "-B9";
    CHECK(signalsOf(enc).size() == 2);
    CHECK(signalsOf(enc)[0].type == "DINT");
    s.output = "PNP NC";
    CHECK(signalsOf(s)[0].comment.find("0: active") != std::string::npos);
}

TEST_CASE("an axis's sensors: where they switch, whether the axis stops before its ends") {
    AxisSetup a;
    a.axis = "X";
    a.cam = 40.0;
    a.softMin = 0.0;
    a.softMax = 500.0;
    a.hardMin = -20.0;
    a.hardMax = 540.0;
    a.speed = 0.25;
    a.decel = 5.0;
    Sensor lo = inductive(2.0), home = inductive(2.0), hi = inductive(2.0);
    lo.tag = "-B1", home.tag = "-B2", hi.tag = "-B3";
    a.sensors = {{lo, "limit-", -34.0, 1.0}, {home, "home", -10.0, 1.0}, {hi, "limit+", 534.0, 1.0}};
    const AxisCheck c = checkAxis(a);
    INFO(c.warnings.size());
    CHECK(c.warnings.empty());
    CHECK(c.stoppingDistance == Approx(6.25));  // v^2 / 2a
    REQUIRE(c.sensors.size() == 3);
    // The minus limit switch: the cam (40) and its face (12) overlap from 26 mm off; its delay at 250 mm/s.
    CHECK(c.sensors[0].onMinus == Approx(-8.0 - 0.125));
    CHECK(c.sensors[0].stop == Approx(-8.125 - 6.25));
    CHECK(c.sensors[0].margin == Approx(-14.375 + 20.0));
    CHECK(c.sensors[0].offPlus == Approx(-34.0 + 26.0 + 1.2 + 0.125));
    CHECK(c.sensors[0].pulse == Approx(52.0 / 250.0 * 1000.0));
    // Too far: never on; a limit switch inside the travel; one too near its end.
    AxisSetup bad = a;
    bad.sensors[0].gap = 2.5;
    bad.sensors[2].at = 480.0;
    bad.speed = 1.0;
    const AxisCheck b = checkAxis(bad);
    CHECK_FALSE(b.sensors[0].reaches);
    CHECK(b.warnings.size() >= 3);
    // States along the travel, with hysteresis.
    CHECK(statesAt(a, 0.0).at("-B2"));
    CHECK_FALSE(statesAt(a, 0.0).at("-B1"));
    CHECK(statesAt(a, -10.0).at("-B1"));
    CHECK_FALSE(statesAt(a, 16.5).at("-B2"));
    CHECK(statesAt(a, 16.5, {{"-B2", true}}).at("-B2"));
    // A move toward minus: the home sensor first, then the limit switch.
    const auto edges = sweep(a, 100.0, -15.0);
    REQUIRE(edges.size() == 2);
    CHECK(edges[0].tag == "-B2");
    CHECK(edges[0].on);
    CHECK(edges[0].time == Approx(84.0 / 250.0 + 0.0005));
    CHECK(edges[1].tag == "-B1");
    // Its text.
    const auto back = axisSetupFromText(axisSetupText(a));
    REQUIRE(back);
    CHECK(back->sensors.size() == 3);
    CHECK(back->sensors[2].role == "limit+");
    CHECK(back->sensors[2].at == 534.0);
    CHECK(back->sensors[1].sensor.tag == "-B2");
    CHECK(back->hardMax == 540.0);
    // An encoder on the screw: its resolution and frequency.
    AxisSetup e = a;
    Sensor enc;
    enc.type = SensorType::Encoder;
    enc.params = {{"ppr", 1000.0}, {"fmax", 100.0}};
    e.sensors = {{enc, "position", 0.0, 0.0}};
    e.lead = 5.0;
    e.speed = 1.0;
    const auto ec = checkAxis(e);
    CHECK(ec.sensors[0].resolution == Approx(0.00125));
    CHECK(ec.sensors[0].frequency == Approx(200.0));
    CHECK(ec.warnings.size() == 2);  // over its frequency and its speed
}

TEST_CASE("process values from sensors; reading one from the distance to its target") {
    CHECK(windingDiameter(500.0, 300.0) == Approx(400.0));
    CHECK(webTension(1000.0, 180.0) == Approx(500.0));
    CHECK(webTension(1000.0, 60.0) == Approx(1000.0));
    PlacedSensor p;
    p.sensor = inductive(2.0);
    p.sensor.tag = "-B1";
    CHECK(readAt(p, 1.0, 7, "steel", false).on);
    CHECK_FALSE(readAt(p, 1.0, 7, "pe", false).on);
    CHECK_FALSE(readAt(p, -1.0, 0, "", false).on);
    PlacedSensor l;
    l.sensor.type = SensorType::Limit;
    l.sensor.params = {{"reach", 14.0}};
    CHECK(readAt(l, 12.0, 3, "steel", false).on);  // pressed 2 mm
    CHECK(readAt(l, 12.0, 3, "steel", false).value == Approx(2.0));
    CHECK_FALSE(readAt(l, 13.0, 3, "steel", false).on);
    CHECK(lookRange(p.sensor) > 2.0);
    CHECK(lookRadius(p.sensor) == Approx(6.0));
}

TEST_CASE("the sensors of the Toolbox carry what they sense") {
    using namespace ctrl3d::core::piping;
    std::string error;
    for (const auto& [kind, type] : std::vector<std::pair<PipingKind, SensorType>>{{PipingKind::InductiveSensor, SensorType::Inductive},
                                                                                   {PipingKind::CapacitiveSensor, SensorType::Capacitive},
                                                                                   {PipingKind::PositionSwitch, SensorType::Limit},
                                                                                   {PipingKind::PhotoSensor, SensorType::Optical},
                                                                                   {PipingKind::CylinderSensor, SensorType::Magnetic},
                                                                                   {PipingKind::RotaryEncoder, SensorType::Encoder}}) {
        const auto part = pipingPart(kind, {}, &error);
        REQUIRE(part);
        const auto s = sensorFromText(part->properties().at("Sensor"));
        REQUIRE(s);
        CHECK(s->type == type);
        CHECK_FALSE(pipingDesignation(kind, {}).empty());
    }
    const auto m30 = pipingPart(PipingKind::InductiveSensor, {{"size", "M30"}, {"mounting", "non-flush"}}, &error);
    CHECK(sensorFromText(m30->properties().at("Sensor"))->param("Sn") == 15.0);
    CHECK(pipingDesignation(PipingKind::InductiveSensor, {{"size", "M8"}}) == "Inductive sensor M8, flush, Sn 1.5 mm, PNP NO");
    const auto lever = pipingPart(PipingKind::PositionSwitch, {{"actuator", "roller lever"}}, &error);
    CHECK(sensorFromText(lever->properties().at("Sensor"))->param("pre") == 4.0);
    const auto enc = pipingPart(PipingKind::RotaryEncoder, {{"type", "absolute multiturn"}, {"bits", "16"}}, &error);
    CHECK(sensorFromText(enc->properties().at("Sensor"))->param("bits") == 16.0);
    CHECK(findPipingKind("sensor_optical") != nullptr);
}

TEST_CASE("a linear axis with its limit switches and home sensor") {
    using namespace ctrl3d::core::piping;
    LinearAxisSpec spec;
    spec.name = "X";
    spec.stroke = 400.0;
    spec.sensors = true;
    const auto plan = planLinearAxis(spec);
    CHECK(plan.plan.problems.empty());
    REQUIRE(plan.sensorSetup.sensors.size() == 3);
    CHECK(plan.sensorSetup.sensors[0].role == "limit-");
    CHECK(plan.sensorSetup.sensors[2].at > 400.0);
    CHECK(plan.sensorCheck.warnings.empty());
    int sensors = 0, flags = 0;
    for (const auto& piece : plan.plan.pieces) {
        sensors += piece.kind == PipingKind::InductiveSensor;
        flags += piece.kind == PipingKind::LinearPlate && piece.choice.at("use") == "flag";
    }
    CHECK(sensors == 3);
    CHECK(flags == 1);
    // One rail: the sensors on the far side; too fast to stop: a warning.
    spec.rails = 1;
    spec.speed = 1.5;
    spec.decel = 2.0;
    const auto fast = planLinearAxis(spec);
    CHECK_FALSE(fast.sensorCheck.warnings.empty());
    const auto back = linearAxisFromText(linearAxisText(spec));
    REQUIRE(back);
    CHECK(back->sensors);
    CHECK(back->decel == 2.0);
    spec.sensors = false;
    CHECK(planLinearAxis(spec).sensorSetup.sensors.empty());
}
