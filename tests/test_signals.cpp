// The signal bus.

#include <catch2/catch_test_macros.hpp>

#include "ctrl3d/core/Signals.h"

using namespace ctrl3d::core::bus;

namespace {
Signal sig(const std::string& name, const std::string& type, const std::string& dir) {
    Signal s;
    s.name = name, s.type = type, s.direction = dir;
    return s;
}
}  // namespace

TEST_CASE("signal bus: addresses given in each target, bits packed, words aligned, outputs apart") {
    Bus bus;
    for (int k = 0; k < 10; ++k) bus.list.push_back(sig("B" + std::to_string(k), "BOOL", "input"));
    bus.list.push_back(sig("M1_StatusWord", "WORD", "input"));
    bus.list.push_back(sig("M1_ActualPosition", "DINT", "input"));
    bus.list.push_back(sig("M1_ControlWord", "WORD", "output"));
    bus.list.push_back(sig("Lamp", "BOOL", "output"));
    for (const auto& t : targets()) assignAddresses(bus, t);
    CHECK(bus.list[0].address["s7"] == "%I0.0");
    CHECK(bus.list[7].address["s7"] == "%I0.7");
    CHECK(bus.list[8].address["s7"] == "%I1.0");
    CHECK(bus.list[8].address["codesys"] == "%IX1.0");
    CHECK(bus.list[10].address["s7"] == "%IW2");  // after the bits' bytes, on an even byte
    CHECK(bus.list[11].address["s7"] == "%ID4");
    CHECK(bus.list[11].address["codesys"] == "%ID4");
    CHECK(bus.list[12].address["s7"] == "%QW2");  // the bits first, from byte 0
    CHECK(bus.list[13].address["s7"] == "%Q0.0");
    CHECK(bus.list[0].address["modbus"] == "10001");
    CHECK(bus.list[11].address["modbus"] == "30002");  // the status word took 30001
    CHECK(bus.list[12].address["modbus"] == "40001");
    CHECK(bus.list[13].address["modbus"] == "00001");
    CHECK(bus.list[0].address["opcua"] == "ns=2;s=ctrl3CAD.B0");
    // An address kept from the time the program was called ctrl3D follows the node; one's own stays.
    bus.list[0].address["opcua"] = "ns=2;s=ctrl3D.B0";
    bus.list[1].address["opcua"] = "ns=3;s=Mine";
    assignAddresses(bus, "opcua");
    CHECK(bus.list[0].address["opcua"] == "ns=2;s=ctrl3CAD.B0");
    CHECK(bus.list[1].address["opcua"] == "ns=3;s=Mine");
    CHECK(check(bus).empty());
    // A hand-made clash is found.
    bus.list[1].address["s7"] = "%I0.0";
    bus.list[11].address["codesys"] = "%ID2";  // over the status word
    const auto problems = check(bus);
    REQUIRE(problems.size() == 2);
    CHECK(problems[0].find("B1 and B0") != std::string::npos);
}

TEST_CASE("signal bus: merged with a fresh model, kept as text, through PLCopen XML, TIA rows and CSV") {
    Bus kept;
    kept.list = {sig("B1_home", "BOOL", "input"), sig("Old", "BOOL", "input"), sig("Gone", "BOOL", "input")};
    kept.list[0].address["s7"] = "%I4.2";
    kept.list[0].comment = "home, by hand";
    kept.list[1].address["s7"] = "%I9.0";
    const Bus merged = merge(kept, {sig("B1_home", "BOOL", "input"), sig("B2_limit_plus", "BOOL", "input")});
    REQUIRE(merged.list.size() == 3);  // Gone had nothing of its own
    CHECK(merged.list[0].address.at("s7") == "%I4.2");
    CHECK(merged.list[0].comment == "home, by hand");
    CHECK(merged.list[2].name == "Old");
    CHECK(merged.list[2].kept);
    Bus bus = merged;
    assignAddresses(bus, "codesys");
    assignAddresses(bus, "s7");
    const auto back = busFromText(busText(bus));
    REQUIRE(back);
    CHECK(back->list.size() == 3);
    CHECK(back->list[2].kept);
    CHECK(back->list[1].address.at("codesys") == bus.list[1].address.at("codesys"));
    const std::string xml = plcopenXml(bus);
    CHECK(xml.find("<variable name=\"B1_home\" address=\"%IX0.0\">") != std::string::npos);
    const auto fromXml = fromPlcopenXml(xml);
    REQUIRE(fromXml);
    REQUIRE(fromXml->list.size() == 3);
    CHECK(fromXml->list[0].type == "BOOL");
    CHECK(fromXml->list[0].comment == "home, by hand");
    const auto rows = tiaRows(bus);
    CHECK(rows[0][3] == "Logical Address");
    CHECK(rows[1][2] == "Bool");
    const auto fromTia = fromTiaRows(rows);
    REQUIRE(fromTia);
    CHECK(fromTia->list[0].address.at("s7") == "%I4.2");
    const auto fromCsvText = fromCsv(busCsv(bus));
    REQUIRE(fromCsvText);
    CHECK(fromCsvText->list[1].address.at("s7") == bus.list[1].address.at("s7"));
    CHECK(ctrl32Json(bus).find("\"format\": \"ctrl32-io\"") != std::string::npos);
    CHECK(plan32Json(bus).find("\"s7\": \"%I4.2\"") != std::string::npos);
    CHECK_FALSE(fromTiaRows({{"Foo", "Bar"}}));
}

TEST_CASE("signal bus: a ctrl32 project as the machine's PLC - Modbus TCP variables, a starter program, a web screen") {
    using namespace ctrl3d::core::bus;
    Bus bus;
    const auto add = [&](const std::string& name, const std::string& type, const std::string& direction) {
        Signal s;
        s.name = name;
        s.type = type;
        s.direction = direction;
        bus.list.push_back(s);
    };
    add("B1_home", "BOOL", "input");
    add("M1_ControlWord", "WORD", "output");
    add("M1_StatusWord", "WORD", "input");
    add("M1_TargetPosition", "DINT", "output");
    add("M1_ActualPosition", "DINT", "input");
    add("M1_ModesOfOperation", "SINT", "output");
    add("Lamp", "BOOL", "output");
    Ctrl32Link link;
    link.name = "axis";
    link.host = "192.168.1.20";
    link.port = 1502;
    const std::string y = ctrl32Project(bus, link);
    INFO(y);
    CHECK(y.find("project:\n  name: \"axis\"\n  target: raspberry_pi") != std::string::npos);
    // Modbus addresses 0-based in the ctrl32 table: 10001 is discrete 0, 40002 holding 1 (a DINT, two registers).
    CHECK(y.find("- name: B1_home\n    datatype: bool\n    access: ro\n    source: { modbus: { transport: tcp, ip: 192.168.1.20, port: 1502, unit: 1, "
                 "fc: discrete, address: 0 } }") != std::string::npos);
    CHECK(y.find("- name: M1_TargetPosition\n    datatype: i32\n    access: rw\n    source: { modbus: { transport: tcp, ip: 192.168.1.20, port: "
                 "1502, unit: 1, fc: holding, address: 1, word_order: big } }") != std::string::npos);
    CHECK(y.find("- name: Lamp\n    datatype: bool\n    access: rw\n    source: { modbus: { transport: tcp, ip: 192.168.1.20, port: 1502, unit: 1, "
                 "fc: coil, address: 0 } }") != std::string::npos);
    CHECK(y.find("- name: M1_ModesOfOperation\n    datatype: i16") != std::string::npos);
    // The starter: the drive's operator variables and its CiA 402 walk.
    CHECK(y.find("- { name: M1_Enable, datatype: bool, access: rw") != std::string::npos);
    CHECK(y.find("PROGRAM Commissioning") != std::string::npos);
    CHECK(y.find("M1_ControlWord := 31;") != std::string::npos);
    CHECK(y.find("M1_TargetPosition := M1_Target;") != std::string::npos);
    CHECK(y.find("M1_ModesOfOperation := 1;") != std::string::npos);
    CHECK(y.find("END_PROGRAM") != std::string::npos);
    CHECK(y.find("{ type: switch, rect: [100, 46, 120, 32], tag: M1_Enable") != std::string::npos);
    CHECK(y.find("tag: M1_ActualPosition, fg: 0x07E0") != std::string::npos);
}
