#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "ctrl3d/core/Modbus.h"

using namespace ctrl3d::core::modbus;

TEST_CASE("Modbus TCP server answers reads and writes of all four tables", "[modbus]") {
    Tables t;
    t.discreteInputs[3] = true;
    t.input[10] = 0x1234;
    bool wrote = false;
    // Holding registers written (16) and read back (3).
    auto r = answer(writeRegisters(7, 100, {1, 2, 0xFFFF}), t, &wrote);
    CHECK(wrote);
    CHECK(t.holding[101] == 2);
    CHECK(static_cast<unsigned char>(r[1]) == 7);  // transaction kept
    CHECK(replyRegisters(answer(readRequest(8, 3, 100, 3), t)) == std::vector<std::uint16_t>{1, 2, 0xFFFF});
    CHECK(replyRegisters(answer(readRequest(9, 4, 10, 1), t)) == std::vector<std::uint16_t>{0x1234});
    // Coils (15, 1) and discrete inputs (2).
    answer(writeCoils(10, 5, {true, false, true, true, false, false, false, false, true}), t);
    CHECK(t.coils[5]);
    CHECK_FALSE(t.coils[6]);
    CHECK(t.coils[13]);
    CHECK(replyBits(answer(readRequest(11, 1, 5, 9), t), 9) == std::vector<bool>{true, false, true, true, false, false, false, false, true});
    CHECK(replyBits(answer(readRequest(12, 2, 0, 4), t), 4) == std::vector<bool>{false, false, false, true});
    // Single coil (5) and single register (6).
    std::string single = readRequest(13, 5, 20, 0xFF00);
    answer(single, t);
    CHECK(t.coils[20]);
    answer(readRequest(14, 6, 30, 4242), t);
    CHECK(t.holding[30] == 4242);
}

TEST_CASE("Modbus exceptions: unknown function, address out of range, bad value", "[modbus]") {
    Tables t(100);
    auto r = answer(readRequest(1, 43, 0, 1), t);
    CHECK(static_cast<unsigned char>(r[7]) == (43 | 0x80));
    CHECK(r[8] == 1);
    r = answer(readRequest(2, 3, 99, 2), t);
    CHECK(static_cast<unsigned char>(r[7]) == 0x83);
    CHECK(r[8] == 2);
    r = answer(readRequest(3, 3, 0, 0), t);
    CHECK(r[8] == 3);
    r = answer(readRequest(4, 5, 0, 0x1234), t);
    CHECK(r[8] == 3);
}

TEST_CASE("Modbus frames split a TCP stream; DINT and REAL go high word first", "[modbus]") {
    std::string stream = readRequest(1, 3, 0, 1) + readRequest(2, 4, 0, 2);
    const std::string next = readRequest(3, 1, 0, 8);
    stream += next.substr(0, 5);
    auto f = frames(stream);
    REQUIRE(f.size() == 2);
    CHECK(stream.size() == 5);
    stream += next.substr(5);
    CHECK(frames(stream).size() == 1);
    std::vector<std::uint16_t> regs(4);
    putDint(regs, 0, -100000);
    CHECK(regs[0] == 0xFFFE);
    CHECK(getDint(regs, 0) == -100000);
    putReal(regs, 2, 12.5f);
    CHECK(regs[2] == 0x4148);
    CHECK_THAT(getReal(regs, 2), Catch::Matchers::WithinAbs(12.5, 1e-6));
}
