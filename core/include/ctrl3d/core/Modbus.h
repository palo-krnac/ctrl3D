#pragma once

// Modbus TCP as a server (the machine; the PLC is the client): its four tables and the requests a
// PLC sends - read coils (1), discrete inputs (2), holding registers (3), input registers (4),
// write single coil (5), single register (6), multiple coils (15), multiple registers (16) - in
// MBAP frames (transaction, protocol 0, length, unit). Addresses here are 0-based (the PLC's
// 00001 / 10001 / 30001 / 40001 are 0).

#include <cstdint>
#include <string>
#include <vector>

namespace ctrl3d::core::modbus {

struct Tables {
    std::vector<bool> coils, discreteInputs;
    std::vector<std::uint16_t> holding, input;
    explicit Tables(std::size_t size = 2048) : coils(size), discreteInputs(size), holding(size), input(size) {}
};

// One request frame (a whole MBAP frame) answered: the reply frame, or an exception reply (function
// | 0x80 and the code: 1 illegal function, 2 illegal address, 3 illegal value). Writes land in the
// tables; 'wrote' is set when the PLC wrote something.
std::string answer(const std::string& request, Tables& tables, bool* wrote = nullptr);
// A stream of bytes from a client split into whole frames (what is left stays in 'buffer').
std::vector<std::string> frames(std::string& buffer);

// For a client (and the tests): requests.
std::string readRequest(std::uint16_t transaction, std::uint8_t function, std::uint16_t address, std::uint16_t count, std::uint8_t unit = 1);
std::string writeRegisters(std::uint16_t transaction, std::uint16_t address, const std::vector<std::uint16_t>& values, std::uint8_t unit = 1);
std::string writeCoils(std::uint16_t transaction, std::uint16_t address, const std::vector<bool>& values, std::uint8_t unit = 1);
// A reply's registers or bits.
std::vector<std::uint16_t> replyRegisters(const std::string& reply);
std::vector<bool> replyBits(const std::string& reply, std::size_t count);

// 32-bit values over two registers: the high word first (as SIMATIC and most PLCs).
void putDint(std::vector<std::uint16_t>& table, std::size_t at, std::int32_t v);
std::int32_t getDint(const std::vector<std::uint16_t>& table, std::size_t at);
void putReal(std::vector<std::uint16_t>& table, std::size_t at, float v);
float getReal(const std::vector<std::uint16_t>& table, std::size_t at);

}  // namespace ctrl3d::core::modbus
