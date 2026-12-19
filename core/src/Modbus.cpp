// Modbus TCP: a server's answers.

#include "ctrl3d/core/Modbus.h"

#include <cstring>

namespace ctrl3d::core::modbus {

namespace {
std::uint16_t get16(const std::string& s, std::size_t at) {
    return static_cast<std::uint16_t>((static_cast<unsigned char>(s[at]) << 8) | static_cast<unsigned char>(s[at + 1]));
}
void put16(std::string& s, std::uint16_t v) {
    s.push_back(static_cast<char>(v >> 8));
    s.push_back(static_cast<char>(v & 0xFF));
}
// An MBAP frame around a PDU.
std::string frame(std::uint16_t transaction, std::uint8_t unit, const std::string& pdu) {
    std::string out;
    put16(out, transaction);
    put16(out, 0);
    put16(out, static_cast<std::uint16_t>(pdu.size() + 1));
    out.push_back(static_cast<char>(unit));
    return out + pdu;
}
std::string exception(std::uint16_t transaction, std::uint8_t unit, std::uint8_t function, std::uint8_t code) {
    std::string pdu;
    pdu.push_back(static_cast<char>(function | 0x80));
    pdu.push_back(static_cast<char>(code));
    return frame(transaction, unit, pdu);
}
}  // namespace

std::vector<std::string> frames(std::string& buffer) {
    std::vector<std::string> out;
    while (buffer.size() >= 7) {
        const std::size_t length = get16(buffer, 4);
        if (length < 2 || length > 260) {
            buffer.clear();  // not Modbus: drop it
            break;
        }
        if (buffer.size() < 6 + length) break;
        out.push_back(buffer.substr(0, 6 + length));
        buffer.erase(0, 6 + length);
    }
    return out;
}

std::string answer(const std::string& req, Tables& t, bool* wrote) {
    if (wrote) *wrote = false;
    if (req.size() < 8) return {};
    const std::uint16_t transaction = get16(req, 0);
    const auto unit = static_cast<std::uint8_t>(req[6]);
    const auto function = static_cast<std::uint8_t>(req[7]);
    const std::string pdu = req.substr(7);
    const auto need = [&](std::size_t n) { return pdu.size() >= n; };
    switch (function) {
        case 1:
        case 2: {
            if (!need(5)) return exception(transaction, unit, function, 3);
            const std::uint16_t address = get16(pdu, 1), count = get16(pdu, 3);
            const auto& bits = function == 1 ? t.coils : t.discreteInputs;
            if (count == 0 || count > 2000) return exception(transaction, unit, function, 3);
            if (address + static_cast<std::size_t>(count) > bits.size()) return exception(transaction, unit, function, 2);
            std::string out;
            out.push_back(static_cast<char>(function));
            const std::size_t bytes = (count + 7) / 8;
            out.push_back(static_cast<char>(bytes));
            for (std::size_t b = 0; b < bytes; ++b) {
                unsigned char v = 0;
                for (int k = 0; k < 8; ++k) {
                    const std::size_t i = b * 8 + static_cast<std::size_t>(k);
                    if (i < count && bits[address + i]) v |= static_cast<unsigned char>(1u << k);
                }
                out.push_back(static_cast<char>(v));
            }
            return frame(transaction, unit, out);
        }
        case 3:
        case 4: {
            if (!need(5)) return exception(transaction, unit, function, 3);
            const std::uint16_t address = get16(pdu, 1), count = get16(pdu, 3);
            const auto& regs = function == 3 ? t.holding : t.input;
            if (count == 0 || count > 125) return exception(transaction, unit, function, 3);
            if (address + static_cast<std::size_t>(count) > regs.size()) return exception(transaction, unit, function, 2);
            std::string out;
            out.push_back(static_cast<char>(function));
            out.push_back(static_cast<char>(count * 2));
            for (std::size_t i = 0; i < count; ++i) put16(out, regs[address + i]);
            return frame(transaction, unit, out);
        }
        case 5: {
            if (!need(5)) return exception(transaction, unit, function, 3);
            const std::uint16_t address = get16(pdu, 1), value = get16(pdu, 3);
            if (value != 0xFF00 && value != 0x0000) return exception(transaction, unit, function, 3);
            if (address >= t.coils.size()) return exception(transaction, unit, function, 2);
            t.coils[address] = value == 0xFF00;
            if (wrote) *wrote = true;
            return frame(transaction, unit, pdu.substr(0, 5));
        }
        case 6: {
            if (!need(5)) return exception(transaction, unit, function, 3);
            const std::uint16_t address = get16(pdu, 1);
            if (address >= t.holding.size()) return exception(transaction, unit, function, 2);
            t.holding[address] = get16(pdu, 3);
            if (wrote) *wrote = true;
            return frame(transaction, unit, pdu.substr(0, 5));
        }
        case 15: {
            if (!need(6)) return exception(transaction, unit, function, 3);
            const std::uint16_t address = get16(pdu, 1), count = get16(pdu, 3);
            const auto bytes = static_cast<unsigned char>(pdu[5]);
            if (count == 0 || count > 1968 || bytes != (count + 7) / 8 || !need(6 + static_cast<std::size_t>(bytes))) return exception(transaction, unit, function, 3);
            if (address + static_cast<std::size_t>(count) > t.coils.size()) return exception(transaction, unit, function, 2);
            for (std::size_t i = 0; i < count; ++i) t.coils[address + i] = (static_cast<unsigned char>(pdu[6 + i / 8]) >> (i % 8)) & 1;
            if (wrote) *wrote = true;
            return frame(transaction, unit, pdu.substr(0, 5));
        }
        case 16: {
            if (!need(6)) return exception(transaction, unit, function, 3);
            const std::uint16_t address = get16(pdu, 1), count = get16(pdu, 3);
            const auto bytes = static_cast<unsigned char>(pdu[5]);
            if (count == 0 || count > 123 || bytes != count * 2 || !need(6 + static_cast<std::size_t>(bytes))) return exception(transaction, unit, function, 3);
            if (address + static_cast<std::size_t>(count) > t.holding.size()) return exception(transaction, unit, function, 2);
            for (std::size_t i = 0; i < count; ++i) t.holding[address + i] = get16(pdu, 6 + 2 * i);
            if (wrote) *wrote = true;
            return frame(transaction, unit, pdu.substr(0, 5));
        }
        default: return exception(transaction, unit, function, 1);
    }
}

std::string readRequest(std::uint16_t transaction, std::uint8_t function, std::uint16_t address, std::uint16_t count, std::uint8_t unit) {
    std::string pdu;
    pdu.push_back(static_cast<char>(function));
    put16(pdu, address);
    put16(pdu, count);
    return frame(transaction, unit, pdu);
}

std::string writeRegisters(std::uint16_t transaction, std::uint16_t address, const std::vector<std::uint16_t>& values, std::uint8_t unit) {
    std::string pdu;
    pdu.push_back(16);
    put16(pdu, address);
    put16(pdu, static_cast<std::uint16_t>(values.size()));
    pdu.push_back(static_cast<char>(values.size() * 2));
    for (const auto v : values) put16(pdu, v);
    return frame(transaction, unit, pdu);
}

std::string writeCoils(std::uint16_t transaction, std::uint16_t address, const std::vector<bool>& values, std::uint8_t unit) {
    std::string pdu;
    pdu.push_back(15);
    put16(pdu, address);
    put16(pdu, static_cast<std::uint16_t>(values.size()));
    const std::size_t bytes = (values.size() + 7) / 8;
    pdu.push_back(static_cast<char>(bytes));
    for (std::size_t b = 0; b < bytes; ++b) {
        unsigned char v = 0;
        for (std::size_t k = 0; k < 8 && b * 8 + k < values.size(); ++k) {
            if (values[b * 8 + k]) v |= static_cast<unsigned char>(1u << k);
        }
        pdu.push_back(static_cast<char>(v));
    }
    return frame(transaction, unit, pdu);
}

std::vector<std::uint16_t> replyRegisters(const std::string& reply) {
    std::vector<std::uint16_t> out;
    if (reply.size() < 9 || (static_cast<unsigned char>(reply[7]) & 0x80)) return out;
    const auto bytes = static_cast<unsigned char>(reply[8]);
    for (std::size_t i = 0; i + 1 < bytes && 9 + i + 1 < reply.size(); i += 2) out.push_back(get16(reply, 9 + i));
    return out;
}

std::vector<bool> replyBits(const std::string& reply, std::size_t count) {
    std::vector<bool> out;
    if (reply.size() < 9 || (static_cast<unsigned char>(reply[7]) & 0x80)) return out;
    for (std::size_t i = 0; i < count && 9 + i / 8 < reply.size(); ++i) out.push_back((static_cast<unsigned char>(reply[9 + i / 8]) >> (i % 8)) & 1);
    return out;
}

void putDint(std::vector<std::uint16_t>& table, std::size_t at, std::int32_t v) {
    if (at + 1 >= table.size()) return;
    const auto u = static_cast<std::uint32_t>(v);
    table[at] = static_cast<std::uint16_t>(u >> 16);
    table[at + 1] = static_cast<std::uint16_t>(u & 0xFFFF);
}
std::int32_t getDint(const std::vector<std::uint16_t>& table, std::size_t at) {
    if (at + 1 >= table.size()) return 0;
    return static_cast<std::int32_t>((static_cast<std::uint32_t>(table[at]) << 16) | table[at + 1]);
}
void putReal(std::vector<std::uint16_t>& table, std::size_t at, float v) {
    std::uint32_t u;
    std::memcpy(&u, &v, 4);
    putDint(table, at, static_cast<std::int32_t>(u));
}
float getReal(const std::vector<std::uint16_t>& table, std::size_t at) {
    const auto u = static_cast<std::uint32_t>(getDint(table, at));
    float f;
    std::memcpy(&f, &u, 4);
    return f;
}

}  // namespace ctrl3d::core::modbus
