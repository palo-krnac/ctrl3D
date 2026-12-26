#pragma once

// The signal bus (R6.1): every signal between the machine and its PLC in one table - its name,
// type, direction (as the PLC sees it: an input comes from the machine), where it comes from, a
// comment, and its address in each target: SIMATIC (S7), CODESYS / IEC, Modbus TCP, OPC UA,
// ctrl32. Generated from the model (sensors, drives, robots' I/O), kept in the assembly with what
// was changed by hand, addressed automatically, and written for (and read from) TIA Portal,
// PLCopen XML, ctrl32 and plan32.

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace ctrl3d::core::bus {

struct Signal {
    std::string name;       // B1_home, M1_ControlWord
    std::string type = "BOOL";  // BOOL, BYTE, WORD, DWORD, INT, UINT, DINT, UDINT, REAL
    std::string direction = "input";  // input (to the PLC) or output (from it)
    std::string source;     // what it belongs to: a sensor's tag, a drive, a robot
    std::string comment;
    std::map<std::string, std::string> address;  // target -> address
    bool kept = false;      // no longer in the model, kept because it was changed by hand
};
struct Bus {
    std::vector<Signal> list;
};

// The targets and their address styles.
const std::vector<std::string>& targets();  // "s7", "codesys", "modbus", "opcua", "ctrl32"
// Bytes a type takes (BOOL: 0, a bit).
int typeBytes(const std::string& type);
bool validType(const std::string& type);

// Merges a freshly generated list into the bus as kept: the signals by name keep their addresses
// and comments; new ones are added; ones the model no longer has stay only if they have an
// address or a comment of their own (marked kept).
Bus merge(const Bus& kept, const std::vector<Signal>& generated);
// Gives every signal without an address in 'target' one, after those already given: inputs and
// outputs apart, bits packed into bytes, words and double words on even addresses.
void assignAddresses(Bus& bus, const std::string& target);
// Two signals at one place, a name twice, a bad type: what is wrong.
std::vector<std::string> check(const Bus& bus);

std::string busText(const Bus& bus);
std::optional<Bus> busFromText(const std::string& text);
constexpr const char* kBusProperty = "Signal bus";

// Exports and imports.
// PLCopen XML (TC6 2.01): the signals as global variables with their IEC (CODESYS) addresses.
std::string plcopenXml(const Bus& bus, const std::string& project = "ctrl3CAD");
std::optional<Bus> fromPlcopenXml(const std::string& xml, std::string* error = nullptr);
// The rows of a TIA Portal PLC tag table (its "PLC Tags" sheet): Name, Path, Data Type, Logical
// Address, Comment, Hmi Visible, Hmi Accessible, Hmi Writeable.
std::vector<std::vector<std::string>> tiaRows(const Bus& bus, const std::string& table = "ctrl3CAD");
std::optional<Bus> fromTiaRows(const std::vector<std::vector<std::string>>& rows, std::string* error = nullptr);
// ctrl32's and plan32's JSON I/O lists, and a plain CSV (';').
std::string ctrl32Json(const Bus& bus);
std::string plan32Json(const Bus& bus);
std::string busCsv(const Bus& bus);

// A ctrl32 project (its YAML, as ctrl32 opens and builds it) that is the machine's PLC in virtual
// commissioning: every signal a ctrl32 variable read or written over Modbus TCP at its address on the
// machine's server (addresses given where missing), a starter program (each CiA 402 drive brought up
// by <drive>_Enable, moved to <drive>_Target on <drive>_Go) and a web screen of the signals.
struct Ctrl32Link {
    std::string name = "commissioning";
    std::string target = "raspberry_pi";  // a ctrl32 board id (a Linux one runs ctrl32's Linux runtime)
    std::string host = "127.0.0.1";       // where ctrl3CAD serves the machine
    int port = 1502;
    int unit = 1;
    int pollMs = 20;
};
std::string ctrl32Project(const Bus& bus, const Ctrl32Link& link = {});
std::optional<Bus> fromCsv(const std::string& text, std::string* error = nullptr);

}  // namespace ctrl3d::core::bus
