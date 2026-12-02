// ctrl3d-cli: headless ctrl3D.
//
//   ctrl3d-cli mcp        run the Model Context Protocol server on stdin/stdout
//   ctrl3d-cli --version  print the version

#include <iostream>
#include <string_view>

#include "ctrl3d/mcp/Server.h"

namespace {

void printUsage(std::ostream& out) {
    out << "ctrl3d-cli " << CTRL3D_VERSION << "\n\n"
        << "Usage:\n"
        << "  ctrl3d-cli mcp        Run the MCP server on stdin/stdout (for AI agents)\n"
        << "  ctrl3d-cli --version  Print the version\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    const std::string_view command = argc > 1 ? argv[1] : "";

    if (command == "mcp") {
        // stdout carries protocol messages only; diagnostics go to stderr.
        std::ios::sync_with_stdio(false);
        ctrl3d::mcp::Server server;
        server.run(std::cin, std::cout);
        return 0;
    }
    if (command == "--version" || command == "-v") {
        std::cout << CTRL3D_VERSION << '\n';
        return 0;
    }
    printUsage(command.empty() || command == "--help" || command == "-h" ? std::cout : std::cerr);
    return command.empty() || command == "--help" || command == "-h" ? 0 : 2;
}
