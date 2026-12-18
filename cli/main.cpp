// ctrl3d-cli: headless ctrl3D.
//
//   ctrl3d-cli mcp        run the Model Context Protocol server on stdin/stdout
//   ctrl3d-cli simplify-stl <in.stl> <out.stl> <triangles>   simplify a mesh, keeping its colours
//   ctrl3d-cli --version  print the version

#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>

#include "ctrl3d/geom/MeshFile.h"
#include "ctrl3d/mcp/Server.h"

namespace {

void printUsage(std::ostream& out) {
    out << "ctrl3d-cli " << CTRL3D_VERSION << "\n\n"
        << "Usage:\n"
        << "  ctrl3d-cli mcp        Run the MCP server on stdin/stdout (for AI agents)\n"
        << "  ctrl3d-cli simplify-stl <in.stl> <out.stl> <triangles>\n"
        << "                        Simplify a mesh to about that many triangles, keeping its colours\n"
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
    if (command == "simplify-stl" && argc == 5) {
        std::string error;
        const auto mesh = ctrl3d::geom::readStl(argv[2], &error);
        if (mesh.empty()) {
            std::cerr << argv[2] << ": " << error << '\n';
            return 1;
        }
        const auto simple = ctrl3d::geom::simplifyMesh(mesh, static_cast<std::size_t>(std::atol(argv[4])));
        if (!ctrl3d::geom::writeColouredStl(simple, argv[3])) {
            std::cerr << argv[3] << ": cannot be written\n";
            return 1;
        }
        std::cout << mesh.indices.size() / 3 << " -> " << simple.indices.size() / 3 << " triangles\n";
        return 0;
    }
    if (command == "--version" || command == "-v") {
        std::cout << CTRL3D_VERSION << '\n';
        return 0;
    }
    printUsage(command.empty() || command == "--help" || command == "-h" ? std::cout : std::cerr);
    return command.empty() || command == "--help" || command == "-h" ? 0 : 2;
}
