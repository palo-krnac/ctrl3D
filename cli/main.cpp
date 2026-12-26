// ctrl3d-cli: headless ctrl3CAD.
//
//   ctrl3d-cli mcp        run the Model Context Protocol server on stdin/stdout
//   ctrl3d-cli simplify-stl <in.stl> <out.stl> <triangles>   simplify a mesh, keeping its colours
//   ctrl3d-cli urdf <file.urdf|.xacro> <robot folder> [name:=value...] [--packages <folder>]
//                         a ROS description turned into a ctrl3CAD robot folder
//   ctrl3d-cli --version  print the version

#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>

#include "ctrl3d/geom/MeshFile.h"
#include "ctrl3d/geom/Urdf.h"
#include "ctrl3d/io/RobotFiles.h"
#include "ctrl3d/mcp/Server.h"

namespace {

void printUsage(std::ostream& out) {
    out << "ctrl3d-cli " << CTRL3D_VERSION << "\n\n"
        << "Usage:\n"
        << "  ctrl3d-cli mcp        Run the MCP server on stdin/stdout (for AI agents)\n"
        << "  ctrl3d-cli simplify-stl <in.stl> <out.stl> <triangles>\n"
        << "                        Simplify a mesh to about that many triangles, keeping its colours\n"
        << "  ctrl3d-cli urdf <file.urdf|.xacro> <robot folder> [name:=value...] [--packages <folder>] [--triangles <n>]\n"
        << "                        Turn a ROS robot description into a ctrl3CAD robot (folder '-': print the URDF)\n"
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
    if (command == "urdf" && argc >= 4) {
        ctrl3d::geom::UrdfOptions options;
        for (int i = 4; i < argc; ++i) {
            const std::string a = argv[i];
            if (a == "--packages" && i + 1 < argc) {
                options.packageFolders.push_back(argv[++i]);
            } else if (a == "--triangles" && i + 1 < argc) {
                options.maxTriangles = static_cast<std::size_t>(std::atol(argv[++i]));
            } else if (const auto eq = a.find(":="); eq != std::string::npos) {
                options.args[a.substr(0, eq)] = a.substr(eq + 2);
            }
        }
        std::string error;
        if (std::string_view(argv[3]) == "-") {
            const auto text = ctrl3d::geom::expandXacro(argv[2], options, &error);
            if (!text) {
                std::cerr << error << '\n';
                return 1;
            }
            std::cout << *text;
            return 0;
        }
        const auto robot = ctrl3d::geom::readUrdf(argv[2], options, &error);
        if (!robot || !ctrl3d::geom::writeRobotMeshes(*robot, argv[3], &error) || !ctrl3d::io::saveRobot(robot->model, argv[3], &error)) {
            std::cerr << error << '\n';
            return 1;
        }
        std::size_t triangles = 0;
        for (const auto& m : robot->meshes) triangles += m.triangleCount();
        std::cout << robot->model.name << ": " << robot->model.links.size() << " bodies, " << robot->model.joints.size() << " joints, " << triangles
                  << " triangles\n";
        for (const auto& j : robot->model.joints) {
            std::cout << "  " << j.name << (j.revolute ? " revolute " : " prismatic ") << j.low << " .. " << j.high << (j.mimic >= 0 ? " (follows)" : "") << '\n';
        }
        for (const auto& w : robot->warnings) std::cout << "  warning: " << w << '\n';
        return 0;
    }
    if (command == "--version" || command == "-v") {
        std::cout << CTRL3D_VERSION << '\n';
        return 0;
    }
    printUsage(command.empty() || command == "--help" || command == "-h" ? std::cout : std::cerr);
    return command.empty() || command == "--help" || command == "-h" ? 0 : 2;
}
