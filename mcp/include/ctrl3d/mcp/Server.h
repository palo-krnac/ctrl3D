#pragma once

#include <iosfwd>
#include <memory>
#include <string>

namespace ctrl3d::mcp {

// Model Context Protocol server for one ctrl3CAD session.
//
// It speaks JSON-RPC 2.0 and exposes the document as tools, so an AI agent
// can read and edit a design. Every edit goes through the same undoable
// commands the UI uses. The server has no dependency on Qt and runs
// headless (see ctrl3d-cli) or, later, attached to the running application.
class Server {
public:
    Server();
    ~Server();
    Server(const Server&) = delete;
    Server& operator=(const Server&) = delete;

    // Handles one JSON-RPC message. Returns the response as one line of
    // JSON, or an empty string when the message was a notification.
    std::string handleMessage(const std::string& message);

    // stdio transport: one JSON message per line, until end of input.
    void run(std::istream& in, std::ostream& out);

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

}  // namespace ctrl3d::mcp
