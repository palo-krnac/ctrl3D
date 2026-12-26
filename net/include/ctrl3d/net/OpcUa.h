#pragma once

// OPC UA server of virtual commissioning: every signal of the bus a variable node
// ns=2;s=ctrl3CAD.<name> under Objects/ctrl3CAD, its value the machine's (inputs of the PLC read-only,
// its outputs writable), as a real machine's OPC UA server would offer them. Endpoints with security
// None (if allowed) and Basic256Sha256, Aes128_Sha256_RsaOaep and Aes256_Sha256_RsaPss in Sign and
// SignAndEncrypt; the server's own certificate made once (self-signed) and kept; client
// certificates trusted all or from a list; login anonymous and / or by user name and password.

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/geom/Commissioning.h"

namespace ctrl3d::net {

struct Certificate {
    std::string certificate, privateKey;  // DER
};
// A self-signed application instance certificate: its URI and host in the alternative names.
Certificate makeCertificate(const std::string& applicationUri, const std::string& host, int keyBits = 2048, int days = 3650);

struct OpcUaSetup {
    int port = 4840;
    bool allowNone = true;  // an endpoint without security (as many PLCs start); off: discovery only
    bool anonymous = true;
    std::vector<std::pair<std::string, std::string>> users;  // user name, password
    bool trustAll = true;  // client certificates: all, or only these (DER or PEM)
    std::vector<std::string> trusted;
    Certificate own;  // empty: made for the run
    std::string applicationUri = "urn:ctrl3D:commissioning";
};

class OpcUaServer {
public:
    OpcUaServer(geom::Commissioning& machine, OpcUaSetup setup);
    ~OpcUaServer();
    OpcUaServer(const OpcUaServer&) = delete;
    OpcUaServer& operator=(const OpcUaServer&) = delete;
    // Listening; false and why if not.
    bool start(std::string* error = nullptr);
    void stop();
    bool running() const;
    // Its network work, not waiting (from the owner's loop, as often as the machine's cycle).
    void iterate();
    std::string endpointUrl() const;
    int sessions() const;
    // Each open session: its security and its login ("SignAndEncrypt Basic256Sha256, plc").
    std::vector<std::string> sessionInfo() const;
    // The machine served: a new one (its drives set again) keeps the server and its clients.
    void setMachine(geom::Commissioning& machine);
    // How many values the clients wrote.
    long writes() const;
    struct Impl;

private:
    std::unique_ptr<Impl> m;
};

// A client of the same stack, for tests and tools: connect with a security mode ("None", "Sign",
// "SignAndEncrypt") and policy ("Basic256Sha256"...), read and write the machine's signals.
class OpcUaClient {
public:
    OpcUaClient();
    ~OpcUaClient();
    OpcUaClient(const OpcUaClient&) = delete;
    OpcUaClient& operator=(const OpcUaClient&) = delete;
    bool connect(const std::string& url, const std::string& mode = "None", const std::string& policy = "Basic256Sha256", const std::string& user = {},
                 const std::string& password = {}, Certificate own = {}, std::string* error = nullptr);
    void disconnect();
    // A signal by name (ns=2;s=ctrl3CAD.<name>); false if it could not.
    bool read(const std::string& name, double& value, std::string* error = nullptr);
    bool write(const std::string& name, double value, std::string* error = nullptr);
    // The security of the channel it got: "None", "Sign" or "SignAndEncrypt" and the policy URI.
    std::string security() const;
    struct Impl;

private:
    std::unique_ptr<Impl> m;
};

}  // namespace ctrl3d::net
