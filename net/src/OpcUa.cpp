// OPC UA server (and client) of virtual commissioning on open62541 with mbedTLS.

#include "ctrl3d/net/OpcUa.h"

#include <open62541.h>

#include <cmath>
#include <cstring>
#include <map>
#include <mutex>

#ifndef _WIN32
#include <cerrno>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace ctrl3d::net {

namespace {

// The identifiers keep the first name of the program, so certificates and clients made with it stay valid.
const char* const kNamespace = "urn:ctrl3D:signals";

UA_ByteString bytes(const std::string& s) {
    UA_ByteString b;
    b.length = s.size();
    b.data = reinterpret_cast<UA_Byte*>(const_cast<char*>(s.data()));
    return b;
}
std::string text(const UA_ByteString& b) { return std::string(reinterpret_cast<const char*>(b.data), b.length); }

// The OPC UA data type of an IEC 61131-3 type.
const UA_DataType* typeOf(const std::string& iec) {
    if (iec == "BOOL") return &UA_TYPES[UA_TYPES_BOOLEAN];
    if (iec == "BYTE" || iec == "USINT") return &UA_TYPES[UA_TYPES_BYTE];
    if (iec == "SINT") return &UA_TYPES[UA_TYPES_SBYTE];
    if (iec == "WORD" || iec == "UINT") return &UA_TYPES[UA_TYPES_UINT16];
    if (iec == "INT") return &UA_TYPES[UA_TYPES_INT16];
    if (iec == "DWORD" || iec == "UDINT") return &UA_TYPES[UA_TYPES_UINT32];
    if (iec == "DINT") return &UA_TYPES[UA_TYPES_INT32];
    if (iec == "LINT") return &UA_TYPES[UA_TYPES_INT64];
    if (iec == "REAL") return &UA_TYPES[UA_TYPES_FLOAT];
    return &UA_TYPES[UA_TYPES_DOUBLE];
}

// A number in a variant of a type (and back).
void putNumber(UA_Variant* v, const UA_DataType* type, double x) {
    union {
        UA_Boolean b;
        UA_Byte u8;
        UA_SByte s8;
        UA_UInt16 u16;
        UA_Int16 s16;
        UA_UInt32 u32;
        UA_Int32 s32;
        UA_Int64 s64;
        UA_Float f;
        UA_Double d;
    } n;
    std::memset(&n, 0, sizeof n);
    const double r = std::round(x);
    switch (type->typeKind) {
        case UA_DATATYPEKIND_BOOLEAN: n.b = x != 0.0; break;
        case UA_DATATYPEKIND_BYTE: n.u8 = static_cast<UA_Byte>(static_cast<long long>(r) & 0xFF); break;
        case UA_DATATYPEKIND_SBYTE: n.s8 = static_cast<UA_SByte>(r); break;
        case UA_DATATYPEKIND_UINT16: n.u16 = static_cast<UA_UInt16>(static_cast<long long>(r) & 0xFFFF); break;
        case UA_DATATYPEKIND_INT16: n.s16 = static_cast<UA_Int16>(r); break;
        case UA_DATATYPEKIND_UINT32: n.u32 = static_cast<UA_UInt32>(static_cast<long long>(r) & 0xFFFFFFFF); break;
        case UA_DATATYPEKIND_INT32: n.s32 = static_cast<UA_Int32>(r); break;
        case UA_DATATYPEKIND_INT64: n.s64 = static_cast<UA_Int64>(r); break;
        case UA_DATATYPEKIND_FLOAT: n.f = static_cast<UA_Float>(x); break;
        default: n.d = x; break;
    }
    UA_Variant_setScalarCopy(v, &n, type);
}
bool getNumber(const UA_Variant& v, double& x) {
    if (!UA_Variant_isScalar(&v) || !v.type) return false;
    switch (v.type->typeKind) {
        case UA_DATATYPEKIND_BOOLEAN: x = *static_cast<UA_Boolean*>(v.data) ? 1.0 : 0.0; return true;
        case UA_DATATYPEKIND_BYTE: x = *static_cast<UA_Byte*>(v.data); return true;
        case UA_DATATYPEKIND_SBYTE: x = *static_cast<UA_SByte*>(v.data); return true;
        case UA_DATATYPEKIND_UINT16: x = *static_cast<UA_UInt16*>(v.data); return true;
        case UA_DATATYPEKIND_INT16: x = *static_cast<UA_Int16*>(v.data); return true;
        case UA_DATATYPEKIND_UINT32: x = *static_cast<UA_UInt32*>(v.data); return true;
        case UA_DATATYPEKIND_INT32: x = *static_cast<UA_Int32*>(v.data); return true;
        case UA_DATATYPEKIND_INT64: x = static_cast<double>(*static_cast<UA_Int64*>(v.data)); return true;
        case UA_DATATYPEKIND_UINT64: x = static_cast<double>(*static_cast<UA_UInt64*>(v.data)); return true;
        case UA_DATATYPEKIND_FLOAT: x = *static_cast<UA_Float*>(v.data); return true;
        case UA_DATATYPEKIND_DOUBLE: x = *static_cast<UA_Double*>(v.data); return true;
        default: return false;
    }
}

std::string statusText(UA_StatusCode s) { return UA_StatusCode_name(s); }

// Is another program listening on the port? The stack binds with SO_REUSEPORT (so it can come back
// at once after a stop); a plain bind with SO_REUSEADDR alone tells whether a listener is there.
bool portTaken(int port) {
#ifdef _WIN32
    (void)port;
    return false;  // no reuse there: the stack's own bind fails
#else
    const auto tryBind = [port](int family) {
        const int fd = ::socket(family, SOCK_STREAM, 0);
        if (fd < 0) return false;  // no such family here
        int on = 1;
        ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
        bool taken = false;
        if (family == AF_INET6) {
            ::setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &on, sizeof on);
            sockaddr_in6 a{};
            a.sin6_family = AF_INET6;
            a.sin6_port = htons(static_cast<std::uint16_t>(port));
            a.sin6_addr = in6addr_any;
            taken = ::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 && errno == EADDRINUSE;
        } else {
            sockaddr_in a{};
            a.sin_family = AF_INET;
            a.sin_port = htons(static_cast<std::uint16_t>(port));
            a.sin_addr.s_addr = htonl(INADDR_ANY);
            taken = ::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 && errno == EADDRINUSE;
        }
        ::close(fd);
        return taken;
    };
    return tryBind(AF_INET) || tryBind(AF_INET6);
#endif
}

}  // namespace

Certificate makeCertificate(const std::string& applicationUri, const std::string& host, int keyBits, int days) {
    Certificate out;
    UA_String subject[3] = {UA_STRING_STATIC("C=SK"), UA_STRING_STATIC("O=ctrl3CAD"), UA_STRING_STATIC("CN=ctrl3CAD virtual commissioning")};
    const std::string uri = "URI:" + applicationUri, dns = "DNS:" + host;
    UA_String alt[2] = {UA_STRING(const_cast<char*>(uri.c_str())), UA_STRING(const_cast<char*>(dns.c_str()))};
    UA_KeyValueMap params = UA_KEYVALUEMAP_NULL;
    UA_UInt16 bits = static_cast<UA_UInt16>(keyBits), expires = static_cast<UA_UInt16>(days);
    UA_KeyValueMap_setScalar(&params, UA_QUALIFIEDNAME(0, const_cast<char*>("key-size-bits")), &bits, &UA_TYPES[UA_TYPES_UINT16]);
    UA_KeyValueMap_setScalar(&params, UA_QUALIFIEDNAME(0, const_cast<char*>("expires-in-days")), &expires, &UA_TYPES[UA_TYPES_UINT16]);
    UA_ByteString key = UA_BYTESTRING_NULL, cert = UA_BYTESTRING_NULL;
    UA_Logger quiet = UA_Log_Stdout_withLevel(UA_LOGLEVEL_ERROR);
    if (UA_CreateCertificate(&quiet, subject, 3, alt, 2, UA_CERTIFICATEFORMAT_DER, &params, &key, &cert) == UA_STATUSCODE_GOOD) {
        out.certificate = text(cert);
        out.privateKey = text(key);
    }
    UA_ByteString_clear(&key);
    UA_ByteString_clear(&cert);
    UA_KeyValueMap_clear(&params);
    return out;
}

// ---------------------------------------------------------------------------------------- server

struct OpcUaServer::Impl {
    geom::Commissioning* machine = nullptr;
    OpcUaSetup setup;
    UA_Server* server = nullptr;
    bool running = false;
    long writes = 0;
    struct Node {
        Impl* owner;
        std::string name;
        const UA_DataType* type;
        bool output;
    };
    std::vector<std::unique_ptr<Node>> nodes;
    // The sessions open now: how each came (its security, its login), by session id.
    std::map<std::string, std::string> sessions;
    UA_StatusCode (*activate)(UA_Server*, UA_AccessControl*, const UA_EndpointDescription*, const UA_ByteString*, const UA_NodeId*,
                              const UA_ExtensionObject*, void**) = nullptr;
    void (*closing)(UA_Server*, UA_AccessControl*, const UA_NodeId*, void*) = nullptr;

    static std::mutex& registryLock() {
        static std::mutex m;
        return m;
    }
    static std::map<UA_Server*, Impl*>& registry() {
        static std::map<UA_Server*, Impl*> r;
        return r;
    }
    static Impl* of(UA_Server* server) {
        std::lock_guard<std::mutex> lock(registryLock());
        const auto f = registry().find(server);
        return f == registry().end() ? nullptr : f->second;
    }
    static std::string key(const UA_NodeId* id) {
        UA_String out = UA_STRING_NULL;
        UA_NodeId_print(id, &out);
        std::string k(reinterpret_cast<const char*>(out.data), out.length);
        UA_String_clear(&out);
        return k;
    }
    static UA_StatusCode activateSession(UA_Server* server, UA_AccessControl* ac, const UA_EndpointDescription* endpoint, const UA_ByteString* certificate,
                                         const UA_NodeId* sessionId, const UA_ExtensionObject* token, void** context) {
        Impl* self = of(server);
        if (!self || !self->activate) return UA_STATUSCODE_BADINTERNALERROR;
        const UA_StatusCode s = self->activate(server, ac, endpoint, certificate, sessionId, token, context);
        if (s == UA_STATUSCODE_GOOD) {
            static const char* const modes[] = {"Invalid", "None", "Sign", "SignAndEncrypt"};
            std::string policy(reinterpret_cast<const char*>(endpoint->securityPolicyUri.data), endpoint->securityPolicyUri.length);
            if (const auto hash = policy.find('#'); hash != std::string::npos) policy = policy.substr(hash + 1);
            std::string who = "anonymous";
            if (token && token->encoding >= UA_EXTENSIONOBJECT_DECODED && token->content.decoded.type == &UA_TYPES[UA_TYPES_USERNAMEIDENTITYTOKEN]) {
                const auto* u = static_cast<const UA_UserNameIdentityToken*>(token->content.decoded.data);
                who = std::string(reinterpret_cast<const char*>(u->userName.data), u->userName.length);
            }
            const int mode = endpoint->securityMode <= 3 ? static_cast<int>(endpoint->securityMode) : 0;
            self->sessions[key(sessionId)] = std::string(modes[mode]) + (mode > 1 ? " " + policy : std::string()) + ", " + who;
        }
        return s;
    }
    static void closeSession(UA_Server* server, UA_AccessControl* ac, const UA_NodeId* sessionId, void* context) {
        Impl* self = of(server);
        if (!self) return;
        self->sessions.erase(key(sessionId));
        if (self->closing) self->closing(server, ac, sessionId, context);
    }

    static UA_StatusCode read(UA_Server*, const UA_NodeId*, void*, const UA_NodeId*, void* context, UA_Boolean timestamp, const UA_NumericRange*,
                              UA_DataValue* value) {
        const auto* node = static_cast<Node*>(context);
        putNumber(&value->value, node->type, node->owner->machine ? node->owner->machine->value(node->name) : 0.0);
        value->hasValue = true;
        if (timestamp) {
            value->sourceTimestamp = UA_DateTime_now();
            value->hasSourceTimestamp = true;
        }
        return UA_STATUSCODE_GOOD;
    }
    static UA_StatusCode write(UA_Server*, const UA_NodeId*, void*, const UA_NodeId*, void* context, const UA_NumericRange* range,
                               const UA_DataValue* value) {
        auto* node = static_cast<Node*>(context);
        if (!node->output) return UA_STATUSCODE_BADNOTWRITABLE;
        if (range) return UA_STATUSCODE_BADINDEXRANGEINVALID;
        if (!value->hasValue || value->value.type != node->type) return UA_STATUSCODE_BADTYPEMISMATCH;
        double x = 0.0;
        if (!getNumber(value->value, x)) return UA_STATUSCODE_BADTYPEMISMATCH;
        if (!node->owner->machine || !node->owner->machine->setValue(node->name, x)) return UA_STATUSCODE_BADNOTWRITABLE;
        ++node->owner->writes;
        return UA_STATUSCODE_GOOD;
    }

    void close() {
        if (!server) return;
        if (running) UA_Server_run_shutdown(server);
        {
            std::lock_guard<std::mutex> lock(registryLock());
            registry().erase(server);
        }
        sessions.clear();
        UA_Server_delete(server);
        server = nullptr;
        running = false;
    }
};

OpcUaServer::OpcUaServer(geom::Commissioning& machine, OpcUaSetup setup) : m(std::make_unique<Impl>()) {
    m->machine = &machine;
    m->setup = std::move(setup);
}

OpcUaServer::~OpcUaServer() { stop(); }

void OpcUaServer::setMachine(geom::Commissioning& machine) { m->machine = &machine; }

bool OpcUaServer::start(std::string* error) {
    stop();
    auto fail = [&](const std::string& why) {
        if (error) *error = why;
        m->close();
        return false;
    };
    if (portTaken(m->setup.port)) return fail("port " + std::to_string(m->setup.port) + " is in use by another program");
    if (m->setup.own.certificate.empty()) m->setup.own = makeCertificate(m->setup.applicationUri, "localhost");
    if (m->setup.own.certificate.empty()) return fail("cannot make the server's certificate");

    UA_ServerConfig config;
    std::memset(&config, 0, sizeof config);
    config.logging = UA_Log_Stdout_new(UA_LOGLEVEL_ERROR);
    std::vector<UA_ByteString> trusted;
    for (const auto& t : m->setup.trusted) trusted.push_back(bytes(t));
    const UA_ByteString certificate = bytes(m->setup.own.certificate), key = bytes(m->setup.own.privateKey);
    UA_StatusCode s = UA_ServerConfig_setDefaultWithSecurityPolicies(&config, static_cast<UA_UInt16>(m->setup.port), &certificate, &key, trusted.data(),
                                                                     trusted.size(), nullptr, 0, nullptr, 0);
    if (s != UA_STATUSCODE_GOOD) {
        UA_ServerConfig_clean(&config);
        return fail("server configuration: " + statusText(s));
    }
    // Its name and URI as in its certificate.
    UA_String_clear(&config.applicationDescription.applicationUri);
    config.applicationDescription.applicationUri = UA_STRING_ALLOC(m->setup.applicationUri.c_str());
    UA_LocalizedText_clear(&config.applicationDescription.applicationName);
    config.applicationDescription.applicationName = UA_LOCALIZEDTEXT_ALLOC("en", "ctrl3CAD virtual commissioning");
    config.securityPolicyNoneDiscoveryOnly = !m->setup.allowNone;
#ifdef _WIN32
    config.tcpReuseAddr = false;  // there it would let a second server take the port
#endif
    if (m->setup.trustAll) {
        if (config.secureChannelPKI.clear) config.secureChannelPKI.clear(&config.secureChannelPKI);
        UA_CertificateVerification_AcceptAll(&config.secureChannelPKI);
        if (config.sessionPKI.clear) config.sessionPKI.clear(&config.sessionPKI);
        UA_CertificateVerification_AcceptAll(&config.sessionPKI);
    }
    // Login: anonymous and / or the users (their passwords only over an encrypted policy).
    std::vector<UA_UsernamePasswordLogin> logins;
    for (const auto& [user, password] : m->setup.users) {
        UA_UsernamePasswordLogin l;
        l.username = UA_STRING(const_cast<char*>(user.c_str()));
        l.password = UA_STRING(const_cast<char*>(password.c_str()));
        logins.push_back(l);
    }
    if (config.accessControl.clear) config.accessControl.clear(&config.accessControl);
    s = UA_AccessControl_default(&config, m->setup.anonymous, nullptr, logins.size(), logins.data());
    if (s != UA_STATUSCODE_GOOD) {
        UA_ServerConfig_clean(&config);
        return fail("access control: " + statusText(s));
    }
    m->server = UA_Server_newWithConfig(&config);
    if (!m->server) return fail("cannot make the server");
    {
        // Its sessions followed through the access control.
        std::lock_guard<std::mutex> lock(Impl::registryLock());
        Impl::registry()[m->server] = m.get();
        UA_AccessControl& ac = UA_Server_getConfig(m->server)->accessControl;
        m->activate = ac.activateSession;
        m->closing = ac.closeSession;
        ac.activateSession = &Impl::activateSession;
        ac.closeSession = &Impl::closeSession;
    }

    // The signals: Objects/ctrl3CAD/<name>, ns=2;s=ctrl3CAD.<name>.
    const UA_UInt16 ns = UA_Server_addNamespace(m->server, kNamespace);
    UA_ObjectAttributes folder = UA_ObjectAttributes_default;
    folder.displayName = UA_LOCALIZEDTEXT(const_cast<char*>("en"), const_cast<char*>("ctrl3CAD"));
    const UA_NodeId folderId = UA_NODEID_STRING(ns, const_cast<char*>("ctrl3CAD"));
    UA_Server_addObjectNode(m->server, folderId, UA_NODEID_NUMERIC(0, UA_NS0ID_OBJECTSFOLDER), UA_NODEID_NUMERIC(0, UA_NS0ID_ORGANIZES),
                            UA_QUALIFIEDNAME(ns, const_cast<char*>("ctrl3CAD")), UA_NODEID_NUMERIC(0, UA_NS0ID_FOLDERTYPE), folder, nullptr, nullptr);
    m->nodes.clear();
    for (const auto& sig : m->machine->bus().list) {
        auto node = std::make_unique<Impl::Node>(Impl::Node{m.get(), sig.name, typeOf(sig.type), sig.direction != "input"});
        UA_VariableAttributes attr = UA_VariableAttributes_default;
        attr.displayName = UA_LOCALIZEDTEXT(const_cast<char*>("en"), const_cast<char*>(sig.name.c_str()));
        if (!sig.comment.empty()) attr.description = UA_LOCALIZEDTEXT(const_cast<char*>("en"), const_cast<char*>(sig.comment.c_str()));
        attr.dataType = node->type->typeId;
        attr.valueRank = UA_VALUERANK_SCALAR;
        attr.accessLevel = UA_ACCESSLEVELMASK_READ | (node->output ? UA_ACCESSLEVELMASK_WRITE : 0);
        attr.userAccessLevel = attr.accessLevel;
        const std::string id = "ctrl3CAD." + sig.name;
        UA_DataSource source;
        source.read = &Impl::read;
        source.write = &Impl::write;
        s = UA_Server_addDataSourceVariableNode(m->server, UA_NODEID_STRING(ns, const_cast<char*>(id.c_str())), folderId,
                                                UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), UA_QUALIFIEDNAME(ns, const_cast<char*>(sig.name.c_str())),
                                                UA_NODEID_NUMERIC(0, UA_NS0ID_BASEDATAVARIABLETYPE), attr, source, node.get(), nullptr);
        if (s != UA_STATUSCODE_GOOD) return fail(sig.name + ": " + statusText(s));
        m->nodes.push_back(std::move(node));
    }
    s = UA_Server_run_startup(m->server);
    if (s != UA_STATUSCODE_GOOD) return fail("cannot listen on port " + std::to_string(m->setup.port) + ": " + statusText(s));
    m->running = true;
    return true;
}

void OpcUaServer::stop() { m->close(); }

bool OpcUaServer::running() const { return m->running; }

void OpcUaServer::iterate() {
    if (m->running) UA_Server_run_iterate(m->server, false);
}

std::string OpcUaServer::endpointUrl() const { return "opc.tcp://localhost:" + std::to_string(m->setup.port); }

int OpcUaServer::sessions() const { return m->running ? static_cast<int>(m->sessions.size()) : 0; }

std::vector<std::string> OpcUaServer::sessionInfo() const {
    std::vector<std::string> out;
    for (const auto& [id, how] : m->sessions) out.push_back(how);
    return out;
}

long OpcUaServer::writes() const { return m->writes; }

// ---------------------------------------------------------------------------------------- client

struct OpcUaClient::Impl {
    UA_Client* client = nullptr;
    std::string mode = "None", policy;
    UA_UInt16 ns = 2;
    std::map<std::string, const UA_DataType*> types;
};

OpcUaClient::OpcUaClient() : m(std::make_unique<Impl>()) {}
OpcUaClient::~OpcUaClient() { disconnect(); }

void OpcUaClient::disconnect() {
    if (!m->client) return;
    UA_Client_disconnect(m->client);
    UA_Client_delete(m->client);
    m->client = nullptr;
    m->types.clear();
}

bool OpcUaClient::connect(const std::string& url, const std::string& mode, const std::string& policy, const std::string& user, const std::string& password,
                          Certificate own, std::string* error) {
    disconnect();
    UA_ClientConfig made;
    std::memset(&made, 0, sizeof made);
    made.logging = UA_Log_Stdout_new(UA_LOGLEVEL_ERROR);
    UA_ClientConfig* config = &made;
    const std::string uri = "urn:ctrl3D:client";
    if (mode != "None") {
        if (own.certificate.empty()) own = makeCertificate(uri, "localhost");
        UA_ClientConfig_setDefaultEncryption(config, bytes(own.certificate), bytes(own.privateKey), nullptr, 0, nullptr, 0);
        if (config->certificateVerification.clear) config->certificateVerification.clear(&config->certificateVerification);
        UA_CertificateVerification_AcceptAll(&config->certificateVerification);
        config->securityMode = mode == "Sign" ? UA_MESSAGESECURITYMODE_SIGN : UA_MESSAGESECURITYMODE_SIGNANDENCRYPT;
        UA_String_clear(&config->securityPolicyUri);
        config->securityPolicyUri = UA_STRING_ALLOC(("http://opcfoundation.org/UA/SecurityPolicy#" + policy).c_str());
        UA_String_clear(&config->clientDescription.applicationUri);
        config->clientDescription.applicationUri = UA_STRING_ALLOC(uri.c_str());
    } else {
        UA_ClientConfig_setDefault(config);
        config->securityMode = UA_MESSAGESECURITYMODE_NONE;
    }
    m->client = UA_Client_newWithConfig(config);
    if (!m->client) {
        if (error) *error = "cannot make the client";
        return false;
    }
    m->mode = mode;
    m->policy = mode == "None" ? "None" : policy;
    const UA_StatusCode s = user.empty() ? UA_Client_connect(m->client, url.c_str())
                                         : UA_Client_connectUsername(m->client, url.c_str(), user.c_str(), password.c_str());
    if (s != UA_STATUSCODE_GOOD) {
        if (error) *error = statusText(s);
        disconnect();
        return false;
    }
    // The signals' namespace.
    UA_UInt16 index = 2;
    UA_String space = UA_STRING(const_cast<char*>(kNamespace));
    if (UA_Client_NamespaceGetIndex(m->client, &space, &index) == UA_STATUSCODE_GOOD) m->ns = index;
    return true;
}

bool OpcUaClient::read(const std::string& name, double& value, std::string* error) {
    if (!m->client) return false;
    const std::string id = "ctrl3CAD." + name;
    UA_Variant v;
    UA_Variant_init(&v);
    const UA_StatusCode s = UA_Client_readValueAttribute(m->client, UA_NODEID_STRING(m->ns, const_cast<char*>(id.c_str())), &v);
    bool ok = s == UA_STATUSCODE_GOOD && getNumber(v, value);
    if (ok) m->types[name] = v.type;
    if (!ok && error) *error = statusText(s);
    UA_Variant_clear(&v);
    return ok;
}

bool OpcUaClient::write(const std::string& name, double value, std::string* error) {
    if (!m->client) return false;
    if (!m->types.count(name)) {
        double ignored = 0.0;
        if (!read(name, ignored, error)) return false;
    }
    const std::string id = "ctrl3CAD." + name;
    UA_Variant v;
    UA_Variant_init(&v);
    putNumber(&v, m->types[name], value);
    const UA_StatusCode s = UA_Client_writeValueAttribute(m->client, UA_NODEID_STRING(m->ns, const_cast<char*>(id.c_str())), &v);
    UA_Variant_clear(&v);
    if (s != UA_STATUSCODE_GOOD && error) *error = statusText(s);
    return s == UA_STATUSCODE_GOOD;
}

std::string OpcUaClient::security() const { return m->mode + " " + m->policy; }

}  // namespace ctrl3d::net
