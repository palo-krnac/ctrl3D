// ctrl3CAD's live link with ROS: a small WebSocket client and rosbridge's protocol.

#include "RosBridge.h"

#include <QCryptographicHash>
#include <QJsonDocument>
#include <QRandomGenerator>

RosBridge::RosBridge(QObject* parent) : QObject(parent) {
    connect(&m_socket, &QTcpSocket::connected, this, &RosBridge::onConnected);
    connect(&m_socket, &QTcpSocket::readyRead, this, &RosBridge::onReadyRead);
    connect(&m_socket, &QTcpSocket::disconnected, this, [this] {
        const bool was = m_open || m_handshake;
        m_open = false;
        m_handshake = false;
        if (was) emit closed(tr("The connection was closed"));
    });
    connect(&m_socket, &QTcpSocket::errorOccurred, this, [this](QAbstractSocket::SocketError) { fail(m_socket.errorString()); });
}

RosBridge::~RosBridge() {
    // Quietly: whoever listens may be gone already.
    disconnect(&m_socket, nullptr, this, nullptr);
    m_open = false;
    m_handshake = false;
    m_socket.abort();
}

QByteArray RosBridge::acceptKey(const QByteArray& key) {
    return QCryptographicHash::hash(key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11", QCryptographicHash::Sha1).toBase64();
}

QByteArray RosBridge::textFrame(const QByteArray& payload, quint32 mask) {
    QByteArray frame;
    frame.append(char(0x81));  // FIN, text
    const qint64 n = payload.size();
    if (n < 126) {
        frame.append(char(0x80 | n));
    } else if (n < 65536) {
        frame.append(char(0x80 | 126));
        frame.append(char((n >> 8) & 0xFF));
        frame.append(char(n & 0xFF));
    } else {
        frame.append(char(0x80 | 127));
        for (int k = 7; k >= 0; --k) frame.append(char((n >> (8 * k)) & 0xFF));
    }
    const char m[4] = {char(mask >> 24), char(mask >> 16), char(mask >> 8), char(mask)};
    frame.append(m, 4);
    for (qint64 i = 0; i < n; ++i) frame.append(char(payload[i] ^ m[i % 4]));
    return frame;
}

void RosBridge::open(const QUrl& url) {
    close();
    m_url = url;
    m_buffer.clear();
    m_fragments.clear();
    QByteArray raw(16, '\0');
    for (char& c : raw) c = char(QRandomGenerator::global()->bounded(256));
    m_key = raw.toBase64();
    m_handshake = true;
    m_socket.connectToHost(url.host(), quint16(url.port(9090)));
}

void RosBridge::close() {
    if (m_open) sendFrame(0x8, QByteArray::fromHex("03e8"));
    m_open = false;
    m_handshake = false;
    m_socket.abort();
}

void RosBridge::fail(const QString& reason) {
    const bool was = m_open || m_handshake;
    m_open = false;
    m_handshake = false;
    m_socket.abort();
    if (was) emit closed(reason);
}

void RosBridge::onConnected() {
    QString path = m_url.path(QUrl::FullyEncoded);
    if (path.isEmpty()) path = QStringLiteral("/");
    if (m_url.hasQuery()) path += QLatin1Char('?') + m_url.query(QUrl::FullyEncoded);
    QByteArray request;
    request += "GET " + path.toUtf8() + " HTTP/1.1\r\n";
    request += "Host: " + m_url.host().toUtf8() + ":" + QByteArray::number(m_url.port(9090)) + "\r\n";
    request += "Upgrade: websocket\r\nConnection: Upgrade\r\n";
    request += "Sec-WebSocket-Key: " + m_key + "\r\nSec-WebSocket-Version: 13\r\n\r\n";
    m_socket.write(request);
}

void RosBridge::onReadyRead() {
    m_buffer += m_socket.readAll();
    if (m_handshake) {
        const int end = m_buffer.indexOf("\r\n\r\n");
        if (end < 0) {
            if (m_buffer.size() > 65536) fail(tr("The server did not answer as a WebSocket"));
            return;
        }
        const QByteArray head = m_buffer.left(end);
        m_buffer.remove(0, end + 4);
        const bool upgraded = head.startsWith("HTTP/1.1 101") || head.startsWith("HTTP/1.0 101");
        if (!upgraded || !head.toLower().contains("sec-websocket-accept: " + acceptKey(m_key).toLower())) {
            fail(tr("The server did not accept the WebSocket: %1").arg(QString::fromUtf8(head.left(head.indexOf('\r')))));
            return;
        }
        m_handshake = false;
        m_open = true;
        emit opened();
    }
    // Frames: FIN, opcode; length (7, 16 or 64 bits); a server's frames are not masked.
    for (;;) {
        if (m_buffer.size() < 2) return;
        const auto b0 = quint8(m_buffer[0]), b1 = quint8(m_buffer[1]);
        qint64 length = b1 & 0x7F;
        int at = 2;
        if (length == 126) {
            if (m_buffer.size() < 4) return;
            length = (qint64(quint8(m_buffer[2])) << 8) | quint8(m_buffer[3]);
            at = 4;
        } else if (length == 127) {
            if (m_buffer.size() < 10) return;
            length = 0;
            for (int k = 0; k < 8; ++k) length = (length << 8) | quint8(m_buffer[2 + k]);
            at = 10;
        }
        const bool masked = (b1 & 0x80) != 0;
        if (masked) at += 4;
        if (m_buffer.size() < at + length) return;
        QByteArray payload = m_buffer.mid(at, length);
        if (masked) {
            const QByteArray mask = m_buffer.mid(at - 4, 4);
            for (qint64 i = 0; i < length; ++i) payload[i] = char(payload[i] ^ mask[i % 4]);
        }
        m_buffer.remove(0, at + length);
        const int opcode = b0 & 0x0F;
        const bool fin = (b0 & 0x80) != 0;
        if (opcode == 0x0) {
            m_fragments += payload;
            if (fin) {
                handleFrame(m_fragmentOpcode, m_fragments);
                m_fragments.clear();
            }
        } else if (!fin && opcode < 0x8) {
            m_fragmentOpcode = opcode;
            m_fragments = payload;
        } else {
            handleFrame(opcode, payload);
        }
        if (!m_open) return;
    }
}

void RosBridge::handleFrame(int opcode, const QByteArray& payload) {
    switch (opcode) {
        case 0x1:
        case 0x2: {
            const QJsonDocument doc = QJsonDocument::fromJson(payload);
            if (!doc.isObject()) return;
            const QJsonObject op = doc.object();
            emit received(op);
            if (op.value(QStringLiteral("op")).toString() == QStringLiteral("publish")) {
                emit message(op.value(QStringLiteral("topic")).toString(), op.value(QStringLiteral("msg")).toObject());
            }
            break;
        }
        case 0x8:
            sendFrame(0x8, payload.left(2));
            fail(tr("The server closed the connection"));
            break;
        case 0x9:
            sendFrame(0xA, payload);
            break;
        default:
            break;
    }
}

void RosBridge::sendFrame(int opcode, const QByteArray& payload) {
    if (m_socket.state() != QAbstractSocket::ConnectedState) return;
    QByteArray frame = textFrame(payload, QRandomGenerator::global()->generate());
    frame[0] = char(0x80 | opcode);
    m_socket.write(frame);
}

void RosBridge::send(const QJsonObject& operation) {
    if (!m_open) return;
    sendFrame(0x1, QJsonDocument(operation).toJson(QJsonDocument::Compact));
}

void RosBridge::subscribe(const QString& topic, const QString& type, int throttleMs) {
    QJsonObject op{{QStringLiteral("op"), QStringLiteral("subscribe")}, {QStringLiteral("topic"), topic}, {QStringLiteral("type"), type}};
    if (throttleMs > 0) op.insert(QStringLiteral("throttle_rate"), throttleMs);
    send(op);
}

void RosBridge::unsubscribe(const QString& topic) { send({{QStringLiteral("op"), QStringLiteral("unsubscribe")}, {QStringLiteral("topic"), topic}}); }

void RosBridge::advertise(const QString& topic, const QString& type) {
    send({{QStringLiteral("op"), QStringLiteral("advertise")}, {QStringLiteral("topic"), topic}, {QStringLiteral("type"), type}});
}

void RosBridge::unadvertise(const QString& topic) { send({{QStringLiteral("op"), QStringLiteral("unadvertise")}, {QStringLiteral("topic"), topic}}); }

void RosBridge::publish(const QString& topic, const QJsonObject& message) {
    send({{QStringLiteral("op"), QStringLiteral("publish")}, {QStringLiteral("topic"), topic}, {QStringLiteral("msg"), message}});
}
