#pragma once

// ctrl3CAD's live link with ROS: a WebSocket client (RFC 6455, ws://) speaking rosbridge's JSON
// protocol - subscribe to a topic, advertise and publish on one. rosbridge_server
// (rosbridge_websocket, port 9090) is the other end; it works with ROS 1 and ROS 2 alike.

#include <QByteArray>
#include <QJsonObject>
#include <QObject>
#include <QString>
#include <QTcpSocket>
#include <QUrl>

class RosBridge : public QObject {
    Q_OBJECT
public:
    explicit RosBridge(QObject* parent = nullptr);
    ~RosBridge() override;

    void open(const QUrl& url);
    void close();
    bool isOpen() const { return m_open; }

    void subscribe(const QString& topic, const QString& type, int throttleMs = 0);
    void unsubscribe(const QString& topic);
    void advertise(const QString& topic, const QString& type);
    void unadvertise(const QString& topic);
    void publish(const QString& topic, const QJsonObject& message);
    // Any rosbridge operation.
    void send(const QJsonObject& operation);

    // A WebSocket frame for a text message (client frames are masked) and the reading of the
    // server's frames: what the tests use.
    static QByteArray textFrame(const QByteArray& payload, quint32 mask);
    static QByteArray acceptKey(const QByteArray& key);

signals:
    void opened();
    void closed(const QString& reason);
    void message(const QString& topic, const QJsonObject& message);  // a 'publish' from the server
    void received(const QJsonObject& operation);                     // every operation from the server

private:
    void onConnected();
    void onReadyRead();
    void handleFrame(int opcode, const QByteArray& payload);
    void sendFrame(int opcode, const QByteArray& payload);
    void fail(const QString& reason);

    QTcpSocket m_socket;
    QUrl m_url;
    QByteArray m_key;
    QByteArray m_buffer;
    QByteArray m_fragments;
    int m_fragmentOpcode = 0;
    bool m_handshake = false;
    bool m_open = false;
};
