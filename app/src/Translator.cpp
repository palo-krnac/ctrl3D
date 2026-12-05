#include "Translator.h"

#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLocale>

QStringList TableTranslator::available() {
    QStringList codes = {QStringLiteral("en")};
    const QStringList files = QDir(QStringLiteral(":/i18n")).entryList({QStringLiteral("*.json")});
    for (const QString& file : files) {
        codes << file.left(file.size() - 5);
    }
    codes.sort();
    return codes;
}

QString TableTranslator::nativeName(const QString& code) {
    const QLocale locale(code);
    QString name = locale.nativeLanguageName();
    if (name.isEmpty()) {
        return code;
    }
    name[0] = name[0].toUpper();
    return name;
}

QString TableTranslator::resolve(const QString& setting) {
    const QStringList codes = available();
    if (setting != QLatin1String("auto") && codes.contains(setting)) {
        return setting;
    }
    const QString system = QLocale::system().name().left(2).toLower();
    return codes.contains(system) ? system : QStringLiteral("en");
}

QHash<QString, QString> TableTranslator::read(const QString& code) {
    QHash<QString, QString> table;
    QFile file(QStringLiteral(":/i18n/%1.json").arg(code));
    if (!file.open(QIODevice::ReadOnly)) {
        return table;
    }
    const QJsonObject object = QJsonDocument::fromJson(file.readAll()).object();
    for (auto it = object.begin(); it != object.end(); ++it) {
        const QString text = it.value().toString();
        if (!text.isEmpty()) {
            table.insert(it.key(), text);
        }
    }
    return table;
}

bool TableTranslator::loadLanguage(const QString& code) {
    m_table.clear();
    if (code == QLatin1String("en")) {
        return false;
    }
    m_table = read(code);
    return !m_table.isEmpty();
}

QString TableTranslator::translate(const char*, const char* sourceText, const char*, int) const {
    const QString source = QString::fromUtf8(sourceText);
    const auto found = m_table.constFind(source);
    return found != m_table.constEnd() ? *found : QString();
}
