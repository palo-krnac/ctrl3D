#pragma once

#include <QHash>
#include <QString>
#include <QStringList>
#include <QTranslator>

// The window is written in Slovak; every other language is a table from the
// Slovak text to its translation, kept as a JSON file in the resources
// (:/i18n/<code>.json). A text the table lacks is shown in English when the
// English table has it, else as it is written.
class TableTranslator : public QTranslator {
public:
    explicit TableTranslator(QObject* parent = nullptr) : QTranslator(parent) {}

    // Languages there is a table for, with "sk" for the built-in one.
    static QStringList available();
    // The name of a language in that language ("Deutsch").
    static QString nativeName(const QString& code);
    // The code to use for a setting: itself, or for "auto" the system's
    // language when there is a table for it, else English.
    static QString resolve(const QString& setting);

    // Loads the table of a language; false when there is none ("sk" has
    // none and needs none).
    bool loadLanguage(const QString& code);

    bool isEmpty() const override { return m_table.isEmpty() && m_fallback.isEmpty(); }
    QString translate(const char* context, const char* sourceText, const char* disambiguation,
                      int n) const override;

private:
    static QHash<QString, QString> read(const QString& code);

    QHash<QString, QString> m_table;
    QHash<QString, QString> m_fallback;  // English
};
