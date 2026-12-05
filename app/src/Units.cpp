#include "Units.h"

#include <QDialog>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QLocale>
#include <QRegularExpression>

namespace {

Units::System g_system = Units::System::Metric;

QString trimmed(QString text) {
    const QString point = QLocale().decimalPoint();
    if (!text.contains(point)) {
        return text;
    }
    while (text.endsWith(QLatin1Char('0'))) {
        text.chop(1);
    }
    if (text.endsWith(point)) {
        text.chop(point.size());
    }
    return text;
}

}  // namespace

namespace Units {

void set(System system) { g_system = system; }
System system() { return g_system; }

double factor() { return g_system == System::Imperial ? 25.4 : 1.0; }

QString suffix() { return g_system == System::Imperial ? QStringLiteral("in") : QStringLiteral("mm"); }

QString format(double millimetres) {
    // Inches need one more decimal to be as fine as thousandths of a millimetre.
    const int decimals = g_system == System::Imperial ? 4 : 3;
    QLocale locale;
    locale.setNumberOptions(QLocale::OmitGroupSeparator);
    return trimmed(locale.toString(millimetres / factor(), 'f', decimals));
}

QString format(double value, int power, int decimals) {
    double scale = 1.0;
    for (int i = 0; i < power; ++i) {
        scale *= factor();
    }
    return QLocale().toString(value / scale, 'f', decimals);
}

QString retag(QString text) {
    if (g_system == System::Imperial) {
        // Only where "mm" stands as a unit, not inside a word.
        static const QRegularExpression unit(QStringLiteral("(?<![\\p{L}])mm(?![\\p{L}])"),
                                             QRegularExpression::UseUnicodePropertiesOption);
        text.replace(unit, QStringLiteral("in"));
    }
    return text;
}

}  // namespace Units

LengthSpin::LengthSpin(QWidget* parent) : QDoubleSpinBox(parent) {
    setDecimals(6);  // of a millimetre: what is kept, not what is shown
    setRange(0.001, 1000000.0);
    setSingleStep(Units::factor() >= 2.0 ? 2.54 : 1.0);  // a tenth of an inch, or a millimetre
    setSuffix(QStringLiteral(" ") + Units::suffix());
    setKeyboardTracking(false);  // apply on Enter or when leaving the field
}

QString LengthSpin::textFromValue(double value) const {
    return Units::format(value);
}

QString LengthSpin::bare(const QString& text) const {
    QString number = text;
    if (!suffix().isEmpty() && number.endsWith(suffix())) {
        number.chop(suffix().size());
    }
    return number.trimmed();
}

double LengthSpin::valueFromText(const QString& text) const {
    bool ok = false;
    QString number = bare(text);
    double shown = locale().toDouble(number, &ok);
    if (!ok) {
        // A point typed where the language writes a comma, or the other way round.
        shown = number.replace(QLatin1Char(','), QLatin1Char('.')).toDouble(&ok);
    }
    return ok ? shown * Units::factor() : value();
}

QValidator::State LengthSpin::validate(QString& text, int&) const {
    static const QRegularExpression number(QStringLiteral("^-?[0-9]*[.,]?[0-9]*$"));
    const QString typed = bare(text);
    if (!number.match(typed).hasMatch()) {
        return QValidator::Invalid;
    }
    static const QRegularExpression digit(QStringLiteral("[0-9]"));
    return typed.contains(digit) ? QValidator::Acceptable : QValidator::Intermediate;
}

double askLength(QWidget* parent, const QString& title, QString label, double value, double minimum,
                 double maximum, bool* accepted) {
    label.replace(QStringLiteral(" (mm)"), QString());
    label.replace(QStringLiteral("(mm, "), QStringLiteral("("));
    QDialog dialog(parent);
    dialog.setWindowTitle(title);
    auto* form = new QFormLayout(&dialog);
    auto* spin = new LengthSpin(&dialog);
    spin->setRange(minimum, maximum);
    spin->setValue(value);
    spin->setMinimumWidth(140);
    form->addRow(label, spin);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    spin->selectAll();
    const bool ok = dialog.exec() == QDialog::Accepted;
    if (accepted != nullptr) {
        *accepted = ok;
    }
    spin->interpretText();
    return ok ? spin->value() : value;
}
