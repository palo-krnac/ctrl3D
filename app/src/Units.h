#pragma once

#include <QDoubleSpinBox>
#include <QString>

// The unit lengths are shown and typed in. The model itself is always in
// millimetres; only what the user sees and types is converted.
namespace Units {

enum class System { Metric, Imperial };

void set(System system);
System system();

// Millimetres in one displayed unit: 1 for mm, 25.4 for inches.
double factor();
// "mm" or "in".
QString suffix();
// A length in millimetres as a number in the displayed unit, without the
// unit, trailing zeros removed.
QString format(double millimetres);
// The same with fixed decimals, for powers of the unit: 1 a length, 2 an
// area, 3 a volume.
QString format(double value, int power, int decimals);
// A finished text in which lengths were written as numbers of the displayed
// unit but named "mm": the names are put right ("mm³" becomes "in³").
QString retag(QString text);

}  // namespace Units

// A field for a length. Its value is always in millimetres, whatever unit it
// shows and takes.
class LengthSpin : public QDoubleSpinBox {
public:
    explicit LengthSpin(QWidget* parent = nullptr);

    QString textFromValue(double value) const override;
    double valueFromText(const QString& text) const override;
    QValidator::State validate(QString& text, int& position) const override;

private:
    QString bare(const QString& text) const;
};

// Asks for one length in a small dialog; the value and the limits are in
// millimetres. 'label' may name millimetres ("Radius (mm):"); the name is
// taken out, since the field shows the unit.
double askLength(QWidget* parent, const QString& title, QString label, double value, double minimum,
                 double maximum, bool* accepted);
