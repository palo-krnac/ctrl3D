#include "SettingsDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeySequenceEdit>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QStackedWidget>
#include <QTreeWidget>
#include <QVBoxLayout>

#include "Icons.h"
#include "Theme.h"
#include "Translator.h"

namespace {

// A line of small grey text under a control.
QLabel* hint(const QString& text, QWidget* parent) {
    auto* label = new QLabel(text, parent);
    label->setObjectName(QStringLiteral("settingsHint"));
    label->setWordWrap(true);
    return label;
}

// A page: its controls at the top, empty space below.
QFormLayout* pageLayout(QWidget* page) {
    auto* outer = new QVBoxLayout(page);
    outer->setContentsMargins(0, 0, 0, 0);
    auto* form = new QFormLayout;
    form->setVerticalSpacing(10);
    form->setHorizontalSpacing(16);
    outer->addLayout(form);
    outer->addStretch(1);
    return form;
}

const int kIdRole = Qt::UserRole;

}  // namespace

SettingsDialog::SettingsDialog(const Settings& settings, std::vector<CommandInfo> commands,
                               QWidget* parent)
    : QDialog(parent), m_settings(settings), m_commands(std::move(commands)) {
    setWindowTitle(tr("Nastavenia"));
    resize(820, 560);

    auto* outer = new QHBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(0);

    m_menu = new QListWidget(this);
    m_menu->setObjectName(QStringLiteral("settingsMenu"));
    m_menu->setFixedWidth(210);
    m_menu->setIconSize(QSize(18, 18));
    outer->addWidget(m_menu);

    auto* right = new QVBoxLayout;
    right->setContentsMargins(24, 20, 24, 16);
    right->setSpacing(14);
    m_title = new QLabel(this);
    m_title->setObjectName(QStringLiteral("settingsTitle"));
    right->addWidget(m_title);
    m_pages = new QStackedWidget(this);
    right->addWidget(m_pages, 1);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    buttons->button(QDialogButtonBox::Ok)->setText(tr("Uložiť"));
    buttons->button(QDialogButtonBox::Cancel)->setText(tr("Zrušiť"));
    connect(buttons, &QDialogButtonBox::accepted, this, &SettingsDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &SettingsDialog::reject);
    right->addWidget(buttons);
    outer->addLayout(right, 1);

    addPage(QStringLiteral("eye"), tr("Zobrazenie"), displayPage());
    addPage(QStringLiteral("sun"), tr("Vzhľad"), appearancePage());
    addPage(QStringLiteral("file"), tr("Jazyk"), languagePage());
    addPage(QStringLiteral("pencil"), tr("Skica"), sketchPage());
    addPage(QStringLiteral("pointer"), tr("Myš"), mousePage());
    addPage(QStringLiteral("settings"), tr("Klávesové skratky"), shortcutsPage());

    connect(m_menu, &QListWidget::currentRowChanged, this, [this](int row) {
        if (row < 0) {
            return;
        }
        m_pages->setCurrentIndex(row);
        m_title->setText(m_menu->item(row)->text());
    });
    m_menu->setCurrentRow(0);
}

void SettingsDialog::addPage(const QString& icon, const QString& title, QWidget* page) {
    m_menu->addItem(new QListWidgetItem(Icons::get(icon), title));
    m_pages->addWidget(page);
}

QWidget* SettingsDialog::displayPage() {
    auto* page = new QWidget(this);
    QFormLayout* form = pageLayout(page);
    m_quality = new QComboBox(page);
    m_quality->addItems({tr("Nízka (rýchle)"), tr("Stredná"), tr("Vysoká (hladké oblúky)")});
    m_quality->setCurrentIndex(m_settings.quality);
    form->addRow(tr("Kvalita zobrazenia:"), m_quality);
    form->addRow(QString(), hint(tr("Vyššia kvalita delí oblé plochy jemnejšie. Veľké zostavy sa pri "
                                    "nej otáčajú pomalšie."), page));
    m_smoothing = new QCheckBox(tr("Vyhladzovať hrany"), page);
    m_smoothing->setChecked(m_settings.smoothing);
    form->addRow(QString(), m_smoothing);
    return page;
}

QWidget* SettingsDialog::appearancePage() {
    auto* page = new QWidget(this);
    QFormLayout* form = pageLayout(page);
    m_scheme = new QComboBox(page);
    for (const QString& id : Theme::schemeIds()) {
        m_scheme->addItem(Theme::schemeName(id), id);
    }
    m_scheme->setCurrentIndex(std::max(0, m_scheme->findData(m_settings.scheme)));
    form->addRow(tr("Farebná schéma:"), m_scheme);
    form->addRow(QString(), hint(tr("Čiernobiele schémy nepoužívajú žiadnu farbu. Ostatné označujú "
                                    "aktívny nástroj a výber jednou farbou; ikony ostávajú "
                                    "jednofarebné vo všetkých."), page));
    return page;
}

QWidget* SettingsDialog::languagePage() {
    auto* page = new QWidget(this);
    QFormLayout* form = pageLayout(page);
    m_language = new QComboBox(page);
    m_language->addItem(tr("Podľa systému"), QStringLiteral("auto"));
    for (const QString& code : TableTranslator::available()) {
        m_language->addItem(TableTranslator::nativeName(code), code);
    }
    m_language->setCurrentIndex(std::max(0, m_language->findData(m_settings.language)));
    form->addRow(tr("Jazyk programu:"), m_language);
    form->addRow(QString(), hint(tr("Zmena jazyka sa prejaví po opätovnom spustení programu."), page));
    return page;
}

QWidget* SettingsDialog::sketchPage() {
    auto* page = new QWidget(this);
    QFormLayout* form = pageLayout(page);
    m_gridSnap = new QCheckBox(tr("Prichytávať body skice na mriežku"), page);
    m_gridSnap->setChecked(m_settings.gridSnap);
    form->addRow(m_gridSnap);
    form->addRow(hint(tr("Mriežka sa riadi priblížením: čím bližšie, tým jemnejší krok."), page));
    return page;
}

SettingsDialog::BindingRow SettingsDialog::bindingRow(const MouseBinding& binding) {
    BindingRow row;
    row.button = new QComboBox(this);
    row.button->addItem(tr("Stredné tlačidlo (koliesko)"), static_cast<int>(Qt::MiddleButton));
    row.button->addItem(tr("Pravé tlačidlo"), static_cast<int>(Qt::RightButton));
    row.modifier = new QComboBox(this);
    row.modifier->addItem(tr("bez klávesu"), static_cast<int>(Qt::NoModifier));
    row.modifier->addItem(QStringLiteral("Ctrl"), static_cast<int>(Qt::ControlModifier));
    row.modifier->addItem(QStringLiteral("Shift"), static_cast<int>(Qt::ShiftModifier));
    row.modifier->addItem(QStringLiteral("Alt"), static_cast<int>(Qt::AltModifier));
    showBinding(row, binding);
    return row;
}

void SettingsDialog::showBinding(const BindingRow& row, const MouseBinding& binding) {
    row.button->setCurrentIndex(std::max(0, row.button->findData(static_cast<int>(binding.button))));
    row.modifier->setCurrentIndex(
        std::max(0, row.modifier->findData(static_cast<int>(binding.modifier))));
}

MouseBinding SettingsDialog::bindingOf(const BindingRow& row) {
    MouseBinding binding;
    binding.button = static_cast<Qt::MouseButton>(row.button->currentData().toInt());
    binding.modifier = static_cast<Qt::KeyboardModifier>(row.modifier->currentData().toInt());
    return binding;
}

QWidget* SettingsDialog::mousePage() {
    auto* page = new QWidget(this);
    auto* outer = new QVBoxLayout(page);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(12);

    auto* buttonsBox = new QGroupBox(tr("Tlačidlá v 3D okne"), page);
    auto* buttonsForm = new QFormLayout(buttonsBox);
    const auto addBinding = [&](const QString& label, BindingRow& row, const MouseBinding& binding) {
        row = bindingRow(binding);
        auto* line = new QHBoxLayout;
        line->addWidget(row.button, 2);
        line->addWidget(new QLabel(QStringLiteral("+"), buttonsBox));
        line->addWidget(row.modifier, 1);
        buttonsForm->addRow(label, line);
    };
    addBinding(tr("Otáčanie:"), m_rotate, m_settings.rotate);
    addBinding(tr("Posun:"), m_pan, m_settings.pan);
    addBinding(tr("Priblíženie ťahaním:"), m_zoom, m_settings.zoom);
    buttonsForm->addRow(hint(tr("Ľavé tlačidlo vyberá a kreslí. Dvojklik stredným tlačidlom zobrazí "
                                "celý model. V skici pravé tlačidlo ukončí reťaz čiar."), buttonsBox));
    outer->addWidget(buttonsBox);

    auto* speedBox = new QGroupBox(tr("Rýchlosť a koliesko"), page);
    auto* speedForm = new QFormLayout(speedBox);
    m_rotateSpeed = new QDoubleSpinBox(speedBox);
    m_rotateSpeed->setRange(0.05, 2.0);
    m_rotateSpeed->setSingleStep(0.05);
    m_rotateSpeed->setDecimals(2);
    m_rotateSpeed->setSuffix(tr(" ° na bod"));
    m_rotateSpeed->setValue(m_settings.rotateSpeed);
    speedForm->addRow(tr("Rýchlosť otáčania:"), m_rotateSpeed);
    m_wheelStep = new QSpinBox(speedBox);
    m_wheelStep->setRange(2, 60);
    m_wheelStep->setSuffix(QStringLiteral(" %"));
    m_wheelStep->setValue(m_settings.wheelStep);
    speedForm->addRow(tr("Krok kolieska:"), m_wheelStep);
    m_invertWheel = new QCheckBox(tr("Obrátiť smer kolieska"), speedBox);
    m_invertWheel->setChecked(m_settings.invertWheel);
    speedForm->addRow(m_invertWheel);
    m_zoomToCursor = new QCheckBox(tr("Približovať k miestu pod kurzorom"), speedBox);
    m_zoomToCursor->setChecked(m_settings.zoomToCursor);
    speedForm->addRow(m_zoomToCursor);
    outer->addWidget(speedBox);

    auto* defaults = new QPushButton(tr("Predvolené nastavenie myši"), page);
    connect(defaults, &QPushButton::clicked, this, [this] {
        const Settings standard;
        showBinding(m_rotate, standard.rotate);
        showBinding(m_pan, standard.pan);
        showBinding(m_zoom, standard.zoom);
        m_rotateSpeed->setValue(standard.rotateSpeed);
        m_wheelStep->setValue(standard.wheelStep);
        m_invertWheel->setChecked(standard.invertWheel);
        m_zoomToCursor->setChecked(standard.zoomToCursor);
    });
    auto* line = new QHBoxLayout;
    line->addWidget(defaults);
    line->addStretch(1);
    outer->addLayout(line);
    outer->addStretch(1);
    return page;
}

QWidget* SettingsDialog::shortcutsPage() {
    auto* page = new QWidget(this);
    auto* outer = new QVBoxLayout(page);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(10);

    m_filter = new QLineEdit(page);
    m_filter->setPlaceholderText(tr("Hľadať príkaz…"));
    m_filter->setClearButtonEnabled(true);
    outer->addWidget(m_filter);

    m_shortcuts = new QTreeWidget(page);
    m_shortcuts->setColumnCount(3);
    m_shortcuts->setHeaderLabels({tr("Príkaz"), tr("Skratka"), tr("Predvolená")});
    m_shortcuts->setRootIsDecorated(false);
    m_shortcuts->setUniformRowHeights(true);
    m_shortcuts->header()->setStretchLastSection(false);
    m_shortcuts->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    m_shortcuts->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    m_shortcuts->header()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    outer->addWidget(m_shortcuts, 1);

    auto* line = new QHBoxLayout;
    line->addWidget(new QLabel(tr("Nová skratka:"), page));
    m_sequence = new QKeySequenceEdit(page);
    m_sequence->setEnabled(false);
    line->addWidget(m_sequence, 1);
    auto* clear = new QPushButton(tr("Vymazať"), page);
    auto* standard = new QPushButton(tr("Predvolená"), page);
    auto* all = new QPushButton(tr("Obnoviť všetky"), page);
    line->addWidget(clear);
    line->addWidget(standard);
    line->addWidget(all);
    outer->addLayout(line);
    outer->addWidget(hint(tr("Vyber príkaz, klikni do poľa a stlač klávesy. Jedno písmeno bez Ctrl "
                             "je tiež skratka (napríklad L pre čiaru)."), page));

    fillShortcuts();

    connect(m_filter, &QLineEdit::textChanged, this, [this](const QString& text) {
        for (int i = 0; i < m_shortcuts->topLevelItemCount(); ++i) {
            QTreeWidgetItem* item = m_shortcuts->topLevelItem(i);
            item->setHidden(!text.isEmpty() && !item->text(0).contains(text, Qt::CaseInsensitive) &&
                            !item->text(1).contains(text, Qt::CaseInsensitive));
        }
    });
    connect(m_shortcuts, &QTreeWidget::itemSelectionChanged, this, &SettingsDialog::shortcutSelected);
    connect(m_sequence, &QKeySequenceEdit::editingFinished, this, [this] {
        // One key press is one shortcut; chords of several are cut to the first.
        const QKeySequence typed = m_sequence->keySequence();
        setSelectedShortcut(typed.isEmpty() ? typed : QKeySequence(typed[0]));
    });
    connect(clear, &QPushButton::clicked, this, [this] { setSelectedShortcut(QKeySequence()); });
    connect(standard, &QPushButton::clicked, this, [this] {
        const QList<QTreeWidgetItem*> chosen = m_shortcuts->selectedItems();
        if (chosen.isEmpty()) {
            return;
        }
        const QString id = chosen.front()->data(0, kIdRole).toString();
        for (const CommandInfo& command : m_commands) {
            if (command.id == id) {
                setSelectedShortcut(command.standard);
            }
        }
    });
    connect(all, &QPushButton::clicked, this, [this] {
        for (CommandInfo& command : m_commands) {
            command.current = command.standard;
        }
        fillShortcuts();
    });
    return page;
}

void SettingsDialog::fillShortcuts() {
    m_shortcuts->clear();
    for (const CommandInfo& command : m_commands) {
        auto* item = new QTreeWidgetItem(m_shortcuts);
        item->setText(0, command.title);
        item->setText(1, command.current.toString(QKeySequence::NativeText));
        item->setText(2, command.standard.toString(QKeySequence::NativeText));
        item->setData(0, kIdRole, command.id);
    }
    m_shortcuts->sortItems(0, Qt::AscendingOrder);
    if (m_sequence != nullptr) {
        m_sequence->clear();
        m_sequence->setEnabled(false);
    }
}

void SettingsDialog::shortcutSelected() {
    const QList<QTreeWidgetItem*> chosen = m_shortcuts->selectedItems();
    m_sequence->setEnabled(!chosen.isEmpty());
    if (chosen.isEmpty()) {
        m_sequence->clear();
        return;
    }
    const QString id = chosen.front()->data(0, kIdRole).toString();
    for (const CommandInfo& command : m_commands) {
        if (command.id == id) {
            m_sequence->setKeySequence(command.current);
        }
    }
}

void SettingsDialog::setSelectedShortcut(const QKeySequence& sequence) {
    const QList<QTreeWidgetItem*> chosen = m_shortcuts->selectedItems();
    if (chosen.isEmpty()) {
        return;
    }
    const QString id = chosen.front()->data(0, kIdRole).toString();
    for (CommandInfo& command : m_commands) {
        if (command.id == id) {
            command.current = sequence;
        }
    }
    chosen.front()->setText(1, sequence.toString(QKeySequence::NativeText));
    m_sequence->setKeySequence(sequence);
}

void SettingsDialog::accept() {
    // Two drags must not share a button and key, and two commands a shortcut.
    const MouseBinding rotate = bindingOf(m_rotate), pan = bindingOf(m_pan), zoom = bindingOf(m_zoom);
    if (rotate == pan || rotate == zoom || pan == zoom) {
        m_menu->setCurrentRow(4);
        QMessageBox::warning(this, tr("Nastavenia"),
                             tr("Otáčanie, posun a priblíženie musia mať každé iné tlačidlo alebo "
                                "iný kláves."));
        return;
    }
    for (std::size_t i = 0; i < m_commands.size(); ++i) {
        if (m_commands[i].current.isEmpty()) {
            continue;
        }
        for (std::size_t j = i + 1; j < m_commands.size(); ++j) {
            if (m_commands[i].current == m_commands[j].current) {
                m_menu->setCurrentRow(5);
                QMessageBox::warning(
                    this, tr("Nastavenia"),
                    tr("Skratku %1 majú dva príkazy: „%2“ a „%3“. Jednému ju zmeň alebo vymaž.")
                        .arg(m_commands[i].current.toString(QKeySequence::NativeText),
                             m_commands[i].title, m_commands[j].title));
                return;
            }
        }
    }
    QDialog::accept();
}

Settings SettingsDialog::result() const {
    Settings settings = m_settings;
    settings.quality = m_quality->currentIndex();
    settings.smoothing = m_smoothing->isChecked();
    settings.scheme = m_scheme->currentData().toString();
    settings.language = m_language->currentData().toString();
    settings.gridSnap = m_gridSnap->isChecked();
    settings.rotate = bindingOf(m_rotate);
    settings.pan = bindingOf(m_pan);
    settings.zoom = bindingOf(m_zoom);
    settings.rotateSpeed = m_rotateSpeed->value();
    settings.wheelStep = m_wheelStep->value();
    settings.invertWheel = m_invertWheel->isChecked();
    settings.zoomToCursor = m_zoomToCursor->isChecked();
    settings.shortcuts.clear();
    for (const CommandInfo& command : m_commands) {
        if (command.current != command.standard) {
            settings.shortcuts[command.id] = command.current;
        }
    }
    return settings;
}
