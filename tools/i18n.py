#!/usr/bin/env python3
"""Translation tables of the ctrl3CAD window.

The window is written in English. Every other language is a JSON file in
app/resources/i18n that maps each English text to its translation.

  tools/i18n.py list           the texts found in the sources, as JSON
  tools/i18n.py check          every table: texts it lacks and texts it no longer needs
  tools/i18n.py check --strict the same, failing when a table lacks a text
"""
import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
SOURCES = sorted((ROOT / "app" / "src").glob("*.cpp")) + [ROOT / "core" / "src" / name for name in ("JointReport.cpp", "ReportWriter.h", "SteelStudies.cpp", "SteelHallModel.cpp", "SteelPartModels.cpp", "Bill.cpp")] + [ROOT / "io" / "src" / "BillSheets.cpp"] + sorted((ROOT / "core" / "src").glob("Study*.cpp"))
TABLES = ROOT / "app" / "resources" / "i18n"

# tr(, FIELD( or QT_TRANSLATE_NOOP("Context", followed by one or more string literals.
START = re.compile(r'\b(?:tr\(|FIELD\(|QT_TR_NOOP\(|QT_TRANSLATE_NOOP\(\s*"[^"]*"\s*,)\s*')
LITERAL = re.compile(r'"((?:[^"\\]|\\.)*)"\s*')
ESCAPES = {"n": "\n", "t": "\t", '"': '"', "\\": "\\"}


def unescape(text):
    return re.sub(r"\\(.)", lambda m: ESCAPES.get(m.group(1), m.group(1)), text)


def texts():
    found = []
    for path in SOURCES:
        source = path.read_text(encoding="utf-8")
        for start in START.finditer(source):
            position = start.end()
            parts = []
            while True:
                literal = LITERAL.match(source, position)
                if not literal:
                    break
                parts.append(unescape(literal.group(1)))
                position = literal.end()
            if parts:
                text = "".join(parts)
                if text not in found:
                    found.append(text)
    return found


def main():
    command = sys.argv[1] if len(sys.argv) > 1 else "check"
    wanted = texts()
    if command == "list":
        json.dump(wanted, sys.stdout, ensure_ascii=False, indent=1)
        print()
        return 0
    failed = False
    for table in sorted(TABLES.glob("*.json")):
        have = json.loads(table.read_text(encoding="utf-8"))
        missing = [text for text in wanted if not have.get(text)]
        unused = [text for text in have if text not in wanted]
        print(f"{table.stem}: {len(wanted) - len(missing)} of {len(wanted)} texts, "
              f"{len(unused)} no longer used")
        for text in missing[:400]:
            print("  missing:", json.dumps(text, ensure_ascii=False))
        for text in unused[:50]:
            print("  unused:", json.dumps(text, ensure_ascii=False))
        # Placeholders must survive translation.
        for text, translated in have.items():
            if sorted(re.findall(r"%\d", text)) != sorted(re.findall(r"%\d", translated)):
                print("  placeholders differ:", json.dumps(text, ensure_ascii=False))
                failed = True
        if missing and "--strict" in sys.argv:
            failed = True
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
