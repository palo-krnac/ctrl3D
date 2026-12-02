# ctrl3D

Bezplatný strojársky 3D CAD pre Windows, Linux a macOS. Ovláda sa tak, ako sú strojári zvyknutí, ikony sú čiernobiele (Tabler) a dôraz je na veľmi kvalitný render.

Stav: **M0 – kostra**. Program zatiaľ nemodeluje. Je tu rozloženie okna, navigácia v 3D, strom prvkov a prepojenie na geometrické jadro.

Špecifikácia: https://claude.ai/artifact/UWVV7Js6W3tUbmQSzRp9WX

## Štruktúra

| Priečinok | Čo obsahuje | Závisí od |
| --- | --- | --- |
| `core/` | Dokument a strom prvkov. Čisté C++20, bez Qt a bez OCCT. | nič |
| `geom/` | Rozhranie geometrie (`Kernel.h`). Jediné miesto, kde sa volá Open CASCADE. | `core` |
| `app/` | Desktopová aplikácia v Qt 6: pás príkazov, strom, 3D okno, témy, ikony. | `core`, `geom`, Qt 6 |
| `tests/` | Jednotkové testy (Catch2). | `core`, `geom` |

Vyššia vrstva volá len vrstvy pod sebou. Hlavičky OCCT sa nesmú objaviť mimo `geom/src/`.

## Zostavenie

### Len jadro a testy (bez Qt a OCCT)

Stačí CMake 3.24+ a prekladač C++20.

```
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

### Celá aplikácia

Potrebuješ:

1. **Qt 6.8** (moduly Widgets a Svg), nainštalované cez Qt Online Installer alebo `aqtinstall`.
2. **vcpkg** a premennú prostredia `VCPKG_ROOT`, ktorá naň ukazuje. Open CASCADE a Catch2 si vcpkg zostaví sám podľa `vcpkg.json`.
3. Windows: Visual Studio 2022 s C++. Linux: GCC 13+ alebo Clang 16+. macOS: Xcode 15+.

```
cmake --preset full -DCMAKE_PREFIX_PATH=<cesta k Qt, napr. C:/Qt/6.8.1/msvc2022_64>
cmake --build --preset full
```

Prvé zostavenie trvá dlho, lebo vcpkg kompiluje Open CASCADE.

## Ovládanie 3D okna

| Akcia | Ovládanie |
| --- | --- |
| Otáčanie | stredné tlačidlo myši |
| Posun | Ctrl + stredné tlačidlo |
| Zoom | koliesko alebo Shift + stredné tlačidlo |
| Zobraziť všetko | F alebo dvojklik stredným tlačidlom |
| Štandardné pohľady | Ctrl+1 až Ctrl+7 |

`Pomocník > Skúšobná kocka` vytvorí kocku cez geometrické jadro a zobrazí ju. Slúži na overenie, že Open CASCADE funguje.

## Čo je dočasné

- **3D okno** kreslí cez `QPainter` (ploché tieňovanie). Nahradí ho PBR zobrazenie vo Filamente.
- **Ikony CAD príkazov** (vysunutie, zaoblenie, škrupina…) sú najbližšie ikony z Tabler. Vlastné sa dokreslia v rovnakom štýle.
- **Texty rozhrania** sú po slovensky priamo v kóde cez `tr()`. Preklady sa doplnia.
- **Licencia** ešte nie je vybraná (LGPL 2.1 alebo MPL 2.0), preto v repozitári zatiaľ nie je súbor `LICENSE`.

## Licencie tretích strán

- Tabler Icons, MIT: `app/resources/icons/LICENSE-tabler.txt`
