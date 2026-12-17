# Plán 001: Motion

Vychádza z `spec.md` a z princípov v `.specify/memory/constitution.md`.

## Architektúra

| Vrstva | Čo pribudne |
|---|---|
| core | `Motion.h`: osi, prvky, väzby, výpočty (ustálený stav, dimenzovanie, simulácia v čase); diely Toolboxu (vedenia, skrutky, motion prvky, snímače, ozubenia) v systéme `PipingKind` ako doteraz; motion schéma ako výkres (Underlay ako P&ID); G-kód (interpreter, plánovač) ako samostatná knižnica `gcode`; robotická kinematika `Robot.h` |
| geom | väzba osí na komponenty (transformácie v čase), kolízie počas pohybu (už existujúce `findClashes`), detekčné zóny snímačov |
| io | `.ctrl3dlib`, URDF, postprocesory robotov, tabuľky signálov (xlsx, PLCopen XML) |
| runtime | nová knižnica `sim`: zbernica signálov, virtuálne pohony, adaptéry (vnútorný ctrl32, OPC UA, Modbus TCP, PLCSIM Advanced); beží mimo hlavného vlákna |
| mcp | nástroje pre každú funkciu (`linear_axis`, `motion_*`, `simulate`, `gcode_*`, `robot_*`, `signals`, `video`) |
| app | Toolbox, dialógy, panel simulácie (časová os, grafy, signály), editor motion schémy, export videa |

## Dátový model
- Motion model je uložený vo vlastnostiach zostavy (ako trasy, rozvádzače): `Motion <meno>` = text so
  zoznamom prvkov, ich parametrov, osí a väzieb na komponenty. Prvky v 3D sú komponenty z Toolboxu
  pomenované `<meno>: <označenie> <diel>`.
- Os: id, druh (rotačná, lineárna), komponenty, ktoré nesie, a ich os pohybu v zostave.
- Výsledky simulácie: časové rady na os (súbor vedľa zostavy), nie v zostave.

## Výpočty
- Ustálený stav a dimenzovanie: graf prvkov, šírenie kinematiky od motora, síl a momentov späť.
- Čas: pevný krok (1 ms), zotrvačnosti prepočítané na os; pružné väzby ako tuhosť a tlmenie.
- Normy a vzorce sú v testoch overené proti príkladom z literatúry a katalógov.

## Video
Render po krokoch existujúcim rendererom, kódovanie cez FFmpeg (knižnica libav*, voliteľná pri builde;
bez nej sekvencia PNG).

## Riziká
- Údaje výrobcov: katalógové hodnoty sú približné, prepisovateľné; modely výrobcov podľa licencie.
- PLCSIM Advanced: len Windows, licencia Siemens; adaptér voliteľný.
- Veľké zostavy v simulácii: animuje sa len to, čo je naviazané na os; zvyšok je statický.

## Poradie (každý bod samostatný PR, obrázky v každom)
1. Lineárne vedenia a skrutky v Toolboxe, výpočet životnosti, zostavenie lineárnej osi (R1.1-R1.4).
2. Motion prvky a os, ustálený stav, motion schéma so značkami (R2, R3, R4.1).
3. Snímače v Toolboxe (R5).
4. Dimenzovanie a simulácia v čase, grafy, navíjačka (R4.2-R4.4).
5. 3D animácia, kolízie v pohybe, video (R7).
6. Zbernica signálov, virtuálne pohony, runtime ctrl32, adaptéry (R6).
7. G-kód (R8).
8. Roboty a postprocesory (R9).
9. Ozubenia (R10), modely výrobcov (R11), guľaté a kladkové vedenia (R1.5) - popri tom.
