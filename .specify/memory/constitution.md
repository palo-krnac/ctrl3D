# ctrl3D - princípy projektu

Platia pre každú špecifikáciu, plán a úlohu v `specs/`. Keď sa s nimi niečo bije, majú prednosť.

## I. Program je rýchly
Každá funkcia musí ostať rýchla aj pri veľkej zostave. Ťažké výpočty bežia mimo hlavného vlákna, zobrazenie
má úrovne detailu, simulácia sa dá zrýchliť aj krokovať. Spomalenie je chyba, nie vlastnosť.

## II. Presná geometria, plné rozlíšenie
Modely sú presné (B-rep, Open CASCADE), nikdy nie zjednodušené náhrady. Ozubenie je skutočná evolventa,
závit je skutočný závit. Rýchlosť sa rieši zobrazením, nie orezaním modelu.

## III. Všetko je v Toolboxe
Každý prvok, ktorý sa dá vložiť (diel, pohon, snímač, robot), je v Toolboxe s parametrami, náhľadom a
vlastnosťami pre kusovník. Generovaný diel je základ; model výrobcu (STEP) ho môže nahradiť bez straty
väzieb (porty, osi, vlastnosti).

## IV. Jeden model, viac pohľadov
3D zostava, schémy (P&ID, hydraulická, motion, elektro cez plan32) a výpočty sú pohľady na ten istý model.
Zmena v jednom sa prejaví v ostatných. Schémy sa generujú z modelu.

## V. Normy
Kde norma existuje, riadime sa ňou a uvádzame ju (ISO, EN, IEC). Výpočty majú zdroj a sú overené testom
proti známemu príkladu.

## VI. Ovládanie ako bežné strojárske CAD
Ovládanie, pojmy a postupy ako v bežných strojárskych CAD programoch. Názvy cudzích produktov sa v
programe ani v repozitári neuvádzajú ako vzor.

## VII. Testy a preklady
Každá zmena má testy (Catch2) v oboch buildoch (Open CASCADE aj NullKernel). Texty v programe sú
anglické a všetkých 8 prekladov (sk, cs, de, es, fr, hu, it, pl) je vždy úplných
(`python3 tools/i18n.py check --strict`). Ikony v štýle Tabler, čierno-biele.

## VIII. Ovládateľné cez MCP
Každá funkcia je dostupná aj ako nástroj MCP, aby sa dala skriptovať a testovať bez okna.

## IX. Otvorené prepojenia
Riadenie (PLC, roboty, CNC) sa pripája cez otvorené alebo zdokumentované rozhrania (OPC UA, Modbus TCP,
IEC 61131-3, PLCopen, G-kód ISO 6983). Cudzie licencované runtime (CODESYS, SIMATIC PLCSIM) sú voliteľné
adaptéry, nikdy podmienka.

## X. Postup
Práca ide po menších krokoch v PR, každý stavia na predchádzajúcom. Zlučuje ich autor. Každý krok končí
ukážkou: obrázky, výkres, video.
