# Špecifikácia 001: Motion - pohony, simulácia, riadenie

**Stav:** návrh · **Vetva:** `motion` · **Princípy:** `.specify/memory/constitution.md`

## Cieľ
ctrl3D má vedieť navrhnúť, prepočítať a odsimulovať celý pohyb stroja alebo linky: od motora cez spojky,
prevody a vedenia po pracovnú os, s výpočtom všetkých veličín (otáčky, momenty, sily, ťahy, výkony,
životnosti), s pohybom v 3D, videom, snímačmi, PLC logikou, G-kódom a robotmi. Schéma pohonu sa kreslí
ako jednopólová kinematická schéma so značkami.

## Používatelia a scenáre
1. **Navíjačka:** konštruktér zloží motor, spojku, planétovú prevodovku a navíjačku. Zadá rýchlosť pásu a
   ťah; program vypočíta otáčky, moment a výkon na každej osi v čase od prázdnej dutinky po plný kotúč a
   povie, či motor a prevodovka vyhovujú.
2. **Portál podľa G-kódu:** používateľ nakreslí portál z lineárnych vedení a guľôčkových skrutiek z
   Toolboxu, priradí osi X, Y, Z, načíta G-kód a pustí simuláciu: portál sa hýbe, nástroj kreslí dráhu,
   pri osiach sú sily a momenty, výsledok je video.
3. **Virtuálne uvedenie do prevádzky:** linka so snímačmi a pohonmi sa pripojí na PLC program (vnútorný
   runtime ctrl32, CODESYS, SIMATIC PLCSIM Advanced, skutočné PLC). Program riadi simuláciu, snímače mu
   vracajú stavy.
4. **Robotická bunka:** robot KUKA, ABB alebo Fanuc vezme diel z dopravníka a položí ho do stroja. Dráha sa
   naučí v 3D, skontroluje dosah, singularity, kolízie a čas cyklu a vyexportuje do jazyka robota.

## Požiadavky

### R1 Toolbox: lineárne vedenia a skrutky
- R1.1 Profilové koľajnice s guľôčkovými vozíkmi, veľkosti 15, 20, 25, 30, 35, 45; vozík prírubový alebo
  úzky, štandardný alebo dlhý; koľajnica narezaná na dĺžku s roztečou dier a koncovou vzdialenosťou.
- R1.2 Guľôčkové skrutky 12 až 40 mm so stúpaním 4 až 20 mm, s obrobenými koncami a prírubovou maticou
  (DIN 69051); ložiskové jednotky pevná (BK) a voľná (BF).
- R1.3 Výpočet životnosti vedenia podľa ISO 14728-1 (L = (C/P)³ · 50 km pre guľôčky), statická bezpečnosť,
  rozdelenie zaťaženia na vozíky; pri skrutke životnosť podľa ISO 3408-5 (L = (Ca/Fm)³ · 10⁶ otáčok),
  kritické otáčky a vzper, moment na pohon.
- R1.4 Zostavenie lineárnej osi jedným príkazom: dve koľajnice, vozíky, skrutka s maticou, ložiskové
  jednotky, stôl; s výpočtom a väzbami pre simuláciu.
- R1.5 Guľaté vedenia, kladkové vedenia (V-slot), trapézové skrutky, pastorok s hrebeňom.

### R2 Motion prvky a os
- R2.1 Rotačná os (n, φ, ω, α, M, P, J) a lineárna os (s, v, a, F, P, m). Prvok má jednu alebo viac osí.
- R2.2 Prvky: motor (asynchrónny, servo, krokový, DC; charakteristika M(n)), spojky (pevná, pružná, zubová,
  lamelová, preklzová), prevodovky (čelná, planétová, šneková, kužeľová, remeň, reťaz), premena pohybu
  (guľôčková skrutka, pastorok s hrebeňom, lineárny remeň, vačka), záťaž, brzda, navíjačka a odvíjačka,
  valce (vodiaci, ťahový), kĺby robota.
- R2.3 Každý prvok má parametre z katalógu (napr. planétová prevodovka: i, η, T2N, T2B, T2NOT, n1N, n1max,
  J1, tuhosť, vôľa, F2R, F2A) a vypočítané hodnoty na každej osi.

### R3 Motion schéma
- R3.1 Jednopólová kinematická schéma so značkami podľa ISO 3952-1: hriadeľ hrubá čiara, motor kruh s M,
  spojky, ložiská, prevody, skrutka, navíjačka, brzda, kĺby. Pod značkou označenie (IEC 81346: -M, -G, -C,
  -W) a hlavná hodnota; pri hriadeľoch otáčky a moment.
- R3.2 Schéma sa generuje zo zostavy aj kreslí ručne; prvok v schéme je naviazaný na komponent v 3D.

### R4 Výpočty
- R4.1 Ustálený stav: otáčky dopredu od motora, záťaž späť k motoru, straty.
- R4.2 Dimenzovanie: pohybový profil (lichobežník, S-krivka), zotrvačnosť prepočítaná na motor (J/i²),
  špičkový a RMS moment, kontrola motora a prevodovky, pomer zotrvačností.
- R4.3 Simulácia v čase (pevný krok, voliteľne pružnosť a vôle); navíjačka s D(t), ťahom a taperom.
- R4.4 Grafy pri osiach, synchronizované s animáciou.

### R5 Snímače
- R5.1 Koncové, indukčné, kapacitné, optické, magnetické na valcoch, enkodéry, snímač priemeru a ťahu, v
  Toolboxe s detekčnou zónou, spínacou vzdialenosťou, hysteréziou a oneskorením.
- R5.2 V simulácii zopnú podľa geometrie; dorazy, referenčný bod, softvérové limity osi.

### R6 PLC a signály
- R6.1 Zbernica signálov: tabuľka (názov, typ, smer, adresy pre každý cieľ), generovaná z modelu;
  import a export (tabuľka TIA Portal, PLCopen XML, projekt ctrl32, plan32).
- R6.2 Virtuálny pohon pre každú os (riadiace a stavové slovo, žiadaná a skutočná poloha a rýchlosť podľa
  CiA 402 / PROFIdrive).
- R6.3 Vnútorný runtime ctrl32 (IEC 61131-3, PLCopen MC_ bloky), synchronizovaný čas.
- R6.4 Adaptéry: OPC UA, Modbus TCP, CODESYS, SIMATIC PLCSIM Advanced (synchronizovaný), skutočné S7 a
  hardvér ctrl32.
- R6.5 Tabuľka stavov, časový priebeh signálov, vynútenie, simulácia porúch.

### R7 3D animácia a video
- R7.1 Všetko, čo je naviazané na os, sa hýbe: hriadele, kolesá v zábere, satelity, vozíky, kotúč rastie,
  pás beží.
- R7.2 Časová os, krokovanie, zrýchlenie; kolízie počas pohybu s miestom a časom.
- R7.3 Export videa MP4 (rozlíšenie, fps, kamera pevná alebo po dráhe, hodnoty v obraze).

### R8 G-kód
- R8.1 Interpreter ISO 6983 / RS-274 (G0-G3, G17-G19, G20/G21, G90/G91, G54-G59, F, S, M3/M5, T, G4),
  dialekty LinuxCNC/Fanuc a Marlin; samostatná knižnica.
- R8.2 Plánovač trajektórie s obmedzením rýchlosti, zrýchlenia a ryvu na os a výhľadom dopredu.
- R8.3 Dráha nástroja v 3D, krokovanie po riadkoch, kolízie, prekročenie zdvihu, sily a momenty na osiach;
  neskôr úber materiálu.

### R9 Roboty
- R9.1 Robot v Toolboxe (DH parametre, import URDF + STEP článkov), limity kĺbov, hmotnosti.
- R9.2 Priama a inverzná kinematika (6-osé, SCARA, delta, kartézske), konfigurácie, singularity, dosah.
- R9.3 Jog po kĺboch a v súradniciach sveta, nástroja, obrobku; TCP nástroja, užívateľské súradnice.
- R9.4 Ciele, dráhy po hrane a ploche, MoveJ, MoveL, MoveC so zaoblením; čas cyklu, kolízie, momenty
  v kĺboch, chápadlo cez signály.
- R9.5 Postprocesory: KUKA KRL (.src/.dat), ABB RAPID (.mod), Fanuc TP (.ls). Referenčné roboty
  KUKA KR 6 R900, ABB IRB 1200, Fanuc LR Mate 200iD.

### R10 Ozubenia
- R10.1 Čelné (priame, šikmé), vnútorné, hrebeň, kužeľové, šnek a šnekové koleso, planétová sada.
- R10.2 Presná evolventa (ISO 53, ISO 21771), korekcia, vôľa; STEP a DXF na výrobu.
- R10.3 Výpočet dvojice (osová vzdialenosť, súčiniteľ záberu, podrezanie, ISO 6336 ohyb a dotyk,
  ISO 1328), pri planétovej sade montovateľnosť; výkres s tabuľkou ozubenia (ISO 1340).

### R11 Modely výrobcov v Toolboxe
- R11.1 Balík `.ctrl3dlib` (zip): model v plnom rozlíšení (XBF s farbami a názvami), JSON s väzbou na
  generovaný diel (typ, veľkosť, porty, vlastnosti), náhľad, voliteľne pôvodný STEP.
- R11.2 V inštalátore generované diely a najpoužívanejšie modely; ostatné z webového katalógu pri vložení,
  do cache, s verziou; bez siete generovaný diel. Pri modeloch, ktoré licencia nedovoľuje šíriť, len odkaz.

## Mimo rozsahu (zatiaľ)
Pevnostné výpočty MKP celých konštrukcií, hydraulická dynamika v čase, bezpečnostné PLC (safety).

## Kritériá prijatia
- Príklad navíjačky vypočíta hodnoty zhodné s ručným výpočtom (test).
- Portál z Toolboxu prejde G-kód, výsledkom je video a správa o zaťažení osí.
- PLC program v ctrl32 runtime zreferuje os na koncový snímač v simulácii.
- Robot KUKA, ABB a Fanuc prejde rovnakú dráhu; výstupné programy sú syntakticky platné.
- Každý krok má testy v oboch buildoch, úplné preklady a obrázky v PR.
