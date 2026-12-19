# Úlohy 001: Motion

Značky: `[ ]` čaká, `[x]` hotové. Každá skupina je jeden PR s testami, prekladmi a obrázkami.

## 1. Lineárne vedenia a skrutky (R1.1-R1.4)
- [x] Diely Toolboxu: koľajnica `linear_rail`, vozík `linear_carriage`, guľôčková skrutka `ball_screw`
      (konce, matica), ložisková jednotka `screw_support` (BK pevná, BF voľná)
- [x] Katalógové tabuľky veľkostí a únosností
- [x] Výpočty: životnosť vedenia (ISO 14728-1), statická bezpečnosť, rozdelenie zaťaženia na vozíky;
      životnosť skrutky (ISO 3408-5), kritické otáčky, vzper, moment na pohon
- [x] Zostavenie lineárnej osi (MCP `linear_axis`, dialóg), väzba pre simuláciu
- [x] Testy, preklady, náhľady v Toolboxe, obrázky

## 2. Motion prvky, ustálený stav, schéma (R2, R3, R4.1)
- [x] `Motion.h`: os, prvok, väzba; motor, spojka, prevodovky, skrutka, hrebeň, remeň, navíjačka, záťaž, brzda
- [x] Ustálený stav s vetvením
- [x] Motion schéma so značkami ISO 3952-1, označenie IEC 81346, z modelu uloženého v zostave
- [x] Diely Toolboxu pre motor IEC, servomotor, zubovú spojku, planétovú prevodovku (s vlastnosťou Motion)
- [x] Lineárna os aj v smere Y a Z
- [ ] Model zostavený automaticky z geometrie zostavy (súosové hriadele) - s krokom 5

## 3. Snímače (R5)
- [x] Diely a detekčné zóny, dorazy a referenčný bod na osi
- [x] Spínanie z geometrie zostavy (lúč z čela snímača, materiál cieľa), signály PLC
- [x] Stavy snímačov počas animácie

## 4. Dimenzovanie a simulácia v čase (R4.2-R4.4)
- [x] Pohybové profily, J/i², špičkový a RMS moment, kontroly
- [x] Integrátor, navíjačka D(t), ťah, taper
- [x] Grafy
- [ ] Pružnosť a vôle v simulácii; grafy synchronizované s animáciou - s krokom 5

## 5. Animácia a video (R7)
- [x] Časová os, väzba osí na komponenty, kolízie v pohybe
- [x] Export MP4 / AVI / PNG
- [x] Rastúci kotúč navíjačky a bežiaci pás v obraze; stavy snímačov počas pohybu

## 6. PLC (R6)
- [x] Zbernica signálov, tabuľka, import a export
- [x] Virtuálny pohon CiA 402 / PROFIdrive
- [x] Runtime Modbus TCP: virtuálne uvedenie do prevádzky so skutočným PLC (snímače z geometrie, virtuálne pohony hýbu osami)
- [x] Runtime OPC UA: server so šifrovaním (Basic256Sha256, Aes128/Aes256, Sign / SignAndEncrypt), certifikáty, prihlásenie
- [x] Runtime ctrl32: projekt ctrl32 ako PLC stroja (Modbus TCP, úvodný program CiA 402, webová obrazovka), overené s runtime ctrl32 pre Linux
- [ ] PLCSIM Advanced

## 7. G-kód (R8)
- [x] Interpreter (LinuxCNC/ISO, Fanuc, Marlin), plánovač (rýchlosť, zrýchlenie, ryv, rohy, výhľad dopredu), dráha nástroja, krokovanie po riadkoch, prekročenie zdvihu, sily osí
- [ ] Úber materiálu

## 8. Roboty (R9) - pred PLC
- [x] Knižnica robotov z ROS-Industrial (KUKA, ABB, FANUC; kinematika, limity, rýchlosti, meshe, pasívne kĺby)
- [x] Mesh komponenty (STL s farbami), zjednodušenie siete
- [x] Dopredná a inverzná kinematika, jog (osi, X Y Z A B C, nástroj), singularity
- [x] Program robota: body, PTP / LIN / CIRC, rýchlosť, zaoblenie, čakanie, výstupy, uchopenie a pustenie dielu
- [x] Obálka dosahu
- [x] Export KRL, RAPID, TP
- [x] Farby robotov podľa výrobcov (ABB biela s červeným logom, KUKA oranžová, FANUC žltá...)

### 8.1 Čo má RoboDK a čo z toho chceme (aby nič nechýbalo)
Inštrukcie programu:
- [x] MoveJ (PTP), MoveL (LIN), MoveC (CIRC), rýchlosť, zaoblenie, čakanie, nastavenie výstupu, pripojenie a odpojenie objektu (GRIP, RELEASE)
- [x] Nastavenie nástroja a referenčného rámca (base / work object) v programe, viac nástrojov a rámcov (každý pohyb svoj; KRL $TOOL/$BASE, RAPID tooldata/wobjdata, TP UTOOL, UR set_tcp)
- [x] Bezpečný odstup pri plánovaní dráhy bez kolízií
- [x] Správa, pauza, volanie podprogramu, čakanie na vstup, inline podprogramy (simulácia rozvinie volania; export zapíše aj volané programy)
- [x] Udalosti simulácie: skryť / zobraziť objekt (SHOW / HIDE; prvé SHOW = diel začína skrytý, privezenie dielu), čakanie na diel (WAITIN na snímač dopravníka), dopravník
- [x] Ďalšie udalosti: absolútna a relatívna poloha objektu (PLACE), robot domov (HOME), kópie dielu a podávač (prísun po s)
- [x] Prevod kruhových pohybov na lineárne, delenie veľkých programov

Ciele:
- [x] Ciele v kĺboch (osi)
- [x] Ciele na povrchu (klik na plochu: normála, v kúte os kúta), priblíženie a odsun
- [x] Karteziánske ciele v rámci (base / work object)
- [x] Konfigurácia ramena (flip / up / top, KUKA S a T, ABB cf, FANUC config) zvoliteľná pri cieli

Projekty výroby:
- [x] Sledovanie krivky (body na modeli, po hrane medzi bodmi na jednej hrane): zváranie, odihlovanie, lepenie, s uhlom vedenia, pracovným uhlom a odstupom
- [x] Krivka z CSV a z celej hrany jedným klikom
- [x] Sledovanie bodov (vŕtanie, nitovanie)
- [x] Obrábanie robotom z G-kódu (CAM) a 3D tlač robotom (APT zatiaľ nie)
- [x] Zváranie s rozkyvom (weave), lakovanie a striekanie (simulácia pištole)
- [x] Optimalizácia dráhy: otáčanie nástroja okolo jeho osi, aby sa obišli singularity a limity
- [ ] ... aj kolízie

Simulácia a kontrola:
- [x] Kolízie počas pohybu, singularity, limity a rýchlosti osí
- [x] Plánovač dráhy bez kolízií (RRT-Connect + skracovanie) medzi dvoma bodmi; s externými osami
- [x] Mapa kolízií (ktoré dvojice kontrolovať), správa o čase cyklu po krokoch
- [x] Dopravníky (smer, rýchlosť, doraz, rad dielov s rozostupom, výstup spúšťa, koncový snímač)
- [x] Simulované kamery (2D / 3D): obraz cez objektív, hĺbka (16-bit PNG), mračno bodov (PLY), nájdené diely a ich poloha, kamera na prírube, video cez kameru
- [x] Diel položený na dopravník ide ďalej (aj na pás, ktorý začína prázdny)
- [x] Jednoduchá gravitácia (pustený diel padne na to, čo je pod ním)
- [x] Export videa; [ ] 3D HTML simulácia na zdieľanie

Externé osi a mechanizmy:
- [x] Lineárna dráha (7. os) a otočný stôl / polohovadlo synchronizované s robotom (až +6 osí; LIN a CIRC voči obrobku, E1..E6 v KRL, RAPID, TP)
- [x] Vlastné mechanizmy (chápadlá s pohybom prstov, lineárne osi) ako nástroje
- [x] Kalibrácia nástroja (TCP zo 4 bodov) a rámca (3 body); kalibrácia robota neskôr
- [x] Pracovný systém programu (KUKA $BASE, ABB wobjdata)

Reálny robot a rozhrania:
- [x] ROS (rosbridge): sledovanie aj posielanie trajektórie
- [x] Ovládače pre priame pripojenie k riadiacim systémom (KUKA RSI, ABB EGM, FANUC Stream Motion, URScript cez socket; EKI a RWS zatiaľ nie; vyskúšané proti simulovaným riadeniam)
- [x] API pre AI agentov (MCP); [ ] Python API

Postprocesory (okrem KRL, RAPID, TP):
- [x] Universal Robots (URScript), Yaskawa (INFORM), Stäubli (VAL3), Kawasaki (AS)
- [x] Denso (PacScript), Epson (SPEL+), Comau (PDL2), Nachi (FD), Mitsubishi (MELFA BASIC), Doosan (DRL), G-kód polohy nástroja (oblúky ako 5 mm úseky)
- [x] ROS: import URDF/xacro, export balíka ROS 2 (URDF, meshe, launch), živé prepojenie cez rosbridge
- [x] Universal Robots (9, s ich podmienkami pre grafiku a copyrightom), Yaskawa (12), Stäubli (12), Kawasaki (7, kinematika; tvary kreslí ctrl3D, CAD dáta Kawasaki sa nesmú šíriť)
- [x] Delta roboty (paralelná kinematika: ABB IRB 360 FlexPicker, FANUC M-1iA / M-3iA, KUKA KR DELTA, Yaskawa MPP3): analytická priama a inverzná kinematika, ramená a tyče kreslené podľa polohy platformy, pick-and-place z dopravníka

## 9. Popri tom
- [x] Ozubenia (R10): čelné, šikmé, vnútorné, hrebeň, planétová sada; evolventa a päta od nástroja, posunutie, vôľa; výpočet dvojice a ISO 6336; DXF; tabuľka ISO 1340
- [ ] Ozubenia (R10): kužeľové, šnek a šnekové koleso; výkres s tabuľkou ozubenia jedným príkazom
- [ ] `.ctrl3dlib` a webový katalóg (R11)
- [ ] Guľaté a kladkové vedenia, trapézové skrutky, hrebeň (R1.5)
