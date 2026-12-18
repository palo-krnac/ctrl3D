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
- [ ] Stavy snímačov počas animácie - s krokom 5

## 4. Dimenzovanie a simulácia v čase (R4.2-R4.4)
- [x] Pohybové profily, J/i², špičkový a RMS moment, kontroly
- [x] Integrátor, navíjačka D(t), ťah, taper
- [x] Grafy
- [ ] Pružnosť a vôle v simulácii; grafy synchronizované s animáciou - s krokom 5

## 5. Animácia a video (R7)
- [x] Časová os, väzba osí na komponenty, kolízie v pohybe
- [x] Export MP4 / AVI / PNG
- [ ] Rastúci kotúč navíjačky a bežiaci pás v obraze; stavy snímačov počas pohybu

## 6. PLC (R6)
- [ ] Zbernica signálov, tabuľka, import a export
- [ ] Virtuálny pohon CiA 402 / PROFIdrive
- [ ] Runtime ctrl32, OPC UA, Modbus TCP, PLCSIM Advanced

## 7. G-kód (R8)
- [ ] Interpreter, plánovač, dráha, krokovanie

## 8. Roboty (R9) - pred PLC
- [x] Knižnica robotov z ROS-Industrial (KUKA, ABB, FANUC; kinematika, limity, rýchlosti, meshe, pasívne kĺby)
- [x] Mesh komponenty (STL s farbami), zjednodušenie siete
- [x] Dopredná a inverzná kinematika, jog (osi, X Y Z A B C, nástroj), singularity
- [ ] Program robota: body, PTP / LIN / CIRC, rýchlosť, zaoblenie, uchopenie a pustenie dielu
- [ ] Obálka dosahu
- [ ] Export KRL, RAPID, TP
- [x] ROS: import URDF/xacro, export balíka ROS 2 (URDF, meshe, launch), živé prepojenie cez rosbridge
- [ ] Universal Robots (s ich podmienkami pre grafiku)

## 9. Popri tom
- [ ] Ozubenia (R10)
- [ ] `.ctrl3dlib` a webový katalóg (R11)
- [ ] Guľaté a kladkové vedenia, trapézové skrutky, hrebeň (R1.5)
