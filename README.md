# ctrl3D

Bezplatný strojársky 3D CAD pre Windows, Linux a macOS. Ovláda sa tak, ako sú strojári zvyknutí, ikony sú čiernobiele (Tabler) a dôraz je na veľmi kvalitný render.

Stav: **začiatok M1**. Dá sa kresliť skica (čiara, obdĺžnik, kružnica, oblúk, zaoblenie rohu) na základnej rovine alebo na rovinnej ploche telesa, vysunúť ju, odobrať materiál, zaobliť a skosiť hrany, vrátiť kroky späť a exportovať STEP. Skica má kóty (dĺžka, priemer, vzdialenosť), väzby (vodorovne, zvisle, rovnobežne, kolmo, rovnaké, sústredne, dotyčnica) a riešič; geometria sa dá ťahať myšou. Import STEP zachováva farby dielov. Diel sa ukladá do súboru `.ctrl3d`.

Licencia: **GNU LGPL 2.1 alebo novšia** (súbor `LICENSE`). Autor: Palo Krnáč.

## Štruktúra

| Priečinok | Čo obsahuje | Závisí od |
| --- | --- | --- |
| `core/` | Dokument a strom prvkov. Čisté C++20, bez Qt a bez OCCT. | nič |
| `geom/` | Rozhranie geometrie (`Kernel.h`). Jediné miesto, kde sa volá Open CASCADE. | `core` |
| `app/` | Desktopová aplikácia v Qt 6: pás príkazov, strom, 3D okno, témy, ikony. | `core`, `geom`, Qt 6 |
| `io/` | Čítanie a zápis súborov `.ctrl3d` (strom prvkov, skice a kóty ako JSON). | `core` |
| `view/` | Softvérový renderer a výber plôch a hrán pre 3D okno. Bez Qt. | `geom` |
| `mcp/` | Server Model Context Protocol nad dokumentom. Bez Qt. | `core`, `geom` |
| `cli/` | `ctrl3d-cli`, nástroj bez okna, v ktorom beží MCP server. | `mcp` |
| `tests/` | Jednotkové testy (Catch2). | `core`, `geom`, `mcp` |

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

1. **Qt 6.10** (moduly Widgets a Svg), nainštalované cez Qt Online Installer alebo `aqtinstall`.
2. **vcpkg** a premennú prostredia `VCPKG_ROOT`, ktorá naň ukazuje. Open CASCADE a Catch2 si vcpkg zostaví sám podľa `vcpkg.json`.
3. Windows: Visual Studio 2022 s C++. Linux: GCC 13+ alebo Clang 16+. macOS: Xcode 15+.

```
cmake --preset full -DCMAKE_PREFIX_PATH=<cesta k Qt, napr. C:/Qt/6.10.0/msvc2022_64>
cmake --build --preset full
```

Prvé zostavenie trvá dlho, lebo vcpkg kompiluje Open CASCADE.

## Ovládanie 3D okna

| Akcia | Ovládanie |
| --- | --- |
| Otáčanie | stredné tlačidlo myši |
| Posun | pravé tlačidlo myši alebo Ctrl + stredné tlačidlo |
| Zoom | koliesko alebo Shift + stredné tlačidlo |
| Zobraziť všetko | F alebo dvojklik stredným tlačidlom |
| Štandardné pohľady | Ctrl+1 až Ctrl+7 |

Pohľady (spredu, zozadu, zľava…) sú tlačidlá priamo v pravom hornom rohu 3D okna.

## Prvý diel

1. Klikni na **Skica**. Pohľad sa natočí kolmo na rovinu.
2. Nakresli **Obdĺžnik** dvoma klikmi. Kurzor sa prichytáva na existujúce body, rozmer vidíš pri kurzore.
3. Zvoľ **Inteligentnú kótu**, klikni na čiaru, umiestni text a zadaj dĺžku. Pri kružnici sa hneď ukáže priemer, pri oblúku polomer. Keď namiesto umiestnenia textu klikneš na druhú vec, kóta ide medzi nimi:
   - dva body: vodorovná alebo zvislá vzdialenosť, keď text položíš nad, pod alebo vedľa nich, a priama (šikmá) vzdialenosť, keď ho položíš medzi ne;
   - dve rovnobežné čiary, alebo čiara a bod: vzdialenosť kolmo na čiaru;
   - dve rôznobežné čiary: uhol; ktorý zo štyroch, určí miesto, kam položíš text;
   - kružnica alebo oblúk s niečím ďalším: meria sa od stredu;
   - šikmá čiara sama: text vedľa nej dá jej dĺžku, text nad ňou alebo pod ňou vodorovný rozmer, text naboku zvislý rozmer.

   Text kóty sa dá nástrojom **Výber** chytiť a presunúť; dvojklik naň zmení hodnotu.

   **Riadená kóta**: keď okótuješ niečo, čo už určujú iné kóty a väzby (napríklad aj hornú stranu obdĺžnika, ktorý má okótovanú spodnú), kóta sa pridá ako riadená. Je v zátvorke, rozmer len ukazuje a mení sa s geometriou, takže nič neblokuje. V paneli **Parametre** sa dá kóta prepnúť medzi riadenou a riadiacou; riadiacou sa stane len tam, kde je ešte niečo voľné.

   **Určenosť skice**: čiary, kružnice a oblúky, ktoré kóty a väzby držia na mieste, sú nakreslené tmavo; čo sa ešte môže hýbať, je modré. Stavový riadok ukazuje „Skica je plne určená“ alebo počet zostávajúcich voľností. Bod na počiatku sa nehýbe, takže tvar začatý v počiatku stačí okótovať; tvar inde treba okótovať aj od počiatku alebo od modelu.

   Prvá kóta v novom diele prispôsobí celú skicu zadanému rozmeru a zobrazí ju na celé okno, takže nezáleží na tom, v akej veľkosti si tvar nakreslil. Vypína sa v nastaveniach (Skica).
4. Ukonči skicu. Ostane vybraná, takže stačí kliknúť na **Vysunutie** a zadať výšku.
5. Klikni na plochu telesa, potom **Skica**, nakresli **Kružnicu**, ukonči skicu a daj **Odobratie**. Vznikne diera. Skicu môžeš vybrať aj kliknutím v modeli alebo v strome, s klávesom Shift aj viac naraz.
   **Rotácia** otočí profil skice okolo osi: zvislej alebo vodorovnej osi skice, alebo okolo niektorej čiary skice. Zadáš uhol (360° je celé rotačné teleso), prípadne smer, symetriu na obe strany a či sa má materiál odobrať (drážka). Profil musí ležať na jednej strane osi.
   **Lineárne pole**, **Kruhové pole** a **Zrkadlenie** opakujú prvky vybrané v strome (vysunutie, odobratie, rotáciu alebo iné pole; Shift pridáva ďalšie). Lineárne pole ide v smere osi X, Y alebo Z, prípadne kolmo na vybranú plochu, a môže mať druhý smer (mriežka). Kruhové pole sa točí okolo osi X, Y alebo Z cez počiatok, alebo okolo osi vybranej valcovej plochy; pri 360° sú kusy rozmiestnené rovnomerne dookola. Zrkadlí sa cez základnú rovinu alebo cez vybranú rovnú plochu; keď v strome nie je vybraný žiadny prvok, zrkadlí sa celé teleso a obe polovice sa spoja. Počet a rozstup sa dajú meniť v paneli Parametre.
   **Ťahanie po dráhe** vedie profil jednej skice po dráhe nakreslenej v druhej skici (jedna reťaz čiar a oblúkov, najlepšie so začiatkom v rovine profilu). **Spojenie profilov** spojí uzavreté profily dvoch alebo viacerých skíc na rôznych rovinách do jedného telesa, hladko alebo rovnými plochami. Oboje vie materiál pridať aj odobrať; skice sa vyberajú v strome so Shiftom.
   **Diera** vyvŕta dieru v strede každej kružnice vybranej skice (na veľkosti kružnice nezáleží): obyčajnú, s valcovým zahĺbením alebo s kužeľovým zahĺbením, do hĺbky alebo cez všetko. Predvoľby M3 až M20 vyplnia priemery pre skrutku. Diery sa dajú opakovať poľom a zrkadliť.
   **Úkos** skloní bočné plochy pre odformovanie: klikni na rovnú plochu, na ktorej stoja (napríklad dno), a zadaj uhol. Kladný uhol teleso smerom od tejto plochy zužuje, záporný rozširuje.
   **Rebro** je tenká stena od čiary skice po teleso. Nakresli otvorenú čiaru (alebo reťaz čiar), ktorá bude voľnou hranou rebra, napríklad šikmo od steny uholníka k jeho základni, a zadaj hrúbku. Rebro vyplní priestor medzi čiarou a telesom v rovine skice, polovicou hrúbky na každú stranu roviny. Rovina skice preto musí ležať vnútri hĺbky telesa (napríklad na referenčnej rovine v strede), nie na jeho čele. Stranu, na ktorú sa vypĺňa, si program nájde sám; dá sa prepnúť v paneli Parametre.
   **Škrupina** vydutí teleso: klikni na plochu, ktorá sa má otvoriť, a zadaj hrúbku steny.
6. Klikni na hranu (Shift pridáva ďalšie) a daj **Zaoblenie** alebo **Skosenie**.
7. Väzby: nástrojom **Výber** klikni na čiaru, so Shiftom na druhú a na karte Skica zvoľ **Rovnobežne**, **Kolmo**, **Rovnaké**, **Sústredne** alebo **Dotyčnica**. Body, čiary a kružnice sa dajú ťahať myšou, kóty a väzby pri tom držia.
   **Orezať** odstráni časť čiary, oblúka alebo kružnice, na ktorú klikneš, po najbližšie priesečníky s ostatnou geometriou. Čiara preťatá v strede sa rozdelí na dve, kružnica sa zmení na oblúk, a čo nič nepretína, zmizne celé. Kóty a väzby, ktoré po orezaní nedávajú zmysel (dĺžka skrátenej čiary, bod, ktorý sa posunul), sa zahodia.
   **Na čiaru** pritiahne bližší koniec prvej vybranej čiary na druhú čiaru (alebo jej predĺženie) a drží ho tam. Rovnakú väzbu dostane aj koniec, ktorý vznikol orezaním o čiaru, takže pri pohybe tej čiary ide s ňou.
   Ďalšie nástroje skice: **Drážka** (dva stredy a šírka), **Odsadenie** (kópia uzavretého obrysu v zadanej vzdialenosti von alebo dnu), **Zrkadliť skicu** (všetko okolo vybranej čiary) a **Konštrukčná čiara** (vybraná čiara sa kreslí bodkočiarkovane, nie je súčasťou profilu a hodí sa ako os zrkadlenia alebo rotácie).
8. Skica na ploche modelu: rohy modelu a stredy dier v rovine skice sú zobrazené ako malé štvorčeky. Dá sa na ne prichytiť a **Inteligentnou kótou** okótovať vzdialenosť od nich (klik na štvorček, klik na bod skice).
   Kótovať sa dá aj od **rovných hrán modelu**: s Inteligentnou kótou prejdi na hranu (zvýrazní sa čiarkovane), klikni na ňu a potom na bod, kružnicu alebo čiaru skice. Bod a kružnica dostanú vzdialenosť kolmo na hranu, rovnobežná čiara tiež, rôznobežná čiara uhol. Hrana sa berie tak, ako sa premieta do roviny skice, takže funguje aj hrana pod skicou alebo nad ňou. Kóta si pamätá, od ktorej hrany alebo rohu modelu vznikla, a ide s ňou (pozri nižšie).
   Pri skici na telese ukáže „Zobraziť všetko“ teleso aj skicu.
   **Skica sleduje model.** Skica nakreslená na ploche telesa si plochu pamätá: keď sa teleso zmení (iná hĺbka vysunutia, iný rozmer v skoršej skici), skica sa posunie s plochou a kóty od rohov a hrán modelu platia od ich nového miesta. Vrecko 5 mm v čele dosky tak ostane v čele aj po zmene hrúbky a diera 30 mm od okraja ostane 30 mm od okraja aj po zmene šírky. Sleduje sa posun plochy; keď sa plocha nakloní alebo zmizne, skica ostane, kde bola. Plochy a hrany sa pamätajú poradovým číslom na telese pred skicou, takže po zmene, ktorá pridá alebo uberie plochy pred skicou (napríklad zaoblenie vložené skôr), sa skica môže chytiť inej plochy; vtedy ju treba upraviť.
   Pri úprave staršej skice sa prichytáva a kótuje k telesu, na ktorom skica vznikla, nie k hotovému dielu.
   **Pomocné čiary pri kreslení**: keď je kurzor v jednej úrovni s niektorým bodom skice alebo rohom modelu (zvislo nad ním, pod ním alebo vodorovne vedľa neho), prichytí sa do tej úrovne a k bodu sa nakreslí slabá čiarkovaná čiara.
   Skica ide na ktorúkoľvek rovnú plochu, aj šikmú: pohľad sa natočí kolmo na ňu, os X skice beží vodorovne a os Y stúpa po ploche. **Referenčná rovina** vytvorí rovinu rovnobežnú s vybranou plochou alebo s rovinou vybranou v strome, v zadanej vzdialenosti; v okne je nakreslená čiarkovane. Vyber ju v strome a daj **Skica**. Skica si polohu roviny skopíruje, takže neskorší posun roviny ju už nepresunie.
   Dvojklik na Vysunutie, Odobratie, Rotáciu, pole alebo Zrkadlenie v strome otvorí to isté okno ako pri vytvorení, takže sa dá zmeniť aj os rotácie, smer poľa či rovina zrkadlenia.
   Keď v strome vyberieš Zaoblenie alebo Skosenie, plochy, ktoré vytvorilo, sa na modeli zvýraznia rovnako ako pri vysunutí a odobratí.
9. Rozmery vybraného prvku, čiary, kružnice alebo kóty meníš v paneli **Parametre** pod stromom.

**Zelená fajka** v pravom hornom rohu 3D okna (alebo Enter) potvrdí rozrobenú prácu (keď je v skici zapnutý nástroj na kreslenie alebo kóta, Enter najprv len odloží nástroj): ukončí skicu alebo meranie, zruší výber v strome aj v modeli a ukáže čistý model. Výber zruší aj klik do prázdneho miesta v 3D okne.

**Pravé tlačidlo v strome** ponúkne pre vybraný prvok úpravu, premenovanie, duplikovanie, potlačenie a zmazanie. Duplikovať sa dá skica, referenčná rovina a prvok vytvorený zo skice (vysunutie, odobratie, rotácia, diera, ťahanie, spojenie profilov); prvok dostane aj kópiu svojich skíc, takže kópiu môžeš meniť nezávisle. V zostave ponúkne otvorenie, skrytie, uvoľnenie, duplikovanie a zmazanie komponentu.

**Základné roviny** zmiznú z obrazu, len čo má diel skicu alebo teleso. Znova sa ukážu, kým je niektorá z nich vybraná v strome. Vypína sa v nastaveniach (Zobrazenie).

**Meranie na modeli**: **Inteligentná kóta** mimo skice (karta Skica alebo Vyhodnotenie, kláves D) meria priamo diel alebo zostavu. Klik na hranu ukáže jej dĺžku, pri kruhovej hrane priemer alebo polomer; klik na plochu jej obsah. Druhý klik na roh, hranu alebo plochu ukáže vzdialenosť medzi nimi (aj rozdiely v X, Y a Z v stavovom riadku), pri rôznobežných plochách alebo hranách uhol. Pri kruhovej hrane ukáže stavový riadok aj obvod alebo dĺžku oblúka. Kruhová hrana sa meria od stredu, takže rozstup dier vyjde od osi po os; rovnobežné hrany a plochy dávajú kolmú vzdialenosť. Namerané kóty ostávajú v obraze; Esc ich postupne zruší a ukončí meranie.

**Export STL** (Súbor > Exportovať STL pre 3D tlač) zapíše diel alebo zostavu ako binárny súbor STL v milimetroch. Teleso sa pre tlač delí na trojuholníky jemnejšie než pre obrazovku.

**Merať** (karta Vyhodnotenie) ukáže dĺžku vybraných hrán, plochu vybranej plochy a najmenšiu vzdialenosť dvoch hrán alebo hrany a plochy. Bez výberu ukáže objem, povrch, ťažisko a hmotnosť telesa.

## Plechy

Karta **Plechy** robí diely z plechu, ktoré sa dajú rozvinúť a vyrezať.

**Najrýchlejšia cesta, keď už máš platňu:** platňa môže byť vymodelovaná aj obyčajným **Vysunutím**. Pri prvom príkaze z karty Plechy sa program opýta, či z nej má spraviť plech, a odpoveď Áno ju zmení na Základnú prírubu rovnakej hrúbky. Platí to aj pre platňu zloženú z viacerých prvkov (druhé Vysunutie, výrezy do obrysu, zaoblené rohy) a pre platňu importovanú zo STEP: vtedy program zoberie obrys a hrúbku z telesa, ako práve vyzerá, pôvodné prvky vypne (ostanú v strome) a nahradí ich skicou obrysu a Základnou prírubou. Steny potom môžu stáť na každej hrane, aj na tej, ktorú vytvoril výrez. Potom:

- **Stena na hrane:** klikni na **Príruba na hrane**. Nad modelom sa napíše, kam kliknúť; klikni na hranu platne, zadaj výšku a potvrď. (Ide to aj v opačnom poradí: najprv hrana, potom príkaz.)
- **Ohyb uprostred platne:** klikni na **Ohyb podľa čiary**, potom na plochu platne. Otvorí sa skica; nakresli jednu rovnú čiaru cez platňu a potvrď zelenou fajkou. Dialóg ohybu sa otvorí sám.
- **Prelis:** klikni na **Prelis** a potom na plochu plechu v mieste, kde má byť. Vyber hotový nástroj (okrúhly prelis, žalúzia, pozdĺžny prelis, mostík), zadaj rozmery a potvrď; nástroj sa položí tam, kde si klikol. Alebo zvoľ vlastný obrys, nakresli ho a potvrď zelenou fajkou.
- **Nový plech od nuly:** v prázdnom diele klikni na **Základná príruba**. Otvorí sa skica; nakresli obrys platne a potvrď zelenou fajkou.

1. Nakresli skicu plechu **pri pohľade z hrany**: otvorenú reťaz čiar, napríklad tvar L, U alebo Z. Ostré rohy ohne program zadaným polomerom. Oblúk v reťazi je plech zvalcovaný na ten polomer: takto sa kreslí žľab, polrúra alebo rúra so škárou (uzavretý kruh nejde, plech musí mať začiatok a koniec).
2. Klikni na **Základná príruba** a zadaj hrúbku plechu, vnútorný polomer ohybu, hĺbku (šírku plechu naprieč ohybmi) a K-faktor. Ak poznáš z dielne skrátenie na ohyb, tlačidlo **Zo skrátenia na ohyb** z neho K-faktor dopočíta. Nakreslená čiara je jedna strana plechu; hrúbka ide naľavo od nej v smere kreslenia, voľba **Materiál na druhej strane** ju prehodí.
3. **Rozvin** ukáže plech rozvinutý do roviny. Ďalším kliknutím sa plech znova ohne (prvok Rozvin v strome sa potlačí). Rozvinutá dĺžka a počet ohybov sú v paneli Parametre pri základnej prírube.
4. **Export DXF** (aj Súbor > Export DXF) uloží rozvin v milimetroch: obrys vo vrstve `CUT`, čiary ohybov vo vrstve `BEND`.

Skica s **uzavretým obrysom** dá rovnú platňu s hrúbkou plechu; otvory nakreslené v obryse sa dostanú aj do DXF.

**Príruba na hrane** pridá na platňu stenu so skutočným ohybom: klikni na rovnú vonkajšiu hranu platne (so Shiftom aj na viac hrán), potom na **Príruba na hrane** a zadaj výšku steny, uhol (predvolene 90°) a vnútorný polomer ohybu. Výška sa meria zvonka, od vzdialenejšej plochy platne po koniec steny. Stena vyrastie z tej strany platne, na ktorej je kliknutá hrana; voľba **Na druhú stranu platne** ju otočí. Hodnoty sa dajú zmeniť v paneli Parametre. Rozvin aj DXF obsahujú steny rozložené do roviny a čiary ohybov. Druhá Základná príruba pri platni ohyb nespraví (vznikne ostrý roh), na stenu z platne je určená táto funkcia.

**Stena na stene a užšia stena.** Príruba na hrane sa dá postaviť aj na dlhú hranu voľného konca inej steny: tak vznikne tvar Z, vrátený okraj alebo lem. Kliknutá hrana určí, na ktorú stranu stena pôjde (vonkajšia hrana von, vnútorná naspäť nad plech). **Medzera na jednom konci** a **Medzera na druhom konci** spravia stenu užšiu než jej hrana, napríklad jazýček v strede strany. Rozvin a DXF s tým počítajú.

**Viac stien na jednej hrane a otvory v stenách.** Na jednej hrane môže stáť viac užších stien vedľa seba (napríklad dva jazýčky), ak sa neprekrývajú. Odobratie a Diera urobené kolmo cez rovnú časť steny sa prenesú do rozvinu aj do DXF na správne miesto; otvor, ktorý zasahuje do ohybu, program do rozvinu nedá a povie to.

**Stena na konci plechu kresleného z hrany.** Aj plech zo skice L, U alebo Z dostane ďalšiu stenu Prírubou na hrane: klikni na rovnú hranu na jednom z dvoch koncov plechu (tam, kde sa reťaz čiar skice začína alebo končí). Steny, medzery aj rozvin fungujú rovnako ako pri platni. **Stena na boku plechu kresleného z hrany:** rovnako sa dá kliknúť na bočnú hranu ktorejkoľvek rovnej časti takého plechu – na hranu, kde plech začína (kde bol nakreslený), alebo na hranu na druhom konci jeho hĺbky. Tak dostane profil U čelo ohnuté z dna alebo jazýček na ramene; ide aj lem, medzery na koncoch a stena nadol. Stena je taká dlhá ako rovná časť, na ktorej stojí (ohyby profilu vedľa nej sa neohýbajú), a v rozvine je pás na dlhej strane obdĺžnika. **Stena na boku zvalcovanej časti:** aj na oblú bočnú hranu zvalcovanej časti profilu (oblúka nakresleného v skici) sa dá kliknúť – stena sa otočí okolo osi valcovania, napríklad príruba okolo konca zvalcovaného plášťa; kliknutá vonkajšia hrana dá stenu smerom von, vnútorná dovnútra. V rozvine je pás na boku zvalcovanej časti (plech sa v takej stene naťahuje alebo zhŕňa, rozvin je približný). Ide s medzerami na koncoch, oboma smermi aj ako lem; bez úkosov, odľahčení a výstuh, a ďalšia stena na nej stáť nemôže. Výrez nakreslený na rozvine na takej stene sa do ohnutého dielu nedostane – program to oznámi. Steny na bokoch profilu sa dajú **zrkadliť a opakovať v poli**: kópia sa postaví na ten bok, na ktorý padne (aj na druhú stranu profilu alebo na druhé rameno); keď nepadne na žiadny, program to povie.

**Lem** prehne okraj plechu o 180° naspäť na seba: klikni na rovnú hranu, potom na **Lem** a zadaj dĺžku prehnutia a medzeru medzi vrstvami (najmenej 0,1 mm). Lem spevní okraj a skryje ostrú hranu; v rozvine je ako pás s čiarou ohybu. V okne si vyberieš **druh**: **otvorený lem** (prehnutý naplocho, s medzerou), **kvapkový lem** (oblé prehnutie s vnútorným polomerom a uhlom nad 180°, ktorého rovný koniec sa vracia k plechu) alebo **zvinutý okraj** (okraj sa iba stočí do oblúka, napríklad o 270°; najviac 330°). Pri kvapkovom leme stačí nechať zapnuté **Dĺžka sama: koniec sa vráti k plechu** – program dá rovnému koncu takú dĺžku, aby skončil desatinu milimetra nad plechom; s vlastnou dĺžkou program ohlási, keby koniec do plechu narazil. Všetky tri druhy idú aj na oblej hrane: zvinutý okraj dookola kruhovej platne, kvapkový lem po oblúku, stočený golier okolo otvoru. Platňa musí byť na to dosť veľká – okraj stočený späť nad platňu nesmie dôjsť až do jej stredu. **Lem na leme (dvojitý lem):** klikni na hranu na konci lemu a pridaj druhý lem. Keď sa prehne dovnútra, leží medzi prvým lemom a plechom a program prvému lemu sám roztvorí medzeru natoľko, aby sa doň zmestil; prehnutý von leží navrchu. Vnútorný lem musí byť kratší než ten, na ktorom stojí. Voľba **Vonkajšok v rovine hrany** posunie prehnutie do plechu, takže diel nie je širší, než bol plech; bez nej sa prehnutie začína na hrane a diel je oň širší.

**Ohyb podľa čiary** ohne platňu pozdĺž čiary: klikni na plochu platne, **Skica**, nakresli jednu rovnú čiaru naprieč celou platňou a klikni na **Ohyb podľa čiary**. Čiara môže ísť aj cez otvor, zárez alebo oblú stranu platne (ohyb ich obíde a jeho čiara je v rozvine rozdelená na kusy), cez dve ramená platne naraz, a dá sa ňou ohnúť aj kruhová platňa. Čiara nemusí ísť kolmo na strany platne: ohne sa aj lichobežníková platňa alebo obdĺžnik šikmou čiarou (šikmý ohyb potrebuje polomer väčší ako nula). Zadáš uhol a vnútorný polomer. Pohne sa menšia strana platne a ohne sa k ploche, na ktorej je čiara; voľby **Ohnúť druhú stranu čiary** a **Ohnúť opačným smerom** to otočia. V rozvine má platňa svoj pôvodný obrys a čiara je čiarou ohybu. Steny, lemy a otvory pridané po ohybe idú tam, kam sa platňa ohla, a v rozvine sú na správnom mieste; dá sa ohýbať aj viackrát za sebou.

**Presadenie** urobí na platni schod: dva ohyby za sebou, tam a naspäť, takže vzdialená strana ostane rovnobežná s platňou a skončí vyššie alebo nižšie. Postup je ako pri Ohybe podľa čiary (plocha platne, **Skica**, jedna rovná čiara naprieč platňou), potom **Presadenie** a zadáš presadenie, uhol a polomer. Presadenie sa meria medzi rovnakými plochami pred schodom a za ním; najmenšie možné je (2 × polomer + hrúbka) × (1 − cos uhla) a program ho povie, keď zadáš menej. V rozvine sú dve čiary ohybu, jedna nahor a jedna nadol. Uhol môže byť aj väčší než 90° (schod so zárezom dozadu).

**Rozvin importovaného dielu.** Diel bez základnej príruby (napríklad STEP od dodávateľa) sa dá rozvinúť tiež, ak je to jeden plech rovnakej hrúbky ohnutý po rovných čiarach s polomerom. Otvor alebo importuj ho a klikni **Rozvin**: program nájde najväčšiu rovnú plochu, prejde cez ohyby a poukladá ostatné plochy vedľa nej. Hrúbku, polomery a uhly ohybov zistí z tvaru; **K-faktor** nastavíš v paneli Parametre pri Rozvine. Export do DXF a údaje o ohyboch fungujú rovnako. Zvládne aj ostré ohyby bez polomeru (telo nakreslené ako plný profil s ostrými rohmi), zvinutý plech bez rovnej plochy (časť rúry, oblúkový kryt) a zvinutý kužeľ (lievik, prechod), ktorý sa rozvinie na výsek medzikružia. Zvinutý diel musí byť otvorený, teda mať rovnú hranu, od ktorej sa rozvíja; celá uzavretá rúra alebo kužeľ sa nerozvinie.

**Vzory, zaoblenia a iné prvky na plechu.** Lineárne a kruhové pole otvorov, zrkadlenie, zaoblené alebo zrazené rohy platne a ďalšie prvky pridané na plech sa do rozvinu a DXF dostanú všetky: program vtedy rozvíja hotové telo, nie len to, čo si o plechu eviduje. Platí aj pre rovnú platňu bez ohybov (predný panel s poľom otvorov).

**Steny vo vnútornom rohu.** Dve steny na hranách vnútorného rohu platne (L alebo U výrez) potrebujú ten istý kus plechu. Stena pridaná k stene, ktorá tam už stojí, dostane spolu s ňou medzeru pri rohu a úkos 45°, takže sa v rozvine neprekrývajú. Hodnoty sú v paneli Parametre oboch stien a dajú sa zmeniť. Kým medzeru nezmeníš ručne, drží sa plechu: po zmene hrúbky, polomeru alebo výšky steny sa prepočíta, takže diel vyjde rovnako, ako keby bol s novými hodnotami postavený odznova.

**Lemy dookola.** Dva lemy zahnuté na tú istú stranu by v rohu platne ležali na sebe. Lem pridaný vedľa lemu dostane spolu s ním úkos 45°, takže sa v rohu stretnú po uhlopriečke. Platí to aj pre lemy s vonkajškom v rovine hrany (každý navyše ustúpi o to, o čo je susedný posunutý do plechu). Zvinuté okraje a kvapkové lemy sa v rohu neskosia, ale každý skončí pred susedným. **Lemy dovnútra na stenách krabice:** keď majú steny na susedných stranách platne navrchu lem alebo zvinutý okraj otočený dovnútra, prehnutia by v rohu vošli do seba alebo do susednej steny; prehnutie preto pri rohu samo dostane medzeru – pri každej polohe stien (ohyb vonku, materiál dnu, materiál von) a v akomkoľvek poradí, v ktorom steny a lemy pridáš. Medzeru, ktorú si na tom konci zadáš sám, program nemení.

**Jazýček z okna.** Stena sa dá postaviť aj na rovnú hranu otvoru v platni: klikni na hranu okna a na **Príruba na hrane**. Jazýček stojí v okne a okno je v rozvine o jeho rozvinutú šírku menšie. (Okno z Odobratia sa na to hodí po premene telesa na plech, pozri vyššie.)

**Stena na oblej hrane.** Príruba na hrane sa dá postaviť aj na oblú stranu platne (oblúk obrysu, vypuklý aj vydutý) a dookola kruhovej platne: klikni na oblú hranu a na **Príruba na hrane**. Vznikne lem po oblúku, pri kruhovej platni miska; uhol môže byť aj iný ako 90°. V rozvine je obrys o rozvinutú šírku steny širší a čiara ohybu ide po oblúku (v DXF z krátkych úsekov). Taký lem sa v skutočnosti lisuje alebo tlačí a plech sa v ňom naťahuje alebo zhŕňa, takže rozvin je približný, rovnako ako v iných programoch. Rovnako sa dá kliknúť na okraj kruhového otvoru platne, či už je nakreslený v jej obryse, alebo ho spravilo Odobratie alebo Diera: vznikne vytiahnutý golier, a otvor je v rozvine o jeho rozvinutú šírku menší. Stena berie celú oblú hranu: bez medzier, úkosov, odľahčení a výstuh, a ďalšia stena na nej stáť nemôže. Výrez nakreslený na rozvine sa spraví aj na okraji stočenom o viac než 180° – v jeho oblúku aj na rovnom konci, ktorý sa vracia dolu.

**Pole a zrkadlenie stien.** Prírubu na hrane (aj lem) vyber v strome a klikni na **Lineárne pole**, **Kruhové pole** alebo **Zrkadlenie**. Každá kópia je skutočná stena na tej hrane platne, kam dopadne: má ohyb, je v rozvine aj v DXF. Takto sa spraví rad jazýčkov pozdĺž jednej hrany (úzka stena s medzerami a lineárne pole v smere hrany), steny dookola štvorcovej platne (kruhové pole okolo osi kolmej na plech) alebo rovnaká stena na protiľahlej strane (zrkadlenie). Stena s vráteným okrajom sa opakuje spolu s ním: vyber obe. Kópia, ktorá nedopadne na rovnú vonkajšiu hranu platne, sa nespraví a program to povie; ostatné kópie ostanú. Rovnako sa opakuje **Ohyb podľa čiary**: čiara sa nakreslí znova tam, kam kópia dopadne (na tej istej ploche), a platňa sa pozdĺž nej ohne ako pri ohybe nakreslenom na tom mieste, teda pohne sa menšia strana. Zrkadlením jedného ohybu cez stred platne vznikne profil U.

**Pole prelisov a žalúzií.** Prelis aj žalúzia sa dajú opakovať lineárnym a kruhovým poľom a zrkadlením, aj spolu s otvormi. V rozvine a DXF je každá inštancia vyznačená na vrstve FORM. Žalúzia a mostík potrebujú pred lisovaním rez: otvorená strana žalúzie a obe dlhé strany mostíka sú v DXF ako čiary na vrstve CUT, takže ich laser vyreže spolu s obrysom. Prelis nakreslený cez okraj plechu alebo cez otvor program odmietne a povie prečo.

**Stena na ohnutej platni.** Keď platňu ohneš podľa čiary, jej bočné strany ostanú rozdelené ohybom na dva kusy. Stena sa dá postaviť na každý z nich: klikni na hranu kusu a medzera od ohybu sa vyplní sama.

**Zaoblený prelis.** Prelis (Form) má v paneli Parametre polomer hrán: dno prechádza do stien oblúkom, zvnútra daným polomerom a zvonka o hrúbku väčším. Polomer musí byť menší ako hĺbka. Obrys môže mať aj vnútorné rohy (tvar L). Keď je prelis dosť hlboký (hĺbka väčšia ako dva polomery a hrúbka), zaoblené je aj jeho ústie: plech prechádza do steny rovnakým polomerom ako pri ohybe.

**Výstuhy cez ohyb.** Stena na hrane má v paneli Parametre počet výstuh, ich šírku a hĺbku: prelisy cez ohyb, rovnomerne rozložené po dĺžke steny. V rozvine a v DXF sú vyznačené na vrstve FORM, tvar plechu nemenia. Výstuha širšia ako dve hrúbky plechu je zvonka dutá (za rebrom je priehlbina, ako po nástroji); užšia je plné rebro.

**Výrez na rozvine.** Čo pridáš, kým je plech zobrazený rozvinutý (výrez nakreslený na rozvine, zaoblenie rohov, pole otvorov), urobí sa na rozvinutom plechu: v strome je za rozvinom a je v DXF pre laser. Výrez a pole či zrkadlenie výrezov ostanú aj po opätovnom ohnutí: každý obrys sa vyreže tam, kde jeho miesto v plechu stojí po ohnutí. Platí to kdekoľvek na plechu: na platni, na stene (aj so skosenými koncami), cez ohyb steny aj cez ohyb podľa čiary či presadenie, na plechu kreslenom z hrany, a aj keď obrys presahuje cez okraj plechu (zárez) alebo má v sebe ostrov, ktorý má ostať stáť. Obrys cez ohyb sa rozdelí: rovné časti sa vyrežú v rovných častiach plechu a časť v ohybe sa obtočí okolo ohybu tak ako plech. Kruh a oblúk ostanú aj v ohybe hladké: otvor má v ohybe jednu oblú stenu, ktorá bez schodíka nadväzuje na jeho stenu v rovných častiach. Platí to aj pre stenu na oblej hrane (lem okolo kruhovej platne, golier okolo otvoru, stena po oblúku), celú: na jej rovnej časti, v jej oblom ohybe aj keď stena nestojí kolmo na platňu (naklonená von aj dovnútra, aj preložená o 180° späť nad platňu). Čo je v rozvine nakreslené, vyreže sa tam, kam to patrí – ako ďaleko po obvode a ako ďaleko od hrany platne cez ohyb hore stenou. Otvor, okno aj zárez od okraja steny tak ostanú po ohnutí na mieste, aj keď prechádzajú z platne cez ohyb na stenu, a ostrov nakreslený vo výreze ostane stáť (alebo vypadne, keď je obrezaný dookola). Keby jadro niektorý obrys v ohnutom diele urobiť nedokázalo, ostane v rozvine a program to oznámi. Ostatné prvky z rozvinutého stavu (zaoblenie rohov) na ohnutom diele nie sú a v strome sú vtedy sivé. Steny a ohyby pridané v rozvinutom stave patria ďalej ohnutému dielu. Keď výrez pretne ohyb, čiara ohybu v rozvine aj v DXF pri ňom končí a pokračuje za ním.

**Výrez cez ohyb.** Výrez, ktorý zasahuje z platne cez ohyb do steny (drážka, okno v rohu), sa v rozvine rozvinie spolu s ohybom: je taký dlhý, koľko plechu naozaj zobral, nie koľko meria nakreslený. Program vtedy rozvíja hotové ohnuté telo, takže to platí pre vlastné aj importované diely.

**Krabica jedným krokom.** Ak klikneš **Príruba na hrane** bez vybranej hrany, program ponúkne postaviť steny na všetkých rovných stranách platne naraz. Pole **Vrátený okraj** pridá na koniec každej steny okraj otočený dovnútra; kde sa susedné steny stretnú v pravom rohu, okraje sa zrežú na 45°. Každá stena a každý okraj je v strome samostatný prvok, takže sa dajú jednotlivo upraviť.

**Skrátenie ohybu.** Pri Základnej prírube je vedľa K-faktora pole **Skrátenie ohybu (90°, R = t)**: hodnota, akú udáva dielňa pre ohyb 90° s vnútorným polomerom rovným hrúbke. Zmena prepočíta K-faktor.

**Poloha steny.** Pri stene ohnutej o 90° na hrane platne vyberieš, kde stojí: **Materiál dnu** (vonkajšia plocha steny je v rovine hrany, diel ostane taký dlhý ako platňa; platňa sa pre ohyb skráti), **Materiál von** (v rovine hrany je vnútorná plocha) alebo **Ohyb von** (ohyb sa začína na hrane, ako doteraz). Polohu má aj stena na konci inej steny (okraj), ak zaberá celý koniec: s materiálom dnu ostane stena pod ňou rovnako vysoká. Dve steny s materiálom dnu na susedných stranách sa v rohu nestretnú v sebe: druhá sa začne tam, kde sa končí ohyb prvej. Rozvin s tým počíta a tam, kde zapustená stena končí vedľa plechu, ktorý ostáva rovný alebo sa ohýba inam, pridá **nárez** (krátka rovná čiara od okraja po začiatok ohybu, v DXF vo vrstve `CUT`). Bez neho by sa plech v rohu nedal ohnúť. Pole **Šírka odľahčenia** spraví namiesto nárezu výrez so zadanou šírkou; stena sa o túto šírku začne ďalej.

**Stena na kúsku hrany.** Ak klikneš na hranu, ktorú skrátila iná stena alebo výrez, program doplní medzery tak, aby stena stála práve na tom kúsku.

**Úkos na koncoch steny.** Príruba na hrane má polia **Úkos na jednom konci** a **Úkos na druhom konci** (v stupňoch od kolmice, 0 až 85). Koniec steny sa zreže šikmo na rovnej časti za ohybom. S úkosom 45° sa vrátené okraje dvoch susedných stien stretnú v rohu a nevojdú do seba (vaňa s lemom dovnútra). Rozvin aj DXF majú zrezané rohy. Na zrezanú bočnú hranu sa ďalšia stena postaviť nedá.

**Prelis** vtlačí do plechu tvar podľa uzavretého obrysu: jamku, výstupok alebo prelisovaný panel so stenami kolmými na plech. Klikni na rovnú plochu plechu, **Skica**, nakresli obrys (obdĺžnik, kruh, ľubovoľný uzavretý tvar) a klikni **Prelis**. Zadáš hĺbku; prelis ide smerom od plochy so skicou, voľba **Smerom k ploche so skicou** ho otočí. Obrys je vnútro priehlbiny, steny stoja o hrúbku plechu mimo neho. V rozvine ostáva plech celý a obrys prelisu je v ňom len vyznačený (v DXF vo vrstve `FORM`), aby bolo vidno, kam ide nástroj.

**Žalúzia** je druhý tvar Prelisu (pole **Tvar** v dialógu): nakresli obdĺžnik a program ho pozdĺž jednej dlhej strany odreže a vyklopí okolo druhej o zadanú hĺbku, s bočnicou na každom krátkom konci. Voľba **Otvoriť druhú dlhú stranu** otočí, ktorá strana sa otvára.

**Mostík** je tretí tvar: pásik medzi dlhými stranami obdĺžnika sa po oboch stranách odreže a zdvihne o zadanú hĺbku, na krátkych koncoch stúpa pod 45°. Obdĺžnik musí byť dlhší než dvojnásobok hĺbky plus dve hrúbky plechu.

**Zatvorenie rohu.** Príruba na hrane má voľbu **Zavrieť rohy k susedným stenám** (predvolene zapnutú): kde susedná strana platne už má stenu ohnutú tým istým smerom, nová stena pokračuje až po jej vonkajšiu plochu a v rohu neostane medzera. Ručne sa to isté dá spraviť zápornou medzerou na konci, ktorá stenu predĺži za jej hranu.

**Stena na boku steny.** Príruba na hrane sa dá postaviť aj na bočnú hranu steny (tú, čo ide od ohybu po jej koniec): vznikne záložka za roh, napríklad na zvarenie alebo znitovanie rohu krabice. Postup je rovnaký, len klikneš na bočnú hranu.

**Údaje o ohyboch pre ohýbačku.** Panel Parametre pri Rozvine vypíše každý ohyb: smer (nahor alebo nadol voči ploche, na ktorú sa v rozvine pozeráš), uhol a vnútorný polomer. V DXF je pri každej čiare ohybu ten istý text vo vrstve `BEND_TEXT` (napríklad `UP 90 R2`).

**Kontroly.** Ak stena alebo ohnutá časť vojde do iného miesta plechu, prvok dostane v strome chybu „runs into the sheet“ (tvar sa spraví, ale takto ohnúť nejde). Ak sa pásy v rozvine prekryjú, Rozvin to napíše: taký diel sa nedá vyrezať z jedného kusa.

**K-faktor** sa zadáva aj pri platni (v dialógu Základnej príruby aj v paneli Parametre) a platí pre všetky steny na nej.

**Rozvin** ukazuje na rozvinutom plechu čiary ohybov a v paneli Parametre rozmer rozvinu, počet ohybov a otvorov a počet výrezov, ktoré sa rozvinúť nedali.

Čo nejde z princípu: ohnúť platňu podľa čiary, cez ktorú alebo v ktorej ohybe už stojí stena – stojaca stena sa ohnúť nedá; stene treba dať medzeru, aby končila pred ohybom, alebo platňu ohnúť najprv a stenu pridať potom. Výrezy nakreslené na rozvine sa na zvalcovanej časti spravia. Stenu, ktorá vojde do plechu, a pásy, ktoré sa v rozvine prekrývajú, program oznámi, ale diel spraví. Prekrytie oznámi aj pri jazýčkoch z okna, ktoré sú dlhšie, než má okno miesta.

**Kontrola plechov** (pre vývoj): `python3 tools/checks/sheet_volume_check.py tools/checks/sheet_parts.json` prejde 175 pripravených dielov, `python3 tools/checks/sheet_sweep.py [semienko] [počet]` vygeneruje stovky ďalších (každý parameter steny zvlášť a náhodné kombinácie) a každý overí viacerými nezávislými spôsobmi: objem rozvinu proti ploche DXF, rozvin z prvkov proti rozvinu telesa, vzorec, objem ohybov, uloženie a otvorenie, späť a znova, potlačenie prvkov, zmena hrúbky a cesta cez STEP.

Rozvinutá dĺžka sa počíta z rovných úsekov a z dĺžky ohybu `uhol × (polomer + K × hrúbka)`. K-faktor hovorí, kde v hrúbke si plech pri ohybe zachová dĺžku (0 vnútri, 1 vonku); pre oceľ ohýbanú na lise je to približne 0,44, presnú hodnotu má dodávateľ plechu alebo ohýbačka.

**Otvory a výrezy**: Odobratie a Diera urobené do ohnutého plechu kolmo cez niektorú rovnú plochu sa prenesú do rozvinu aj do DXF na správne miesto. Skicu otvorov nakresli na rovinu rovnobežnú s danou plochou plechu.

Otvory zopakované poľom alebo zrkadlením sa prenesú tiež, každá kópia na svoje miesto. Výrez cez všetko, ktorý prejde viacerými rovnými časťami plechu (obe ramená U), je v rozvine na každej z nich. Výrezy, ktoré sa dotýkajú alebo prekrývajú, sú v rozvine jeden otvor.

Obmedzenia: otvor, ktorý zasahuje do ohybu alebo prechádza plochou šikmo (aj stenou naklonenou nad platňu), program berie z rozvinutia samotného telesa (rozvin aj vtedy leží tam, kde bola nakreslená platňa, takže výrez nakreslený na ňom je v ohnutom diele na tom istom mieste); keď sa teleso rozvinúť nedá, oznámi počet vynechaných výrezov. **Výrez idúci plechom šikmo** (rezaný v ohnutom diele pod uhlom k plechu, aj cez ohyb) má na hornej a dolnej strane plechu obrys na inom mieste. V rozvine je nakreslený tak ďaleko, ako siaha na oboch stranách spolu: lúč kolmý na plech tak otvor uvoľní v celej hrúbke a šikmý bok sa prípadne dorobí po ohnutí. Zahĺbenie pre skrutku sa takto neberie – v rozvine je diera s priemerom otvoru. Časť telesa, ktorá nie je plech (výstupok vedľa plechu), v rozvine nie je a program to povie. Pri rozvinutí telesa (aj dielu zo STEP) sa plech, o ktorý sa iný kus len opiera (koniec lemu o stenu, jazýček za susednou stenou), berie celý. Ďalšie lemy na hranách sa zatiaľ pridať nedajú.

### Rozmiestnenie na tabuli (laser, plazma, vodný lúč)

Plechy › **Rozmiestnenie** uloží rozvinuté diely na tabule plechu čo najtesnejšie. Do zoznamu sa pridajú diely (otvorený diel je v ňom hneď) s počtom kusov a s tým, či sa smú otáčať a prevracať; tabule na sklade (3000 × 1500, 2500 × 1250, 2000 × 1000, 4000 × 2000, 6000 × 2000 alebo vlastný rozmer) s počtom kusov, používané v danom poradí; stroj (laser, plazma, vodný lúč, vlastné) nastaví medzeru medzi dielmi a okraj tabule, otáčať sa dá vôbec, o 180°, po 90°, 45°, 15° alebo 5°.

Diely sa ukladajú v skutočnom tvare, nie ako obdĺžniky: menšie diely idú aj do otvorov veľkých (konzola do okna rámu), medzera sa dodrží všade. Tabule sa plnia zľava, takže zvyšok poslednej tabule zostane vpravo v jednom kuse; program skúša viac poradí dielov po zadaný čas a vyberie to, ktoré potrebuje najmenej tabúľ a z poslednej najmenej. Výsledok ukáže každú tabuľu s využitím, dĺžku a využitie použitej časti poslednej tabule, rozmer zvyšku, dĺžku rezu, počet prepalov a hrúbku a materiál; diely z rôznych hrúbok alebo materiálov ohlási. Diely, ktoré sa nezmestia na žiadnu tabuľu, vypíše.

**Výstup:** DXF pre stroj, jeden súbor na tabuľu: obrysy a otvory na vrstve CUT, ohyby na BEND (s popisom smeru a uhla), tabuľa na vrstve SHEET (nereže sa) a názvy dielov na LABEL; a PDF s nákresom každej tabule. Cez MCP `nest_parts`.

## Zvárance

The **Weldments** tab makes welded frames out of bar stock.

1. Draw a sketch with the axes of the frame: every line is one bar. Construction lines are left out.
2. Click **Structural Member** and pick the profile: rectangular or round tube, angle, flat or round bar, I beam (IPE, HEA, HEB, HEM) or channel (UPE), in a standard size or your own. The section stands centred on the line, its width in the sketch plane, and can be turned about the bar.
3. Corners are mitred, or one of the two bars runs through and the other stops at its side. With **Fit the ends to the bars they run into** every end is sawn along the face it meets or shaped to a round tube or a corner of several bars, also those of earlier frames of the part: a frame in space is several sketches, each with its member.
4. **End Cap** closes the selected ends: on the end, flush (the bar is cut shorter) or inside the tube. **Gusset** puts a stiffening plate into the corner of two selected flat faces, with the height of its ends, a notch for the weld, and several side by side.
5. **Cut List** shows what the frame is made of. *Bill*: equal pieces together with length, end cuts, count and mass; a hole drilled into one of them makes it a piece of its own. *Cutting plan*: the bars cut out of the lengths they are sold in, with the saw cut. *Welds*: where the pieces are welded, fillet or butt, the throat, the length and the weld metal. All of it saves as a workbook, and **Make an Assembly** turns the frame into an assembly where every bar, cap and gusset is a part of its own, with the fillet welds as solids.

Over MCP: `structural_member`, `end_cap`, `gusset`, `cut_list`, `weldment_assembly`.

Limits: the welds are counted from where the pieces touch; preparation of the edges, weld symbols on the drawing and the strength of the welds are not derived from them (the Joint Check does the latter for one weld). The assembly is made from the frame as it is now and does not follow later changes of it. An angle or a channel is fitted along its outside box, not along its open side, except a bar that fits between the flanges.

## Výkresy

Výkres je samostatný dokument (`*.ctrl3ddrw`) s jedným alebo viacerými listami. Každý list má formát (A4 až A0 na výšku alebo na šírku, alebo vlastný rozmer), mierku podľa ISO 5455 (1:1000 až 50:1), normu (ISO, ASME, DIN, STN, JIS), premietanie v 1. kvadrante (Európa, ISO E) alebo v 3. kvadrante (Amerika, ISO A), rám so strediacimi značkami a delením na polia (písmená a čísla po okraji) a popisové pole podľa ISO 7200: názov, číslo výkresu, materiál, hmotnosť, mierka, symbol premietania, formát, kreslil, kontroloval, schválil, dátum, firma, revízia, list a nad poľom všeobecné tolerancie a povrch, keď ich vyplníš. Materiál a hmotnosť sa doplnia samé z dielu prvého pohľadu.

**Pohľady.** Pohľad ukazuje diel, zostavu alebo súbor STEP spredu, zozadu, zhora, zdola, zľava, sprava, izometricky, dimetricky alebo trimetricky, prípadne z ľubovoľného smeru. Viditeľné hrany sú hrubé, hrany medzi plynule nadväzujúcimi plochami (zaoblenia) tenké a skryté hrany, keď ich zapneš, tenké čiarkované. Skrytá hrana, ktorá leží na viditeľnej, sa nekreslí. **Odvodený pohľad** sa položí nad, pod, vľavo alebo vpravo od iného a drží s ním os: posunieš pôvodný pohľad a odvodený ide s ním. Čo ukáže, určuje premietanie listu – v 1. kvadrante je pohľad zhora pod pohľadom spredu a pohľad zľava napravo od neho, v 3. kvadrante pohľad zhora nad ním a pohľad sprava napravo. Keď premietanie listu zmeníš, odvodené pohľady preskočia na druhú stranu a ukazujú to isté. Pohľad môže mať vlastnú mierku (pod ním sa napíše, napríklad „(1:2)“) a popis.

**Nový výkres z modelu** rozloží na list štandardné pohľady – spredu, zhora, zboku a izometrický – a vyberie najväčšiu normalizovanú mierku, pri ktorej sa zmestia vedľa popisového poľa. Izometrický pohľad sa v prípade potreby zmenší, aby sa zmestil do voľného rohu.

**Výstup:** PDF (všetky listy, každý na jednej strane), DXF (R12, vrstvy VISIBLE, HIDDEN, TANGENT, FRAME, TITLE, TEXT s typmi čiar) a SVG, všetko vektorovo v skutočnej veľkosti v milimetroch. Hrúbky čiar, čiarkovanie a písmo idú podľa normy listu: ISO 128 a 3098 (0,5 / 0,25 mm, písmo 3,5 mm), ASME Y14.2 (0,6 / 0,3 mm, písmo 3 mm). Slovenské a ostatné stredoeurópske znaky v PDF fungujú aj bez vloženého písma. Model sa číta znova len vtedy, keď sa jeho súbor zmení; cesty k modelom sa ukladajú relatívne k výkresu, takže sa výkres dá presunúť spolu s dielmi.

**Okno výkresu.** Súbor › Nový výkres (alebo karta Výkres › Nový výkres) urobí výkres otvoreného dielu či zostavy – keď ešte nie je uložený, program ponúkne uloženie. Namiesto 3D okna sa ukáže list na sivom stole: koliesko zväčšuje okolo kurzora, pravé alebo stredné tlačidlo posúva, F alebo dvojklik stredným tlačidlom ukáže celý list. Pohľad sa vyberie kliknutím a posunie ťahaním; odvodené pohľady idú s ním a sám odvodený pohľad sa dá posúvať len po osi so svojím rodičom. Dvojklik na pohľad otvorí jeho model, Delete ho zmaže aj s pohľadmi odvodenými z neho, pravé tlačidlo ponúkne odvodený pohľad, otvorenie modelu, skryté a dotykové hrany a zmazanie. **Pohľad na model** sa vyberie zo súboru a smeru a **odvodený pohľad** sa položí myšou – rámček ide za kurzorom a strana sa určí podľa toho, kam ho potiahneš. Strom vľavo ukazuje listy a pod nimi pohľady (odvodené pod svojím rodičom); vlastnosti pod ním upravia pohľad (názov, popis, smer, stred, vzdialenosť, mierka, skryté a dotykové hrany) alebo list (formát, rozmer, mierka, norma, premietanie a všetky polia popisového poľa). Listy sa prepínajú záložkami pod papierom, „+“ pridá ďalší. Všetko ide cez späť/znova. Výstup do PDF, DXF a SVG je na karte Výkres; **tlač** (Ctrl+P) ide v skutočnej veľkosti, každý list na svoj formát papiera, list väčší ako papier v tlačiarni sa zmenší.

**Nastavenia › Výkresy:** norma nových výkresov (ISO, ASME, DIN, STN / ČSN, JIS), premietanie (podľa normy, európske alebo americké), formát a orientácia papiera, či k základným pohľadom pridať izometriu, či zobrazovať skryté a dotykové hrany a čím sa vyplní popisové pole – firma, kreslil, všeobecné tolerancie; dátum a názov podľa modelu sa doplnia samé. Popisky v popisovom poli sú v jazyku programu. Každý list sa dá neskôr prepnúť na inú normu: keď mal premietanie svojej normy, prepne sa s ňou.

**Kóty.** Inteligentná kóta kótuje, čo vyberieš myšou v pohľade: hranu jej dĺžkou, celú kružnicu priemerom, oblúk polomerom, dva body (rohy, stredy kružníc) ich vzdialenosťou, bod a hranu kolmou vzdialenosťou, dve rovnobežné hrany ich vzdialenosťou a dve rôznobežné uhlom. Kóta ide za myšou a kliknutím sa položí; vodorovná, zvislá alebo šikmá sa vyberie podľa toho, kam ju potiahneš. Pri priemere sa rovnaké diery v pohľade spočítajú samé („4× ⌀10“). Hodnota sa meria na modeli, takže nezávisí od mierky; kóta sa hýbe s pohľadom, ťahaním sa presunie, Delete ju zmaže a polomer či priemer nasleduje kružnicu, keď sa v modeli zmení. Vo vlastnostiach sa dá prepísať text (`<>` zastupuje hodnotu), pridať text pred a za, počet desatinných miest a tolerancia: súmerná (±0,1), úchylky (+0,1 nad −0,05), uloženie (H7), teoreticky presný rozmer v rámčeku a informatívny v zátvorke. **Automatické kóty** pridajú k vybranému pohľadu celkovú šírku a výšku a priemer každého druhu diery – tie, čo už na pohľade sú, nepridávajú znova. **Poznámka** je text s odkazovou čiarou na hranu, kružnicu alebo roh (aj viac riadkov), alebo bez nej. **Osové kríže** sa kreslia na každú celú kružnicu (dajú sa vypnúť pre pohľad).

Kóty idú podľa normy listu: ISO, DIN, STN a JIS píšu hodnotu nad kótovaciu čiaru a otočenú s ňou, ISO/DIN/STN s desatinnou čiarkou, šípky plné 30° dlhé 3 mm, pomocné čiary s medzerou 1 mm a presahom 2 mm; ASME píše hodnotu vodorovne v prerušení čiary, s desatinnou bodkou, šípky 3 : 1 a pomocné čiary s medzerou 1,5 mm a presahom 3 mm. Keď je medzi šípkami málo miesta, idú šípky zvonka. V DXF sú kóty na vrstve DIMENSIONS, šípky ako SOLID a ⌀, ° a ± ako %%c, %%d a %%p.

**Rezy, detaily a rozvin.** **Rez** (karta Výkres › Rez): klikneš bod v pohľade, cez ktorý rez ide (roh alebo stred kružnice sa pritiahne), potom stranu, z ktorej sa pozerá – vodorovný alebo zvislý rez cez celý pohľad sa ukáže so šípkami a klikom ho potvrdíš, potom položíš pohľad. Rez ukáže, čo leží za rovinou rezu, rezané plochy sú šrafované tenkými čiarami pod 45°, susedné diely zostavy opačne a riedšie (ISO 128-50). Na pôvodnom pohľade je čiara rezu (tenká čiarkobodková s hrubými koncami), šípky smerom pohľadu a písmená; nad rezom „A–A“ (ASME „SECTION A-A“ pod ním). Vo vlastnostiach sa dá zmeniť písmeno a smer pohľadu. **Detail**: klikneš stred a ťahaním veľkosť kružnice; detail ukáže, čo je v kružnici, dvakrát väčšie ako pôvodný pohľad (mierka sa dá zmeniť), na pôvodnom pohľade kružnica s písmenom, nad detailom „B (4:1)“. Rez a detail sa posúvajú voľne, s pôvodným pohľadom sa zmažú. **Rozvinutý tvar** plechového dielu: obrys a otvory, ohybové čiary očíslované a pod pohľadom tabuľka ohybov (číslo, smer HORE/DOLE, uhol, vnútorný polomer) – dá sa vypnúť.

**Pomocný a prerušený pohľad, tabuľka dier.** Tlačidlo Rez má ponuku aj s Detailom, **Pomocným pohľadom** (klikneš rovnú šikmú hranu a stranu – pohľad sa pozerá kolmo na ňu, šikmá plocha je v skutočnej veľkosti; na pôvodnom pohľade šípka s písmenom) a **Prerušeným pohľadom** (klikneš dva body v dlhom pohľade – úsek medzi nimi sa vynechá, konce sa priblížia na 8 mm a medzi nimi sú tenké čiary prerušenia s cikcakom; kóty cez prerušenie ukazujú skutočnú dĺžku; vo vlastnostiach „Zrušiť prerušenia“). Tlačidlo Poznámka má ponuku s Drsnosťou, Pozíciou a **Tabuľkou dier**: klikneš počiatok (roh sa pritiahne) a miesto tabuľky; diery pohľadu sa označia podľa veľkosti (A1, A2 … najmenšie, B1 … ďalšie) a tabuľka ukáže ich X, Y od počiatku a priemer – na vŕtanie a CNC.

**Lomený rez a polrez.** V ponuke tlačidla Rez je **Lomený rez**: klikneš body, ktorými má rez prejsť (napríklad stredy dier v rôznych radoch), pravým tlačidlom, Enterom alebo dvojklikom skončíš, potom stranu pohľadu. Čiara rezu sa zlomí v polovici medzi bodmi; v reze sa zlomy nekreslia a všetky prerezané diery sú v jednom reze. Na pôvodnom pohľade má čiara hrubé konce aj hrubé rohy v zlomoch. **Polrez**: klikneš os súmerného dielu (stred kružnice sa pritiahne) a myšou stranu – polovica pohľadu je v reze, druhá polovica celá a medzi nimi osová čiara; čiara rezu ide zvonka k osi a tam sa zalomí.

**Veľké zostavy, závity a nerezané diely.** List sa drží ako obrázok: približovanie a posúvanie je okamžité a po zastavení sa list prekreslí ostro; kreslí sa len to, čo je v okne. Pre výkresy sa závity nemodelujú (diery a drieky sú hladké), čo výkres zostavy so skrutkami mnohonásobne zrýchli. Závity sa kreslia podľa ISO 6410: zboku tenké čiary na päte závitu skrutky a hrubá čiara konca závitu, v reze závitovej diery tenké čiary na vrcholoch, pri pohľade v osi tri štvrtiny tenkej kružnice. V reze zostavy sa skrutky, matice, podložky, kolíky a perá nerežú (ISO 128-50); vlastný diel (hriadeľ) sa dá označiť v okne materiálu „Nerezať v rezoch“.

**Rýchle výkresy veľkých zostáv**: premietania pohľadov sa počítajú naraz vo viacerých vláknach (každý pohľad vo svojom) a ukladajú sa na disk – výkres sa znova otvorí hneď, kým sa model a žiadny súbor pod ním nezmenil (zostava 225 dielov, 4 pohľady: prvé otvorenie 2,8 s → 1,5 s na dvoch jadrách, ďalšie 0,07 s). Rezy sa pri prvom otvorení počítajú naraz s pohľadmi. Na disk sa ukladajú aj rezy a vylomenia (detaily sa robia z uložených premietaní), takže aj výkres s rezmi sa znova otvorí hneď. Pre MCP/CLI cache zapne premenná `CTRL3D_PROJECTION_CACHE`.

**Iná poloha zostavy** (pohľad › Polohy…): pohľad zostavy ukáže zvolenú pózu jej kĺbov a súčiastky, ktoré sa hýbu, dokreslí v iných pózach čiarou s dvoma bodkami (ISO 128-2) – napr. páka zatvorená a otvorená v jednom pohľade; premietnuté pohľady ich ukážu tiež.

**Kontrola výkresu po zmene modelu** (Výkres › Kontrola výkresu…): kóty si pamätajú, na čom ležia ich body (roh, hrana, stred kružnice). Keď sa model zmení a kóta stratí svoju hranu, na obrazovke je oranžová a v kontrole sa ukáže jej hodnota teraz a po vrátení – jedným klikom sa vráti na najbližšie rohy a kružnice (hodnota sa prepočíta) alebo sa odstráni.

**Vloženie DXF/DWG do listu** (Výkres › Vložiť DXF/DWG…): firemná pečiatka alebo starý výkres priamo na liste – čiary, oblúky, krivky, texty (aj s diakritikou v kódovaní 1250), bloky a kóty sa uložia do výkresu na svojich hladinách a vo svojich farbách. Dá sa posunúť, zmenšiť, natočiť, prispôsobiť rámu alebo dať do rohu a môže nahradiť vlastnú pečiatku listu; po zmene súboru sa znova načíta. DWG ide cez ODA File Converter alebo LibreDWG `dwg2dxf`.

**Hladiny a štýly čiar** (Výkres › Hladiny…): hladiny programu (viditeľné, skryté, osi, kóty, poznámky, zvary, kreslenie…) aj vlastné hladiny, každá s farbou, hrúbkou čiary, zobrazením a tlačou – netlačená hladina je len na obrazovke ako pomocné čiary. Každá poznámka, kóta či tvar môže mať svoju hladinu, farbu a hrúbku; platí to pre PDF, SVG, DXF aj tlač.

**Šablóny výkresov** (Súbor › Uložiť ako šablónu…, *.ctrl3ddrt): listy výkresu – papier, mierka, norma, čiary, pečiatka s rozložením, nadpismi, firmou, kresliacim a všeobecnými toleranciami, nastavenia kusovníka a tabuľky uložení a to, čo je nakreslené priamo na liste (texty, tabuľky, tvary) – bez pohľadov, zmien, názvu, čísla a dátumu. Keď sa vyberie v Nastavenia › Výkresy › Šablóna, nové výkresy z nej vychádzajú.

**Kóty z modelu** (Automatické kóty › Kóty z modelu): kóty, s ktorými bol diel namodelovaný, prídu do zvoleného pohľadu alebo do všetkých pohľadov listu – riadiace kóty náčrtov videných kolmo (dĺžky, vzdialenosti, priemery, polomery, uhly) tam, kde boli v náčrte, a hĺbky vytiahnutí a výrezov videných zboku. Vynechajú sa odvodené a tie, čo už pohľad má.

**Pozície pod sebou a podzostavy**: k pozícii sa dajú naukladať ďalšie čísla na tú istú odkazovú čiaru (skrutka, podložka, matica) doprava, dole, doľava alebo hore (panel pozície). Kusovník ukáže podzostavu ako jeden riadok, namiesto nej jej diely (spočítané, nanovo očíslované, pozície idú s nimi) alebo jej riadok a pod ním jej diely ako 2.1, 2.2 (Upraviť kusovník).

**Vysunutý a otočený prierez** (ISO 128-44): rez môže ukázať len plochu rezu bez toho, čo je za ňou, umiestnenú kdekoľvek aj s písmenami, alebo túto plochu otočenú okolo čiary rezu priamo do pohľadu – tenkými čiarami a šrafovanú, bez vlastnej čiary rezu a písmen. Volí sa v paneli rezu (Ukazuje).

**Kreslenie vo výkrese** (skupina Čiara na karte Výkres): čiary, lomené čiary (otvorené aj uzavreté), obdĺžniky, kružnice, oblúky a text aj s rámčekom, hrubou, tenkou, čiarkovanou, bodkočiarkovanou alebo dvojbodkočiarkovanou čiarou (ISO 128-2). Začaté na pohľade sa hýbu s ním, inak ostanú na liste; rohy pohľadov a konce nakreslených tvarov sa prichytia, Shift kreslí vodorovne alebo zvisle. Text môže mať vlastnosti cez $PRP.

**Export do DWG** (Export › DWG…, formát AutoCAD 2018): DWG je uzavretý formát, preto sa list zapíše do DXF a do DWG ho prevedie bezplatný ODA File Converter alebo dxf2dwg z LibreDWG – program ich nájde tam, kde sa zvyčajne inštalujú, alebo sa vyberú v Nastavenia › Výkresy. Keď prevodník chýba, program povie, čo nainštalovať.

**Zvary v pohľadoch** (Poznámka › Zvar): klikáš pozdĺž spoja (rohy sa prichytia) a zvar sa nakreslí ako šupiny v mierke pohľadu, šírka a strana sa menia v paneli; Poznámka › Zvar v reze vyplní naklikaný obrys čiernou, ako sa zvar kreslí v reze. V DXF majú vlastnú vrstvu WELDS.

**Kusovník po svojom** (Kusovník › Upraviť kusovník...): stĺpce sa vyberú a zoradia (pozícia, počet, názov, súbor, materiál, ľubovoľná vlastnosť dielov alebo vlastný stĺpec vypĺňaný ručne) s vlastným nadpisom a šírkou; kusovník sa zoradí podľa ktoréhokoľvek stĺpca a môže sa v tom poradí prečíslovať – pozície na výkrese idú s ním. Bunky sa dajú prepísať len na výkrese, diely vynechať a pridať vlastné riadky (nakupované položky, lepidlo). **Vlastná tabuľka** (Kusovník › Tabuľka) je ľubovoľná tabuľka textu na liste, prvý riadok hlavička, s vlastnosťami cez $PRP.

**Vlastnosti modelu vo výkrese**: v Súbor › Vlastnosti… má diel alebo zostava vlastné vlastnosti (číslo dielu, popis, povrchová úprava, dodávateľ…). Poznámka alebo pole pečiatky s $PRP:"Názov" napíše hodnotu a mení sa s modelom (v paneli poznámky „Vložiť vlastnosť modelu...“); k dispozícii sú aj Name, File, Material, Mass a Size modelu a mierka, list a polia pečiatky. Title alebo Description a Number alebo Part number vyplnia prázdny názov a číslo výkresu.

**Uloženia podľa ISO 286**: pri tolerancii Uloženie sa trieda (H7, g6, js9 alebo dvojica H7/g6) vyberie zo zoznamu odporúčaných alebo napíše a program ju overí v norme; dá sa zobraziť ako kód, kód s medznými úchylkami, len úchylky alebo medzné rozmery nad sebou, panel ukáže, čo norma pre ten rozmer dáva. Zaškrtnutím **Tabuľka uložení** v paneli listu pribudne nad kusovníkom alebo popisovým poľom tabuľka všetkých uložení listu s hornou a dolnou úchylkou.

**Rozložený pohľad zostavy** (tlačidlo Rozložiť... v paneli pohľadu na zostavu): komponenty sa posunú len v tom pohľade – ručne o X, Y, Z v mm alebo naraz tlačidlom Rozostúpiť (najväčší diel ostane, ostatné sa od neho odsunú, mimo neho a ešte o zvolený násobok vlastnej veľkosti); tenké čiary ukazujú, odkiaľ diel prišiel. Pozície a kusovník idú s posunutými dielmi; Zložiť vráti všetko späť.

**Orezaný pohľad** (pod tlačidlom Rez › Orezať pohľad): klikáš rohy časti pohľadu, ktorá má ostať; kreslia sa len hrany, osi a závity vo vnútri obrysu a pohľad ostane na mieste. Zrušíš ho v paneli pohľadu.

**Osi ručne** (pod tlačidlom Poznámka › Os): dve hrany dajú os v strede medzi nimi, dve diery alebo body os medzi nimi, s presahom za koncami. Automatické stredové značky a osi: presah sa nastaví pri pohľade („Osi presahujú o“), jednotlivé sa odstránia kliknutím (Skryť stredové značky) a vrátia v paneli pohľadu.

**Šrafovanie podľa materiálu** (panel listu › Šrafovanie podľa materiálu, ISO 128-50): oceľ dvojicami čiar, bronz, mosadz a meď s čiarkovanou čiarou medzi, hliník dvoma čiarami a čiarkovanou, plast krížom, guma hustým krížom, drevo s vláknami; liatina a diely bez materiálu všeobecným šrafovaním. Každý diel rezu alebo čiastočného rezu môže mať vlastný vzor, uhol a rozostup (Šrafovanie... v paneli pohľadu).

**Čiastočný rez** (pod tlačidlom Rez, ISO 128-44): na pohľade modelu klikáš rohy obrysu, uzavrieš ho (prvý roh, pravé tlačidlo alebo Enter) a zadáš hĺbku od prednej strany modelu; čo je vo vnútri, sa do tej hĺbky odreže, rezné plochy sa šrafujú ako v reze (skrutky a kolíky zostavy ostanú celé) a obrys sa kreslí tenko tam, kde ide cez súčiastku. Na pohľade ich môže byť viac, posledný sa odstráni v paneli pohľadu. Závitové diery, ktoré výrez otvorí, ukážu závit podľa ISO 6410 (tenké čiary a hrubý koniec závitu); v otočenom reze sa závity druhého ramena otočia s ním.

**Kóta skosenia** (pod tlačidlom Inteligentná kóta): vyberieš hranu skosenia, potom hranu, ktorú skosenie reže (os alebo hranu plochy), a miesto hodnoty; napíše sa dĺžka pozdĺž tej hrany a uhol k nej, „2 × 45°“ (na listoch ASME „2 X 45°“), s odkazom zo stredu skosenia. Hodnota sa meria z modelu ako pri každej kóte.

**Popis diery** (pod tlačidlom Poznámka): klikneš dieru videnú spredu a miesto popisu; priemer a hĺbka (pri priechodnej bez hĺbky, na listoch ASME THRU), závit (M10 ↧19,1 z kozmetického závitu a pod ním vŕtanie), valcové záhlbenie (⌴⌀15 ↧9) alebo kužeľové (⌵⌀13 × 90°) sa načítajú z modelu a počet rovnakých dier v pohľade (4× / 4X) sa doplní sám. Je to poznámka so šípkou na kružnici diery – dá sa upraviť ako každá poznámka. Značky hĺbky a záhlbenia sa kreslia čiarami, takže sa vytlačia aj v PDF, SVG a DXF.

**Tabuľka zmien** (vlastnosti listu › Zmeny): v pravom hornom rohu rámika, široká ako pečiatka – písmeno zmeny, čo sa zmenilo, dátum a kto schválil, najstaršia hore. „Pridať zmenu“ dá ďalšie písmeno (bez I, O, Q, S, X, Z), dnešný dátum a autora z nastavení; bunky sa upravujú priamo v tabuľke. V pečiatke sa ako zmena ukáže posledné písmeno, ak tam nie je napísané iné; Rozložiť pohľady sa tabuľke vyhne. **Značka zmeny** (pod tlačidlom Poznámka): písmeno v trojuholníku s odkazom na miesto zmeny.

**Značky zvarov** (pod tlačidlom Poznámka, ISO 2553; na listoch ASME podľa AWS A2.4): klikneš hranu spoja a miesto odkazovej čiary, v okne vyberieš zvar na strane šípky a na druhej strane – kútový, I, V, 1/2 V, Y, HY, U, J, otvorový, bodový, švový – rozmer pred značkou (a5, s8), dĺžku za ňou (4×50 (100)), tvar povrchu (rovný, vypuklý, dovnútra vypuklý), po obvode (krúžok), na montáži (vlajka) a metódu do chvosta (135, 111 ISO 5817-C). ISO kreslí stranu šípky na plnej čiare a druhú stranu pod čiarkovanou (pri obojstrannom zvare bez nej), ASME stranu šípky pod čiarou. Úprava vo vlastnostiach (Upraviť...).

**Osi dier a hriadeľov** (ISO 128-2) sa kreslia samy: os každej diery, hriadeľa, nálitku a kužeľa videného zboku, kúsok za obrys, v pohľadoch aj rezoch (aj otočených); pri odstupňovanom hriadeli jedna os cez celú dĺžku. Len tam, kde je obrys nakreslený (os skrytej diery so skrytými hranami), nie na zaobleniach hrán. Vypína sa pri pohľade („Osi“ v paneli a v ponuke).

**Editor pečiatky** (vlastnosti listu › Popisové pole › Rozloženie › Upraviť...): polia pečiatky v tabuľke a s náhľadom – čo pole zobrazuje (údaj pečiatky, mierku, formát, číslo listu, symbol premietania, logo alebo vlastné pole, ktoré potom dostane riadok v paneli), popis ("-" bez popisu), poloha a veľkosť v mm, písmo a zarovnanie na stred; polia sa v náhľade vyberajú a ťahajú myšou po celých mm. Pripravené rozloženia podľa noriem: **ISO 7200**, **ASME Y14.1** a jednoduché dielenské; vyberajú sa aj priamo v paneli. Logo (PNG, JPG, BMP, SVG) sa tlačí v PDF, SVG aj na papier. Vlastné šablóny sa ukladajú a otvárajú ako súbory `*.ctrl3dtitle`, jedna sa dá nastaviť pre nové výkresy. Hodnoty v nízkych alebo úzkych poliach dostanú menšie písmo a nepretečú.

**Súradnicové kóty pohľadu** (pod tlačidlom Inteligentná kóta): celý pohľad naraz – stredy dier a protiľahlé hrany od ľavého dolného rohu (pri okrúhlom diele od stredu), pod pohľadom v smere x a vľavo v smere y.

**Automatické pozície** (pod tlačidlom Poznámka): na každý diel zvoleného pohľadu zostavy, ktorý pozíciu ešte nemá, sa dá pozícia s číslom z kusovníka; odkazová čiara končí na hrane toho dielu, ktorú pohľad naozaj ukazuje, pozície stoja v stĺpcoch a radoch okolo pohľadu v poradí čiar, aby sa nekrížili.

**Rozložiť pohľady** (pod tlačidlom Štandardné pohľady): pohľady listu sa rozložia nanovo – pohľad s pohľadmi premietnutými z neho spolu, rezy, detaily a ostatné okolo nich a popisového poľa, v najväčšej normalizovanej mierke, v ktorej sa všetky aj s kótami zmestia. Pri zmene formátu listu idú pohľady na rovnaké miesta v rámiku a na menšom papieri sa mierka zníži.

**Otočený rez.** V ponuke tlačidla Rez: klikneš bod na prvom ramene (napríklad stred diery), os, v ktorej sa čiara lomí, a bod na druhom ramene, potom stranu pohľadu. Časť pozdĺž druhého ramena sa otočí okolo osi do línie s prvým – diery po obvode príruby sú v jednom reze.

**Geometrické tolerancie a základne.** V ponuke tlačidla Poznámka: **Geometrická tolerancia** (ISO 1101) – klikneš prvok (hranu alebo kružnicu) a miesto rámčeka; v okne vyberieš vlastnosť (priamosť, rovinnosť, kruhovitosť, valcovitosť, tvar čiary a plochy, rovnobežnosť, kolmosť, sklon, poloha, súosovosť, súmernosť, kruhové a celkové hádzanie), hodnotu, valcové pásmo ⌀, stav materiálu M alebo L a až tri základne. Značky sa kreslia čiarami, nie písmom. **Základňa** (ISO 5459) – písmeno v štvorčeku na vyplnenom trojuholníku na prvku; ponúkne sa ďalšie voľné písmeno.

**Kóty od základne, reťazec a súradnicové kóty.** V ponuke tlačidla Inteligentná kóta: **Kóty od základne** – prvý kliknutý bod je základňa, kóty k ostatným bodom idú jedna nad druhou po 7 mm; **Reťazec kót** – kóty od bodu k bodu v jednej rade; **Súradnicové kóty** – od prvého bodu (0 s krúžkom) sa každému bodu napíše vzdialenosť na konci čiary k nemu, príliš blízke hodnoty sa odsunú na zalomených čiarach. Body sa klikajú (roh, stred kružnice, koniec hrany), pravým tlačidlom alebo Enterom sa skončí a kóty idú za myšou: nad alebo pod bodmi vodorovné, vedľa nich zvislé.

**Vlastné hodnoty nad normou** (Nastavenia › Výkresy pre nové výkresy, vlastnosti listu pre každý list): hrúbka viditeľných hrán a tenkých čiar, výška písma, desatinné znamienko (čiarka alebo bodka) a konce kótovacích čiar (plné šípky, otvorené šípky, šikmé čiarky ako v stavebníctve, bodky). „Podľa normy“ necháva hodnotu normy listu.

**Drsnosť, pozície a kusovník.** Značka drsnosti (ISO 1302 / ISO 21920-1) sa postaví kliknutím na hranu plochy; požiadavka (napríklad „Ra 3,2“) sa napíše nad ňu a vo vlastnostiach sa vyberie spôsob: ľubovoľný, s úberom materiálu (vodorovná čiarka) alebo bez úberu (krúžok). **Pozícia** (ISO 6433) je číslo v krúžku s odkazovou čiarou zakončenou bodkou na diele; čísluje sa sama, vo vlastnostiach sa dá zmeniť a ukáže, ktorý diel kusovníka to je. **Kusovník** (ISO 7573) sa zapne na liste (karta Výkres › Kusovník alebo vlastnosti listu) a stojí nad popisovým poľom: pozícia, počet kusov, názov, súbor a materiál každého dielu zostavy, rovnaké diely spočítané, číslované zdola nahor; pri samotnom diele má jeden riadok.

Výkresy sa dajú ovládať aj cez MCP (`new_drawing`, `add_drawing_view`, `add_projected_view`, `set_drawing_view`, `remove_drawing_view`, `set_sheet`, `add_sheet`, `remove_sheet`, `get_drawing`, `export_drawing`, `get_view_geometry`, `add_dimension`, `add_note`, `set_annotation`, `remove_annotation`, `auto_dimension`, `add_symbol`, `add_section_view`, `add_detail_view`, `add_auxiliary_view`, `add_flat_view`, `add_dimension_set`; lomený rez viac bodmi v `cut`, polrez s `half` a otočený rez s `aligned` v `add_section_view`, geometrické tolerancie a základne ako `geometric` a `datum` v `add_symbol`, značky zvarov ako `weld` v `add_symbol`, popis diery cez `add_hole_callout`, kóta skosenia ako `chamfer` v `add_dimension`, čiastočný rez cez `add_broken_out` a `remove_broken_out`, šrafovanie cez `set_hatch` a `hatch_by_material` v `set_sheet`, osi cez `add_centre_line`, `hide_centre` a `show_centres`, orezanie cez `crop_view`, rozložený pohľad cez `explode_view`, vlastnosti cez `set_properties` a `get_properties`, kusovník po svojom cez `set_parts_list`, zvary v pohľadoch cez `add_weld_bead`, DWG cez `export_drawing` s cestou `.dwg`, kreslenie vo výkrese cez `add_drawing_shape`, vysunutý a otočený prierez cez `profile_only` a `revolved` v `add_section_view`, pozície pod sebou cez `stack` v `add_symbol`, kóty z modelu cez `model_dimensions`, šablóny cez `save_template` a `template` v `new_drawing`, hladiny cez `set_layer` a `layer`, `colour`, `line_width` v poznámkach a tvaroch, DXF/DWG na liste cez `add_underlay`, kontrola po zmene modelu cez `check_drawing` a `reattach_annotations`, iná poloha zostavy cez `alternate_position`, podzostavy v kusovníku cez `level` v `set_parts_list`, vlastné tabuľky cez `add_table`, `set_table` a `remove_table`, uloženia ISO 286 cez `fit_display` v `add_dimension` a `fit_table` v `set_sheet`, zmeny cez `add_revision`, `set_revision`, `remove_revision` a značka zmeny ako `revision_mark` v `add_symbol`, súradnicové kóty ako `ordinate_horizontal` a `ordinate_vertical` v `add_dimension`; prerušenia cez `set_drawing_view` s `breaks`, tabuľka dier cez `add_symbol`, vlastné hodnoty listu cez `set_sheet`; rozloženie pečiatky cez `set_sheet` s `title_layout`; osi cez `set_drawing_view` s `centre_lines`; kusovník cez `set_sheet` s `parts_list`).

## Fotorealistický render

**Finálny render** (karta Render) spraví fotorealistický obrázok modelu tak, ako je práve natočený v 3D okne. Počíta sa sledovaním dráh svetla (path tracing), podobne ako v programoch na 3D grafiku: svetlo sa odráža medzi plochami, takže tiene sú mäkké, kov zrkadlí okolie a kúty prirodzene tmavnú.

- Obrázok sa počíta na pozadí a postupne sa čistí; okno medzitým ostáva voľné. **Zastaviť** výpočet preruší, rozrobený obrázok sa dá uložiť.
- **Kvalita** je počet vzoriek na bod: Náhľad (16), Dobrá (64), Vysoká (256), Najlepšia (1024). Viac vzoriek znamená menej šumu a dlhší výpočet.
- **Veľkosť**: ako okno, 1280 × 720, 1920 × 1080 alebo 3840 × 2160.
- **Podlaha s tieňom** položí model na podlahu. **Perspektíva** zobrazí vzdialenejšie veci menšie, ako cez objektív; vypnutá dá rovnobežný pohľad ako v modelovacom okne.
- Vzhľad plôch sa berie z materiálu dielu (karta Materiály): kovy sa lesknú a zrkadlia, plasty sú matnejšie, guma a drevo matné. Farba dielu alebo komponentu ostáva.
- **Uložiť PNG** uloží obrázok.

- **Vyhladiť zrno** odstráni zrno prvých prechodov, takže obrázok je čistý už po niekoľkých desiatkach vzoriek.
- **Svetlá**: fotoštúdio s tromi svetlami postavenými podľa smeru pohľadu, denné svetlo so slnkom, zamračená obloha alebo jedna lampa zboku. K tomu jas, smer, výška hlavného svetla a mäkkosť tieňov.
- **Pozadie**: štúdio, jedna farba, prechod dvoch farieb, obloha so zemou alebo žiadne. Pri farbe ostane na podlahe len tieň; bez pozadia je PNG priehľadné a tieň v ňom ostane.
- **Sklo**, izolačné sklo, plexisklo a polykarbonát sú medzi materiálmi: svetlo cez ne prechádza, láme sa a odráža, hrubšie sklo má silnejší odtieň. V modelovacom okne sú priehľadné.
- V zostave má každý komponent lesk svojho materiálu. Kov s vlastnou farbou sa berie ako natretý.

Obmedzenia: počíta procesor (všetky jadrá), nie grafická karta, takže veľké obrázky vo vysokej kvalite trvajú minúty. Nie sú textúry ani matné sklo a svetlo sústredené sklom (svetelné škvrny) sa nekreslí.

## Knižnica normalizovaných dielov (Toolbox)

Panel **Knižnica** vpravo ponúka normalizované diely na mieru, každý s obrázkom (väčší náhľad je v bubline nad položkou a v dialógu veľkosti), v rozbaľovacích skupinách (klik na nadpis skupinu zbalí alebo rozbalí). Pod nimi je skupina **Moje diely**: vlastné diely a telesá pridáš tlačidlami pod zoznamom, voliteľne do kategórií; sú to kópie súborov v priečinku knižnice v údajoch programu (pravé tlačidlo → Otvoriť priečinok knižnice), dvojklik ich vloží do otvorenej zostavy alebo otvorí. Normalizované diely sú v skupinách:

| Diel | ISO | DIN |
| --- | --- | --- |
| Skrutka so šesťhrannou hlavou, závit po hlavu | 4017 | 933 |
| Skrutka so šesťhrannou hlavou, čiastočný závit | 4014 | 931 |
| Skrutka s valcovou hlavou a vnútorným šesťhranom | 4762 | 912 |
| Skrutka s polguľatou hlavou a vnútorným šesťhranom | 7380 | – |
| Zápustná skrutka s vnútorným šesťhranom | 10642 | 7991 |
| Skrutka s valcovou hlavou a drážkou | 1207 | 84 |
| Nastavovacia skrutka, plochý koniec / hrot | 4026 / 4027 | 913 / 914 |
| Závitová tyč | – | 976 |
| Šesťhranná matica, nízka matica | 4032, 4035 | 934, 439 |
| Poistná matica s polyamidovým krúžkom | 7040 | 985 |
| Podložka plochá, veľká, pružná | 7089, 7093 | 125, 9021, 127 |
| Valcový kolík, pero | 2338, 773 | 7, 6885 |
| Poistný krúžok na hriadeľ / do diery | – | 471 / 472 |
| Guľkové ložisko (rady 60, 62) | 15 | 625 |
| Vkladacie ložisko UC a jednotky UCP, UCF, UCFL, UCT (204 až 210) | – | – |
| Profily: IPE (80–600), IPN (80–400, úkos 14 %), HEA a HEB (100–600), HEM (100–300), UPE, UPN (úkos prírub 8 %), plochá oceľ FL, jäkle za tepla EN 10210, uholník L rovnoramenný a nerovnoramenný, jäkel štvorcový (20–300) a obdĺžnikový (30×20–300×200), rúra; prierezové hodnoty A, G, AL, I, Wel, Wpl, i, It, Wt, Iw, Avz; posúdenie podľa EC3 (trieda, vzper, klopenie, ohyb, šmyk), spoje skrutkami a kútovými zvarmi, čelné dosky (aj na stĺpe, s výstuhami, zvary, tuhosť a zatriedenie spoja), styky nosníkov s príložkami a pätky stĺpov (ohyb v oboch osiach, kotvy v betóne podľa EN 1992-4), spoje ako 3D model a styčníkové plechy podľa EN 1993-1-8 | EN 10365, DIN 1025-1, DIN 1026-1, EN 10056, 10058, 10210, 10219, 10220, EN 1993-1-1, EN 1993-1-8 | |
| Pohony: krokové motory NEMA 17, 23, 34; servomotory s prírubou 40, 60, 80 mm | NEMA ICS 16 (príruba krokových motorov); servomotory podľa bežných prírub výrobcov | moment, otáčky a výkon sú typické hodnoty veľkosti |

Dvojklikom na diel vyberieš rozmer a dĺžku. V zostave sa diel vloží ako komponent, inak sa otvorí ako samostatný diel. Je to obyčajný diel zo skíc a prvkov, takže sa dá otvoriť a upraviť. Súbory dielov sa ukladajú do priečinka `toolbox` vedľa uloženej zostavy, inak do priečinka programu.

**Norma** (ISO alebo DIN) sa vyberá v Nastaveniach na karte s jednotkami. Mení označenie dielu a miestami aj rozmery: šesťhran DIN je pri M10, M12 a M14 o 1 mm širší, matice DIN sú nižšie, zápustná hlava DIN je menšia.

**Profily** (nosníky, jäkle, rúry) vytvoria len skicu prierezu na prednej rovine otvoreného dielu. Vysunutím ju vytiahneš na dĺžku, akú potrebuješ. Prierezy majú zaoblenia podľa normy; ich plocha sedí s tabuľkami výrobcov.

## Potrubia

V knižnici je kapitola **Potrubia**. Dvojklik na diel otvorí výber po poliach: norma → (typ → tlak →) rozmer → stena → konce → dĺžka. Ďalšie pole sa vždy prispôsobí predchádzajúcim, a program si pamätá posledný výber. Diel je obyčajný diel (náčrt + rotácia), s materiálom a vlastnosťami (norma, rozmer, stena, konce, hmotnosť na meter) pre kusovník.

**Rúry** podľa noriem:

| Norma | Rozmery | Steny |
|---|---|---|
| EN 10220 / ISO 4200 (oceľ, EN 10216, EN 10217) | DN 6 – DN 1200, vonkajší priemer radu 1 | rad stien EN 10220, predvolená „normálna“ stena DIN 2448 |
| ASME B36.10M (oceľ) | NPS 1/8 – 48 | schedule 10 – 160, STD, XS, XXS |
| ASME B36.19M (nerez) | NPS 1/8 – 30 | 5S, 10S, 40S, 80S |
| EN ISO 1127 (nerez, EN 10216-5, EN 10217-7) | DN 6 – DN 600 | 1,0 – 12,5 mm, predvolená 2,0 |
| DIN 11850 rad 2 (nerez, potravinárstvo) | DN 10 – DN 150 | 1,5 / 2,0 |
| EN 10255 (závitové, DIN 2440/2441) | DN 6 – DN 150 | L, M, H |
| EN 1057 (meď) | 6 – 267 mm | podľa priemeru |
| EN 12201 / ISO 4427 (PE 100) | 16 – 630 mm | SDR 7,4 – 33 s PN |
| EN ISO 1452 (PVC-U) | 12 – 630 mm | SDR 11 – 41 s PN |

**Tvarovky na tupé zváranie** (ASME B16.9, MSS SP-43, EN 10253-2, EN 10253-4 – rozmery stredov a dĺžok z tabuliek B16.9, steny podľa zvolenej rúry):

- **Kolená** 15°, 30°, 45°, 60°, 90°, 180°; veľký polomer 1,5D (LR, EN typ 3D), malý 1D (SR, EN typ 2D), 3D, 5D. Koleno 45° LR má dĺžku B podľa tabuľky (krátky rovný kúsok na koncoch).
- **T-kusy** rovné a redukované – len odbočky, ktoré B16.9 vyrába, s rozmermi C a M z tabuľky.
- **Redukcie** sústredné a výstredné (plochá strana), dĺžka H podľa tabuľky; menší koniec má stenu rovnakého schedule, pri metrických rúrach svoju bežnú stenu.
- **Dná** (torisférické, blízke elipse 2:1), dĺžka E podľa tabuľky.
- **Lemové nákružky** (stub end) dlhé (ASME B16.9) a krátke (MSS SP-43) s priemerom lemu G a zaoblením.

Každá tvarovka má na všetkých koncoch zvolený úkos. Program pozná aj **pripojovacie miesta** (porty) – stred konca, smer von a rúru – pre budúce trasy potrubia (`piping_list` ich vracia).

**Príruby** (pripojovacie rozmery D, K, otvory, skrutky, hrúbky, krky a tesniace lišty z tabuliek noriem):

| Norma | Typy | Tlaky | Rozmery |
|---|---|---|---|
| EN 1092-1 | 11 s krkom na privarenie, 01 plochá na privarenie, 02 voľná, 05 zaslepovacia, 12 nasúvacia s krkom, 13 závitová s krkom (Rp) | PN 2,5 – PN 400 (typ 11), 01/02/12/13 do PN 40 | DN 10 – DN 3000 podľa PN |
| ASME B16.5 | WN, SO, SW (do NPS 3), THD (NPT), LJ, BL | Class 150 – 2500 | NPS 1/2 – 24 (Class 2500 do NPS 12) |

- **Tesniace plochy:** EN tvar A (rovná), B1 (s lištou, do PN 40), B2 (s lištou, od PN 63), pri type 11 a 05 od PN 10 do PN 160 aj C pero, D drážka, E osadenie, F vybranie, G výstupok a H drážka pre O-krúžok (priemery w, x, y, z a výšky f2, f3, f4 podľa DN); ASME RF (lišta 1,6 mm do Class 300, 6,4 mm vyššie), FF, RTJ – drážka pre krúžok R11 – R79 (priemer, hĺbka, šírka, boky 23°) a vyvýšená časť podľa B16.5.
- **Krk privarovacej príruby** má stenu rúry (EN: stena S z tabuľky alebo iná z EN 10220; ASME: schedule z B36.10M) a zvolený úkos na zváranie; SW príruba má hrdlo s hĺbkou podľa B16.5 a pod ním vŕtanie rúry.
- **Generátor prírub:** norma **Vlastné rozmery** – druh (s krkom, nasúvacia, plochá, zaslepovacia), lišta alebo rovná plocha a všetky rozmery zadané číslom (D, K, počet a priemer otvorov, hrúbka, lišta d1 × f1, rúra, stena, krk N1, dĺžka H, rovný krk H3, vŕtanie). Program odmietne prírubu, ktorá sa nedá vyrobiť (otvory mimo príruby alebo v lište, krk menší ako rúra…).
- Materiál uhlíková alebo nehrdzavejúca oceľ; vlastnosti pre kusovník (norma, typ, tlak, D, K, otvory, skrutky, hrúbka, lišta, závit, krúžok).

**Tesnenia:** ploché EN 1514-1 (pre PN, vnútri skrutiek IBC alebo celoplošné FF s otvormi, hrúbka 1,5 / 2 / 3 mm), ploché ASME B16.21 (IBC, FF, 1,6 / 3,2 mm), krúžkové ASME B16.20 (R, osemhranné alebo oválne, k drážke príruby) a špirálové ASME B16.20 (so strediacim krúžkom CG alebo aj s vnútorným CGI, Class 150 – 2500, vinutie 4,45 mm, krúžky 3 mm). Voľná príruba (typ 02) má vŕtanie podľa DIN 2642, aby prešla cez lem nákružku.

**Svorníky spoja:** počet, závit (M podľa EN, palcový UNC/8UN podľa ASME) a dĺžka – EN: dve príruby, tesnenie, dve matice a presah závitu, zaokrúhlené na 5 mm; ASME: dĺžka z B16.5 pre lištu, pri RTJ dlhšia o vyššie plochy a medzeru krúžku. Diel je jeden svorník so závitom po celej dĺžke, kusovník nesie počet a matice.

**Armatúry** (prírubové, s prírubami podľa EN 1092-1 alebo ASME B16.5 na oboch koncoch): **šúpadlo**, **ventil**, **guľový kohút**, **klapka** (medziprírubová, wafer), **spätná klapka**, **filter Y** a **indukčný prietokomer** (ISO 13359). Stavebná dĺžka podľa **EN 558** (základné rady: šúpadlo 14 krátke / 15 dlhé, ventil, spätná klapka a filter rad 1, guľový kohút rad 27, klapka rad 20; PN 6 – PN 40, DN 15 – DN 600, šúpadlo a klapka do DN 1000) alebo **ASME B16.10** (Class 150 a 300, NPS 1/2 – 24; šúpadlo, ventil, spätná klapka a filter s vlastnými dĺžkami, guľový kohút s krátkou alebo dlhou stavebnou dĺžkou). Telo s vydutím podľa druhu, otvory v oboch prírubách, šúpadlo a ventil s vrchnákom, vretenom a ručným kolesom, guľový kohút s pákou, klapka s krkom a prevodovkou, filter so šikmým hrdlom. Materiál oceľ, nerez alebo liatina; kusovník nesie normu, rad, DN a PN.

**Plastové, závitové a lisovacie tvarovky** (rozmery typické podľa katalógov výrobcov – pred výrobou over u dodávateľa):

| Druh | Norma | Typy | Rozmery |
|---|---|---|---|
| Plastová – PE 100 elektrotvarovky | EN 12201-3, EN 1555-3 | koleno 90° a 45°, T-kus, spojka, redukcia, zátka; s kontaktmi na zváračku | d 20 – 315 |
| Plastová – PVC-U lepené | EN ISO 1452-3 (hĺbka hrdla aspoň 0,5 d + 6) | koleno 90° a 45°, T-kus, spojka, redukcia, zátka | d 16 – 315 |
| Závitová – temperovaná liatina | EN 10242, závity Rp (ISO 7-1) | koleno A1, 45°, T-kus B1, nátrubok M2, redukcia M2 R-L, vsuvka N8, zátka T9, čiapočka T1, šróbenie U1; čierna alebo pozinkovaná | 1/8 – 4 |
| Lisovacia – meď | EN 1254-7 | koleno 90° a 45°, T-kus, spojka, redukcia, zátka; s vydutím pre O-krúžok | 12 – 54 mm |

**Podpery potrubia:** **objímka so závesnou tyčou** (pás okolo rúry, dve pätky so skrutkou, oko a tyč M10 – M24 podľa rúry), **klzná podpera (botka)** – privarené T z plechu (výška 100 / 150 / 200 mm, dĺžka 300 – 500 mm), a **strmeň U podľa DIN 3570** s plochou podložkou. Rozmer podľa rúry ľubovoľnej normy, materiál oceľ, pozinkovaná oceľ alebo nerez.

**Trasy potrubia** (karta Zostava › **Trasa potrubia**): potrubie po bodoch v zostave. Trieda potrubia – norma tvaroviek, rozmer, stena, polomer kolien, úkosy, príruby (typ s krkom alebo plochá, tlak, tesniaca plocha) – a vetvy: hlavná vetva a odbočky, každá s tabuľkou bodov X, Y, Z (mm), vlastným rozmerom a začiatkom a koncom otvoreným, s prírubou alebo dnom.

- **Potrubné mosty:** tlačidlo **Potrubný most** (karta Zostava) postaví oceľový most z portálových rámov: profil HEA, HEB alebo IPE, stĺpy a priečniky vlastnej veľkosti, šírka, výška, jedna až tri úrovne priečnikov s rozostupom, polia najviac dlhé ako zadané pole (rovnomerne rozdelené medzi začiatok a koniec), pozdĺžne nosníky na hornej alebo každej úrovni, krížové stužidlá L 60 × 6 v krajných poliach (v každom podlaží – od terénu po najnižšiu úroveň a medzi úrovňami) a pätné dosky. Stĺpy majú pásnice otočené k priečnikom, priečniky idú medzi pásnicami, vrch hornej úrovne je vo výške mosta. Tlačidlo **Pod trasy** ho dá pod vodorovné úseky trás zostavy vo výške, v ktorej leží väčšina ich dĺžky (nízky úsek od čerpadla ho nestiahne dole): pozdĺž smeru, kam ich vedie najviac (X alebo Z), 500 mm za ich konce, taký široký, ako ležia (300 mm rezerva a miesto na stĺpy), vrch o výšku podpery (100 mm) pod najnižšou rúrou, päty na teréne. Most je z niekoľkých dielov použitých veľakrát (ako trasa), dá sa upraviť alebo odstrániť, kusovník je v dialógu. MCP: `rack_fields`, `pipe_rack` (aj `under_routes`), `pipe_racks`, `remove_rack`.
- **Podpery na moste:** trasa s podperami (trieda potrubia → Podpery) dá na vodorovných úsekoch nad potrubným mostom klznú podperu na každý priečnik, ktorý križuje – takú vysokú, aká je medzera medzi rúrou a vrchom nosníka (výška podpery je teraz voliteľná, v názve „H…“). Za koncami mosta pokračujú podpery podľa rozponu; nosník kúsok za koncom rúry ju drží tiež. Položením alebo zmenou mosta sa trasy s podperami preložia na jeho nosníky, odstránením mosta späť na vlastné podpery (MCP vráti `relaid`). Most dávaný pod trasy má polia najviac také, aký je najkratší rozpon rúr na ňom (3 – 6 m); ak sú nosníky ďalej od seba ako rozpon rúry, Kontrola to ohlási. Plastové, medené a závitové potrubia na moste dostanú na nosníku U-strmeň (DIN 3570), ak na ňom ležia, inak podperu takú vysokú, aká je medzera; Kontrola pri nich počíta s ich kratším rozponom (PE 12 × D, PVC 15 × D, meď).
- **Zariadenia s hrdlami:** Toolbox › Potrubia › Zariadenie – odstredivé čerpadlo EN 733 (32-125 až 125-250), zvislá nádoba, nádrž, rúrkový výmenník tepla, kompresor; hrdlá majú príruby EN 1092-1 typ 11 (PN10–PN40). Trasa začne alebo skončí na hrdle kliknutím naň v dialógu trasy (Vybrať v modeli): bod na čele, ďalší na osi hrdla, DN podľa hrdla, koniec „Hrdlo zariadenia“ – príruba, tesnenie a svorníky sa doplnia samy. P&ID zariadenie spozná aj podľa jeho dielu.
- **Nájsť trasu:** v dialógu trasy stačí zadať (alebo kliknutím na hrdlá vybrať) prvý a posledný bod a stlačiť **Nájsť trasu** – beh si cestu nájde sám po X, Y a Z: z hrdla po jeho osi, okolo zariadení, stien a iných potrubí (polovica DN + 50 mm odstup), nie pod zem, každé koleno ho stojí ako 10 D potrubia a po potrubnom moste ide za polovicu, takže radšej ide po ňom.
- **Pružinové závesy:** v triede potrubia s prevádzkovou teplotou a podperami nastavte *Pružinové závesy* (Kde sa potrubie posúva), druh (premenlivá / konštantná / automaticky), najväčšiu variabilitu (25 %) a od akého posunu (5 mm). Každá podpera dostane zaťaženie z hmotnosti potrubia s médiom, izoláciou a armatúrami a posun pri ohreve; kde sa hýbe, stane sa z nej pružina zvolená ako v tabuľkách výrobcov (veľkosť 000–22, rad S 30 / M 60 / L 120 mm, montážne zaťaženie = prevádzkové + tuhosť × posun) alebo konštantný záves. Karta **Podpery** ukáže celý zoznam pružín na nastavenie pri montáži; aretáciu (travel stop) pri tlakovej skúške treba pred prevádzkou odstrániť.
- **Podpery v izometrii:** každá podpera a pružina má na izometrii značku (H1, H2…) s výškou EL a pri pružine veľkosť (VS 2S, CH 12); ďalší list výkresu je zoznam podpier s polohou, zaťažením, posunom a údajmi pružín na nastavenie.
- **Pevnostná kontrola:** karta Kontrola v dialógu trasy ukáže pre oceľové potrubie napätie od tlaku a hmotnosti na najhoršom poli (a na každom, ktoré nevyhovie) a napätie od dilatácie každého ramena, s dovoleným napätím podľa EN 13480-3 (alebo ASME B31.3) pri prevádzkovej teplote – zelené vyhovuje, červené s radou, čo zmeniť. Je to rýchla kontrola ručnými pravidlami, nie pevnostný výpočet.
- **Zaťaženie hrdiel:** karta Zaťaženie hrdiel v dialógu trasy ukáže silu a moment na každom hrdle, na ktorom trasa končí (aj s ostatnými trasami na ňom); hrdlá čerpadiel porovná s API 610 tab. 5 v percentách – pri prekročení pomôže pružina alebo kotva pri hrdle, prípadne dlhšie rameno.
- **Tlaková skúška:** karta Tlaková skúška v dialógu trasy dá skúšobný tlak (EN 13480-5 alebo ASME B31.3 podľa triedy; bez zadaného výpočtového tlaku z menovitého tlaku prírub), koľko vody treba, odvzdušnenia a vypúšťania, ktoré konce zaslepiť, či podpery unesú potrubie plné vody, aretáciu pružín a čas výdrže. Odvzdušnenia a vypúšťania môžu byť aj s guľovým ventilom.
- **Zváranie a výroba:** v dialógu trasy *Exportovať denník zvarov a výkaz materiálu…* uloží zošit Excelu: výkaz materiálu s počtami, dĺžkami a hmotnosťami a denník zvarov s WPS, skúšaním (koľko zvarov RT/UT určí kategória potrubia podľa PED a EN 13480-5, alebo ASME B31.3, alebo pole triedy *Objemové skúšanie zvarov*), tepelným spracovaním a prázdnymi stĺpcami pre zvárača, dátum a výsledky.
- **Trasovať potrubia:** zadajte riadky „potrubie – z hrdla – do hrdla – trieda ako“ a program ich nájde a položí naraz: najväčšie prvé, vedľa seba po potrubnom moste, okolo zariadení a nikdy cez seba; každé potrubie je potom vlastná trasa (dá sa upraviť v Pipe Route).
- **Káblové žľaby:** v dialógu trasy systém **Cable tray (EN 61537)** – žľab (perforovaný, plný, rebrík, drôtený), šírka, výška bočnice, povrch, veko, podpery (strop / stena / podlaha) a ich rozstup, max. zaplnenie. Do poľa **Cables** sa zadajú káble ako `12x14.5, 6x22, 2x38` (počet x vonkajší priemer v mm); varovania ukážu zaplnenie v % a zaťaženie na podperu. Body trasy sú os dna žľabu; vodorovné otočenie dá rovinný oblúk, stúpanie stúpací oblúk, odbočka T-kus. MCP: `pipe_route` so `spec.system = "tray"`.
- **Plošiny, schodiská a rebríky:** Knižnica → *Plošiny, schodiská a rebríky*: plošina (dĺžka, šírka, rošt / slzičkový plech, rám UPN, výška nôh, zábradlie na každej strane), schodisko (výška do 12 m, svetlá šírka, sklon, medzipodesty – rovno alebo so zvratom, ramená najviac 3 m, schodnica, madlá – stupne podľa EN ISO 14122-3), pevný rebrík (výška, šírka, rozstup priečok, odstup od steny, kôš automaticky nad 3 m) a zábradlie. Plošina môže mať aj výstup (*Way up*: schodisko alebo rebrík na zvolenej strane s otvorom v zábradlí); v zostave sa vloží spolu s ňou a správne umiestni. Pod názvom v dialógu sa ukáže kontrola podľa EN ISO 14122; to isté vráti MCP `piping_part` v poli `checks`.
- **Pevnostný výpočet MKP:** karta **FE Analysis** v dialógu trasy prepočíta potrubie ako 3D rám (poddajné kolená, SIF kolien a T-kusov, väzby podľa typu podpery, pružiny, votknuté hrdlá). Zhrnutie ukáže najväčšie trvalé napätie a rozkmit od dilatácie voči EN 13480-3 / ASME B31.3, najväčšie posuvy a zaťaženie hrdiel. Tabuľka **Nodes** má posuvy a napätia v každom uzle, tabuľka **Restraints** sily a momenty vo väzbách (aj trenie). Kým je karta otvorená, 3D okno ukazuje deformovaný tvar za tepla so zväčšenými posuvmi. Pätky, od ktorých sa rúra odtrhne, sa uvoľnia; trenie na podperách sa nastavuje v triede (*Friction at supports*), rovnako vietor (*Wind*, *Wind from*) ako občasné zaťaženie. Pri pružinách je uvedené zaťaženie za tepla a za studena a rozptyl. MCP: `route_fem`.
- **Vzduchotechnika:** v dialógu trasy systém **HVAC duct (EN 1505 / EN 1506)**: tvar (kruhové / štvorhranné), rozmer, materiál, prietok vzduchu, koncové prvky (podľa potrubia difúzor, ventil alebo mriežka, prípadne záslepky), klapky na odbočkách, najväčšia rýchlosť a závesy. Veľkosť vetvy sa zadáva v poli Size ako `200` alebo `400x200`. Varovania ukážu prietok, rýchlosť a trenie každej vetvy, tlakovú stratu k najvzdialenejšej vyústke a čo má dať ventilátor. **Outlet airflows** (`2:300, 3:450`) dá vyústkam vlastný prietok, **Silencer at the start** pridá tlmič hluku za ventilátor; štvorhranná odbočka má štvorhranný T-kus. MCP: `pipe_route` so `spec.system = "duct"` (a `spec.flows`).
- **Zoznam káblov:** tlačidlo **Cables** (karta Zostava): káble od komponentu ku komponentu (alebo `x y z`), vedené po káblových žľaboch zostavy najkratšou cestou. Ukáže dĺžky (žľaby, zvody, rezerva, +5 %), zaplnenie a zaťaženie každého úseku žľabu a cestu vybraného kábla v 3D; export do Excelu. MCP: `cable_schedule`.
- **P&ID celej prevádzky:** technologická schéma ako od projektanta – zariadenia podľa toku, pravouhlé potrubia s kolektormi a oblúčikmi pri krížení, nádrže s kužeľovými dnami, izoláciou a CIP hlavicou, miešače s duplikátorom, 3 miešadlami a tenzometrami, autocisterna, prístroje na zariadeniach, ON/OFF ventily.
- **Rozvádzače:** skriňa s montážnym panelom, DIN lišty, žľaby, ističe, stykače, PLC, moduly inovaea a svorky rozmiestnené automaticky; kusovník a export pre plan32.
- **Kolízie:** trasy, VZT, žľaby, mosty, plošiny, rozvádzače a zariadenia, ktoré do seba zasahujú alebo nemajú potrebný odstup.
- **Hydraulika:** rúrky EN 10305-4, šróbenia 24° ISO 8434-1 L/S, hadice EN 853/856, trasy z rúrok a šróbení, rýchlosti a tlakové straty oleja.
- **Výkres dispozície:** pôdorys a pohľad celej prevádzky na rastri, trasy v skutočnej šírke s popisom a výškou, v mierke.
- **Kolízie:** vôľa meraná medzi povrchmi (nie obalmi), dotyky vynechané.
- **Hydraulika:** agregát (nádrž, motor, čerpadlo, blok s rozvádzačmi), rúrky EN 10305-4 so zverným spojom 24° alebo ohýbané s tabuľkou ohybov, hadice, schéma ISO 1219 zo zostavy.
- **Rozvádzače:** skriňa, lišty, kanály, prístroje; vodiče kanálmi so zaplnením, výkres v mierke s kótami, zoznam vodičov, svorkovnice, export pre plan32.
- **Lineárny pohyb:** koľajnice, vozíky, guľôčkové skrutky, matice, ložiskové jednotky; celá lineárna os jedným príkazom s výpočtom životnosti, otáčok a vzpery.
- **Motion:** model pohonu s otáčkami, momentmi, silami a stratami, kontrola motora a prevodovky, kinematická schéma so značkami.
- **Zbernica signálov:** signály stroja pre PLC zo snímačov, pohonov a robotov, adresy pre SIMATIC, CODESYS, Modbus TCP, OPC UA a ctrl32, export a import TIA Portal, PLCopen XML, ctrl32, plan32.
- **Ozubenia:** čelné, šikmé, vnútorné a kužeľové (priame aj špirálové) kolesá, šnek a šnekové koleso, hrebene a planétové sady rezané ako odvaľovacou frézou (presná evolventa, päta od nástroja, posunutie profilu, vôľa), výpočet dvojice a pevnosť podľa ISO 6336, kolesá v zábere ako zostava, DXF na rezanie, tabuľka ozubenia na výkres. Teleso podľa noriem: drážka pre pero DIN 6885, drážkovanie ISO 14 a DIN 5480, plôšky D, štvorhran, šesťhran, náboje, stavacia skrutka, zrazenia, disk s odľahčovacími otvormi, smer vytiahnutia.
- **G-kód:** program CNC (LinuxCNC / ISO, Fanuc, Marlin) na osiach stroja v zostave – plánovaný s rýchlosťou, zrýchlením a ryvom osí, prehrávaný a krokovaný po riadkoch s dráhou nástroja; prekročenie zdvihu, sily osí, kolízie, video.
- **Virtuálny pohon:** servopohon tak, ako ho vidí PLC - CiA 402 (CANopen, EtherCAT) a PROFIdrive: stavový automat, slová, režimy, poruchy; hýbe osou v zostave.
- **Virtuálne uvedenie do prevádzky:** stroj ako server Modbus TCP pre skutočné PLC - PLC číta snímače (z geometrie, ako osi stoja) a stav pohonov, zapisuje riadiace slová a žiadané hodnoty na adresy zbernice signálov a osi v zostave sa hýbu v reálnom čase. Rovnaké signály ponúka aj server **OPC UA** (`opc.tcp://…:4840`, uzly `ns=2;s=ctrl3D.<meno>`): bez zabezpečenia aj šifrovane (Basic256Sha256, Aes128_Sha256_RsaOaep, Aes256_Sha256_RsaPss; Sign a SignAndEncrypt), vlastný certifikát servera, dôveryhodné certifikáty klientov, anonymné prihlásenie alebo meno a heslo. Tlačidlo **Projekt PLC ctrl32...** vytvorí projekt ctrl32, ktorý je PLC tohto stroja (všetky signály cez Modbus TCP, úvodný program pre pohony, webová obrazovka) – runtime ctrl32 ním hneď riadi stroj v ctrl3D.
- **Program robota:** dráhy kliknuté na modeli (po hranách, nástroj kolmo na plochu, v kúte po osi kúta, optimalizácia natočenia), PTP, LIN, CIRC so zaoblením, uchopenie a prenos dielu, externé osi (lineárna dráha pod robotom, otočný stôl a polohovadlo obrobku, synchronizované s robotom), dráha bez kolízií (plánovač okolo všetkého v bunke s bezpečným odstupom), viac nástrojov a pracovných systémov (každý pohyb svoj), správy, pauzy, čakanie na vstup a volanie podprogramov, dopravníky s koncovým snímačom, podávačom a odvozom, položenie dielu a návrat domov, simulované 2D a 3D kamery (obraz, hĺbka, mračno bodov, nájdené diely), kalibrácia nástroja zo 4 bodov a pracovného systému z 3 bodov, kontrola dosahu, limitov a singularít, export do KUKA KRL, ABB RAPID, FANUC TP, URScript, Yaskawa INFORM, Stäubli VAL3, Kawasaki AS, Denso PacScript, Epson SPEL+, Comau PDL2, Nachi, Mitsubishi MELFA, Doosan DRL a G-kódu, jednoduchá gravitácia (pustený diel padne na to, čo je pod ním), konfigurácia ramena pri cieli (KUKA S/T, ABB cfx, FANUC config), karteziánske ciele v pracovnom rámci, ktoré idú s rámcom, dráha z celej hrany jedným klikom alebo z CSV, vŕtanie a nitovanie v otvoroch modelu, oblúky na úsečky a delenie dlhých programov pri zápise, mapa kolízií, čas cyklu po krokoch, obrábanie a 3D tlač robotom z G-kódu, zváranie s rozkyvom, simulácia lakovania s hrúbkou vrstvy, chápadlá s pohyblivými prstami a posuvy na nástroji, živé spojenie so skutočným riadením (KUKA RSI, ABB EGM, FANUC Stream Motion, UR).
- **ROS:** import URDF/xacro (meshe STL a COLLADA), export zostavy ako balíka ROS 2 (URDF, meshe, launch pre RViz), živé prepojenie cez rosbridge: /joint_states dnu aj von, trajektória do regulátora.
- **Roboty:** 79 robotov: KUKA, ABB, FANUC, Universal Robots, Yaskawa, Stäubli a Kawasaki z ROS-Industrial, k tomu 6 delta robotov (IRB 360, M-1iA, M-3iA, KR DELTA, MPP3H) s paralelnou kinematikou, vloženie dvojklikom, jog po osiach aj v X Y Z A B C (inverzná kinematika), polohy do pohybovej štúdie a videa.
- **Pohybová štúdia a video:** kĺby poháňané pohonom alebo polohami, časová os, kolízie v pohybe, export MP4/AVI/PNG s hodnotami v obraze, rastúci kotúč navíjačky, bežiaci pás so značkami, stavy snímačov v obraze.
- **Pohybový profil:** dimenzovanie pohonu v čase - lichobežník alebo S-krivka, zotrvačnosti prepočítané na motor, špičkový a RMS moment, brzdná energia, navíjačka s rastúcim priemerom a taperom ťahu, grafy.
- **Snímače:** indukčné, kapacitné, polohové spínače, optické, na valce, enkodéry z Knižnice; spínanie z geometrie zostavy podľa materiálu cieľa, kontrola koncových spínačov a referenčného snímača osi (brzdná dráha, rezerva do konca), signály pre PLC.
- **P&ID:** tlačidlo **P&ID** (karta Zostava) urobí z trás zostavy technologickú schému a otvorí ju ako výkres (`<zostava> - PID.ctrl3ddrw`): každá trasa je čiara bez mierky, hlavná vetva vodorovne, odbočky kolmo tam, kde sedí ich T-kus, a na nich v poradí, v akom ležia na potrubí, armatúry (značky podľa ISO 10628-2), prístroje v krúžkoch podľa ISO 14617 / ISA-5.1 s označením TI / PI / FE od 101, redukcie, kompenzátory, odvzdušnenia a odvodnenia, konce (príruba, dno, pokračuje), smer prúdenia a označenie potrubia (rozmer-číslo-trieda, -I izolované). Kde sa potrubie končí pri zariadení zostavy (komponent, ktorý nie je z trasy ani z mosta a jeho obrys obsahuje otvorený koniec vetvy), nakreslí sa jeho značka s menom: čerpadlo, nádrž / nádoba, výmenník tepla, kompresor, filter – druh podľa mena komponentu v ktoromkoľvek jazyku programu (napr. „Čerpadlo P-1“, „Tank T-1“), inak všeobecné zariadenie. Každé zariadenie sa nakreslí raz – pri prvom potrubí, ktoré doň vedie; ďalšie potrubia končia odkazom „from / to <zariadenie> (at <potrubie>)“. Zoznam potrubí má stĺpce **From** a **To** so zariadeniami na koncoch. Trasy idú pod seba na listy A3 s legendou, posledný list je zoznam potrubí. Exportuje sa ako každý výkres (PDF, SVG, DXF). MCP: `route_pid`.
- **Upraviteľné P&ID:** po stlačení P&ID sa dajú pridať prístroje (napr. FT-101 na potrubí, FIC-101 v DCS), regulačné ventily (FV-101, FC/FO), signálne čiary regulačných slučiek, poznámky na list a posunúť potrubie na liste; všetko sa uloží so zostavou a pri ďalšom vytvorení P&ID sa nakreslí znova.
- **Export PCF a zoznam potrubí:** tlačidlo **Export PCF…** uloží trasu ako **Piping Component File** (PCF) – textový formát, ktorý čítajú Isogen a iné programy na izometrie, pevnostné výpočty a ohýbačky: každý diel s koncovými bodmi (východ = X, sever = −Z, hore = Y, mm), stredmi a odbočkami, ohyby s uhlom a polomerom, SKEY podľa knižnice Isogen (ELBW, TEBW, RCBW, KABW, FLWN/FLSO/FLBL, VTFL/VGFL/VBFL/VYFL/CKFL/FYFL, WTBW/SKSW/THSC, EXBW, 01HG, IDSC, IIFL). V triede potrubia **Médium** (voda, vykurovacia, chladená, para, kondenzát, stlačený vzduch, plyn, olej, iné); **Kopírovať zoznam potrubí** dá do schránky zoznam všetkých trás zostavy (číslo potrubia = názov trasy, rozmery, trieda, médium, tlak, teplota, izolácia, metre rúr, zvary). MCP: `export_pcf`, `route_line_list`.
- **Prístroje:** stĺpec **Prístroj** v tabuľke bodov – **teplomer** (ručičkový D100 v jímke G 1/2, jímka siaha 10 mm pred os rúry) alebo **tlakomer** (D100 s ventilom) na thredolete DN 15, na vodorovnej rúre hore, na zvislej z boku; v stĺpci Armatúra aj **indukčný prietokomer** medzi prírubami (stavebná dĺžka ISO 13359). Na izometrii bublina TI / PI na odkaze a prietokomer ako obdĺžnik FE. Prístroje sú aj v knižnici.
- **Hrúbka steny z tlaku:** v triede potrubia **Výpočtový tlak** (1 – 160 bar), **Výpočtová norma** (EN 13480-3 alebo ASME B31.3) a **Prídavok na koróziu**. Pre každú veľkosť rúry na trase program spočíta potrebnú stenu pri prevádzkovej teplote – EN 13480-3: e = p·Do / (2·f·z + p), f = min(ReH,t / 1,5; Rm / 2,4) pre P235GH a Rp1,0,t / 1,5 pre 1.4301; ASME B31.3: t = P·D / (2(S·E·W + P·Y)) s napätiami A106 B a TP304 z tabuľky A-1 – pripočíta prídavok (a hĺbku závitu pri závitových rúrach) a 12,5 % mínusovú toleranciu. Karta **Kontrola** ukáže, či stena stačí, a navrhne najtenšiu vyhovujúcu; tlačidlo **Použiť potrebnú stenu** ju nastaví. Skontroluje aj stupeň prírub (PN, Class pri 38 °C) a plastové rúry podľa SDR so znížením tlaku s teplotou. Ide o bezšvové rúry (z = E = 1); výsledok je pomôcka, nie náhrada pevnostného výpočtu. MCP: `route_check` vráti `walls`.
- **Kontrola trasy:** po položení trasy program skontroluje **kolízie** jej komponentov s ostatnými komponentmi zostavy (aj inými trasami), ukáže ich červeno a vypíše, do čoho narazila. Karta **Kontrola** v dialógu hlási vodorovné úseky, ktoré neklesajú o **spád** triedy (0,2 – 2 %), a **vrcholy bez odvzdušnenia a dolné body bez vypúšťania**. Tlačidlo **Použiť spád** dá vodorovným úsekom vetvy spád v smere vetvy (body za nimi klesnú s nimi). Voľba **Odvzdušnenie a vypúšťanie › Pridať** dá na oceľovú trasu v každom vrchole thredolet DN 15 hore so zátkou a v každom dolnom bode dole. MCP: `route_check` (kolízie a upozornenia).
- **Dilatácia a uloženie:** v tabuľke bodov stĺpec **Uloženie** – **pevný bod** (botka privarená k rúre objímkami, platňa so 4 otvormi), **vedenie** (botka s dorazmi po stranách) alebo **kompenzátor** (axiálny vlnovcový s privarovacími koncami, zdvih ±15 – 30 mm, v kusovníku tuhosť a účinná plocha). V triede potrubia **Prevádzková teplota** – karta **Dilatácia** v dialógu (a MCP `route_expansion`) spočíta predĺženie od 10 °C (oceľ 12·10⁻⁶/K, nerez 16,5, meď 17, PVC 80, PE 200) medzi pevnými bodmi (pevné body a prírubové konce pripojené k zariadeniu): pri každom ramene potrebnú dĺžku bočného ramena metódou vedeného nosníka L = √(3 E D ΔL / S) a či ju má, rovný úsek medzi pevnými bodmi bez kompenzácie (navrhne U-kompenzátor s ramenami L/2 alebo kompenzátor), zdvih kompenzátora (vedenia 4 D a 14 D od neho) a voľné konce. Chyby sú červené.
- **Izolácia:** v triede potrubia **Izolácia** (minerálna vlna, kaučuk, PUR pena), **Prevádzka** – kúrenie a teplá voda do 90 °C (pravidlo GEG: do vnútorného priemeru 22 mm 20 mm, do 35 mm 30 mm, do 100 mm ako vnútorný priemer, nad tým 100 mm), horúce do 180 °C (1,5 ×), para (2 ×, najviac 200 mm), chladená voda (kaučuk 13 – 32 mm) – alebo pevná hrúbka, a **Oplechovanie** (hliník, pozinkovaný, nerez). Izolácia sa položí ako diely pozdĺž osi vetiev aj cez kolená, s medzerou pri prírubách na svorníky a pri armatúrach; odbočka začína na izolácii hlavnej rúry. V kusovníku je izolácia v metroch a oplechovanie v m². Izolácia je na modeli priesvitná (nepriehľadnosť 40 %), takže rúry pod ňou vidno; skryješ ju ako ostatné komponenty (Skryť / Zobraziť). Nepriehľadnosť (5 – 100 %) nastavíš ľubovoľnému dielu v dialógu **Materiál a farba** – hodí sa na kryty a ochranné plechy; ukladá sa do súboru a MCP `set_appearance` berie `opacity`.
- **Odbočky bez T-kusu:** v triede potrubia voľba **Odbočky** – T-kusy, **weldolety na hlavnej rúre** alebo **vsadené (stub-in)**. Menšia odbočka potom nedostane T-kus: hlavná rúra ostane celá a dostane **otvor** (vnútorný priemer odbočky, rúra s otvormi je samostatný diel „… (1 hole A1B2)“), weldolet sedí sedlom na rúre a odbočka začína na jeho konci, vsadená odbočka začína na povrchu hlavnej rúry a je k nej privarená. Rovnako veľká odbočka ostáva na T-kuse. V knižnici sú **navarovacie hrdlá podľa MSS SP-97**: weldolet (na tupo), sockolet a thredolet (3000, do NPS 2), s výškou podľa rozmeru odbočky.
- **Ohýbané rúry:** v triede potrubia voľba **Ohyby** – privarené kolená, alebo **ohýbaná rúra s polomerom 3 D či 5 D** (D = vonkajší priemer). Rúra potom ide cez zlomy jedným kusom až po najbližšiu tvarovku, prírubu, armatúru alebo montážny zvar; v zozname rezov je jej **rozvinutá dĺžka** („(bent)“), v dialógu karta **Ohýbanie** a na výkrese segmentov hárok s tabuľkou pre ohýbačku **Y – B – C** (posuv priamej časti, pootočenie rúry k rovine ďalšieho ohybu, uhol ohybu). Krátke rovné časti, ktoré nestačia na dva ohyby, program ohlási. V knižnici je ohýbaná rúra aj samostatne (cesta bodmi a polomer).
- **Rýchlosť:** svorníky jedného spoja sú v trase jeden ľahký diel aj s maticami (bez modelovaného závitu); kusovník ich počíta po kusoch. Trasa so 60 prírubovými spojmi: 297 komponentov namiesto 703, 0,54 mil. trojuholníkov namiesto 5,1 mil., položenie 0,5 s namiesto 3,7 s. Jednotlivý svorník v knižnici má závit ďalej.
- **Systém potrubia:** okrem ocele zváranej na tupo aj **PE 100 elektrotvarovky**, **PVC-U lepené**, **závitová oceľová rúrka EN 10255 s tvarovkami EN 10242** (pozinkovaná alebo čierna) a **meď EN 1057 s lisovacími tvarovkami EN 1254-7**. Trieda potrubia sa vtedy pýta len rozmer a stenu (SDR). Rúry sa režú po dno hrdiel; zlomy sú kolená 90° alebo 45° (iný uhol program odmietne), odbočka je T-kus (menšia odbočka: krátka rúrka a redukcia), pokračovanie v inom rozmere redukcia, koniec zátka, montážny spoj spojka (nátrubok), prírubový spoj na závitovej trase šróbenie. Spoje sú v zozname zvarov ako EF (elektrotvarovka), SC (lepený), TH (závit) alebo PR (lisovaný). Podpery sú objímky s rozpätím podľa materiálu (PE 12 d, PVC 15 d, meď 1,25 – 3,5 m).
- **Úpravy v 3D:** počas výberu v modeli sa bod trasy dá **potiahnuť** (na hranu, roh alebo plochu, inak v rovine obrazovky), **Ctrl + klik** na úsek vloží bod, **Shift + klik** na bod ho odstráni. Spôsob dopĺňania zlomov: **po osiach X, Y, Z**, **so zlomami 45°** (najprv po osi, zvyšok pod 45°) alebo **rovno do bodu**.
- **Prírubový spoj kdekoľvek:** v tabuľke bodov stĺpec Prírubový spoj – v tom bode (na rovnom úseku) sú dve príruby proti sebe, tesnenie a svorníky v každom otvore; rúry sa skrátia o krky a tesnenie. V kusovníku sú aj matice (2 na svorník; ISO 4032, ASME 2H).
- **Armatúry v trase:** stĺpec Armatúra v tabuľke bodov (žiadna, šúpadlo, ventil, guľový kohút, klapka, spätná klapka, filter Y) – v tom bode (na rovnom úseku) je armatúra so stredom v bode, vreteno hore (pri zvislej rúre do boku), dve protipríruby, dve tesnenia a svorníky na každej strane; medziprírubová klapka má jednu sadu dlhých svorníkov cez obe príruby. Armatúra má tlak a rozmer triedy potrubia; ak taká neexistuje (napr. PN 100), program to povie. Na izometrii je značka armatúry podľa ISO 6412-2 (dva trojuholníky, vreteno, plná pri spätnej klapke).
- **Podpery automaticky:** v triede potrubia voľba **Podpery** (žiadne, objímky, botky, strmene U) a **Rozpätie podpier** – podľa rúry (najväčšie rozpätie oceľovej rúry s vodou podľa ASME B31.1 tab. 121.5: DN 25 2,1 m, DN 50 3,0 m, DN 100 4,3 m, DN 200 5,8 m, DN 300 7,0 m, DN 600 9,8 m, medzi nimi pomerne) alebo pevne 1,5 – 6 m. Každý rovný úsek dostane toľko podpier, aby medzi nimi nebolo viac ako rozpätie, rozložené rovnomerne a posunuté mimo tvaroviek, prírub a armatúr; zvislé úseky držia objímky. Podpery sú v kusovníku a na izometrii (značka pod čiarou, objímka nad ňou).
- **Redukcie:** vetva, ktorá pokračuje rovno z otvoreného konca inej vetvy (tlačidlo Pokračovať vetvou), má svoj rozmer – medzi ne sa dá sústredná redukcia (zúženie aj rozšírenie); rovnaký rozmer sa len zvarí.
- Body sa dajú **vybrať priamo v modeli** (tlačidlo Vybrať v modeli): klik na roh dá roh, na kruhovú hranu jej stred (napr. stred príruby alebo otvoru), na inú hranu najbližší bod, na plochu bod pod kurzorom; Enter alebo Esc vráti dialóg. Pri voľbe **Po osiach X, Y, Z** program sám pridá zlomy, aby rúry išli rovno po osiach. Trasa sa počas zadávania kreslí oranžovou čiarou s číslami bodov.
- Program narežie **rúry na dĺžku**, do každého zlomu dá **koleno** (ľubovoľný uhol – koleno odrezané z 90°, napr. „Elbow 30° LR“), kde odbočka začína na rovnom úseku inej vetvy, dá **T-kus** (rovný alebo redukovaný podľa rozmeru odbočky; odbočka musí byť kolmá), na koncoch **príruby** (s krkom: rúra začína za krkom; plochá: rúra vojde do príruby) alebo **dná**.
- Pri zadávaní hneď ukáže počet dielov, metre rúr a **zvary**, **kusovník** (každý diel a počet, rúry podľa rozmeru s celkovou dĺžkou) a **zoznam rezov** (dĺžky od najdlhšej s počtom); tlačidlo Kopírovať zoznamy ich dá do schránky (tabuľka pre Excel).
- Čo sa nedá urobiť, povie (úsek kratší, ako potrebujú tvarovky, otočenie späť, šikmá odbočka, rozmer bez T-kusu).
- Diely sa uložia do priečinka `toolbox` vedľa zostavy (každý raz) a vložia ako pevné komponenty „Trasa1: …“. Definícia trasy ostáva v zostave: dialóg ju znova otvorí, po zmene ju položí nanovo (staré diely trasy nahradí) alebo ju odstráni. Všetko sa dá vrátiť (Späť).

**Izometria trasy** (tlačidlo **Položiť a nakresliť izometriu** v dialógu trasy): výkres A3 vedľa zostavy („Zostava - Trasa1 isometric.ctrl3ddrw“) s jednočiarovou izometriou podľa ISO 6412-2, nie v mierke (dlhé úseky skrátené, aby krátke ostali čitateľné), v tom istom pohľade ako izometria v programe: rúry hrubou čiarou, príruby a dná na koncoch, **zvary** ako bodky očíslované W1, W2…, každý rovný úsek **okótovaný** medzi zlommi a odbočkami (osové rozmery), **čísla položiek** v krúžkoch podľa kusovníka, súradnice koncov, os X/Y/Z, trieda potrubia a počet zvarov; vpravo **kusovník** a **zoznam rezov**. Je to obyčajný výkres – dá sa upraviť, vytlačiť a exportovať (PDF, DXF, SVG).

**Segmenty (spools) a zoznam zvarov** (tlačidlo **Položiť a nakresliť segmenty**): trasa sa rozdelí na segmenty – diely zvarené v dielni (rúry, tvarovky, príruby), oddelené na prírubových spojoch, armatúrach a **montážnych zvaroch** (stĺpec Montážny zvar v tabuľke bodov: rúra sa v tom bode rozdelí a zvarí až na stavbe). Výkres „Zostava - Trasa1 spools.ctrl3ddrw“ má hárok celej trasy, **zoznam zvarov** (číslo W ako na izometrii, segment, dielňa / montáž, tupý BW alebo kútový FW pri plochej prírube, rúra, ktoré diely spája) a hárok pre každý segment: trasa tenko, segment hrubo, jeho zvary, čísla položiek, kusovník a zoznam rezov. Montážny zvar je na izometrii krúžok „W10 F“.

**Prúdenie v potrubí** (karta Zostava › **Prúdenie v potrubí**): rýchlosť a tlaková strata vody (0 – 100 °C), vzduchu (ideálny plyn, viskozita podľa Sutherlanda) alebo sýtej / prehriatej pary (1 – 40 bar abs) – Darcy-Weisbach so súčiniteľom trenia podľa Colebrooka (laminárne 64/Re), drsnosť podľa materiálu rúry (oceľ 0,045 mm, nerez 0,015, plast 0,007, meď 0,0015). Zadáva sa prietok (m³/h alebo kg/h), teplota, tlak, rúra (norma a rozmer, alebo vlastný priemer), dĺžka a súčet stratových súčiniteľov K. Tabuľka všetkých rozmerov normy s rýchlosťou a stratou na 100 m; najmenší rozmer v bežnej rýchlosti (voda 2 m/s, vzduch 20 m/s, para 30 m/s) je tučne, dvojklik ho vyberie. Pri voľbe **trasy** zostavy spočíta každú vetvu: dĺžku po osi, K jej kolien (podľa uhla a polomeru), T-kusov, redukcií a armatúr (šúpadlo 0,15, guľový kohút 0,05, klapka 0,6, ventil 6, spätná klapka 2, filter 2,5; vstup do odbočky 1,0) a tlakovú stratu. Upozorní na prekročenú rýchlosť, prechodové prúdenie a plyn, ktorý stratí viac ako desatinu tlaku. MCP: `pipe_flow`, `route_flow`.

**Čerpadlo a pracovný bod** (v dialógu Prúdenie v potrubí voľba **S čerpadlom**): krivka čerpadla z troch bodov katalógového listu (výtlak pri nulovom prietoku, menovitý bod, najväčší prietok – parabola) a krivka potrubia (statická výška + straty jednej rúry alebo hlavnej vetvy zvolenej trasy) v grafe; **pracovný bod** je ich priesečník. **NPSH k dispozícii** z tlaku v sacej nádrži, výšky hladiny nad čerpadlom, straty v saní (rastie s prietokom na druhú) a tlaku nasýtených pár vody pri teplote (Antoine) proti **potrebnému NPSH** (z menovitého bodu); upozorní na kavitáciu, prevádzku ďaleko od menovitého bodu a čerpadlo, ktoré nedosiahne statickú výšku. MCP: `pump_point`.

**Konce rúr (úkosy na zváranie):** rovný rez; V úkos 30° s otupením 1 mm podľa EN ISO 9692-1 (do 3 mm steny len zarovnaný); úkos 37,5° s otupením 1,6 mm podľa ASME B16.25 (nad 22 mm zložený: 37,5° do 19 mm od vnútra, potom 10°); J úkos (U drážka, polomer 3/6 mm, bok 10°); kužeľový rúrkový závit R podľa ISO 7-1 na závitových rúrach (skutočná skrutkovica).

**Závity** sú skutočná skrutkovica: prvok **Závit** vyreže do valca závitovú drážku s profilom ISO (stúpanie hrubého radu, hĺbka podľa profilu). Majú ho skrutky aj matice z knižnice. Na vlastnom diele sa pridá tlačidlom **Závit** na karte Prvky: v skici nakresli kružnicu na osi čapu alebo otvoru (na jej veľkosti nezáleží), v dialógu vyber rozmer M3 až M24 alebo zadaj vlastný priemer a stúpanie, dĺžku, a či ide o závit v otvore. V dialógu **Diera** voľba **Závit (závitová diera)** vyvŕta dieru na priemer pre závitník a vyreže do nej závit; priemer je vtedy menovitý rozmer závitu (8 pre M8).

**Guľkové ložisko** má vnútorný a vonkajší krúžok s obežnými dráhami, guľôčky a klietku. **Ložiskové jednotky** majú liatinové teleso s guľovým sedlom a vložené ložisko UC so širokým vnútorným krúžkom; hriadeľ ide v smere osi Z, pätka alebo príruba leží tak, ako sa priskrutkuje.

Odkiaľ sú rozmery:

- Porovnané s verejnými tabuľkami noriem a katalógov: ISO 4762, 4017, 4032, 4035, 7040, 7089, 7380, 10642, DIN 912, 933, 934, 985, 7991, 127 B, DIN 471 a 472, perá DIN 6885, rady ložísk 60 a 62 vrátane priemeru a počtu guľôčok (katalóg GMN), IPE, rozmery UCF a UCFL (katalóg FYH), UCP 204 až 210, UCT 204 až 210. Veľké podložky ISO 7093 / DIN 9021 len po M10, ISO 1207 len pre M10.
- Overené cez plochu prierezu oproti tabuľkám: IPE, HEA, HEB, UPE, UPN 50 až 240, uholník rovnoramenný aj nerovnoramenný (30 × 20 × 3 až 150 × 100 × 10), jäkel 40 × 40 × 3, rúra 48,3 × 3,2.
- Písané z pamäti, bez porovnania: ISO 4014 (najkratšia dĺžka s čiastočným závitom), ISO 1207 pod M10, nastavovacie skrutky ISO 4026 a 4027 / DIN 913 a 914, veľké podložky nad M10, kolíky. Pred výrobou ich over podľa normy.
- Kde sa katalógy líšia: UCT 208 má šírku drážky 16 mm podľa FYH, NSK a NTN uvádzajú 18 mm; UCP 209 má výšku 106 mm, SNR uvádza 108 mm.

Obmedzenia: tvar telies jednotiek je zjednodušený (sedia pripojovacie rozmery, nie odliatok do detailu), ložisko UC nemá poistné skrutky ani tesnenia. Guľôčky ložísk radov 60 a 62 a vložiek UC 204 až 206 sú podľa katalógu; pri UC 207 až 210 sú odvodené z rozmerov ložiska. Pružná podložka je nakreslená rovná. Závit končí bez výbehu a rezanie dlhého závitu trvá jadru niekoľko sekúnd. Palcové (ANSI) diely, UPN a nerovnoramenné uholníky zatiaľ nie sú.

## Nastavenia

**Nástroje > Nastavenia** otvorí okno s ponukou sekcií vľavo:

- **Zobrazenie**: kvalita zobrazenia, vyhladzovanie hrán, skrývanie základných rovín po prvej skici.
- **Vzhľad**: farebná schéma. Dve čiernobiele (svetlá, tmavá) a štyri s jednou zvýrazňujúcou farbou (Grafit, Oceľ, Polnoc, Piesok). Ikony sú jednofarebné vo všetkých.
- **Jazyk**: angličtina, slovenčina, čeština, nemčina, poľština, maďarčina, francúzština, španielčina, taliančina, alebo podľa systému (kde systémový jazyk nie je preložený, použije sa angličtina). Zmena sa prejaví po opätovnom spustení.
- **Jednotky**: milimetre alebo palce. Mení sa len zobrazovanie a zadávanie dĺžok; súbory ostávajú v milimetroch, uhly v stupňoch, hmotnosť v gramoch a kilogramoch.
- **Skica**: prichytávanie na mriežku; prvá kóta v novom diele prispôsobí skicu a zobrazí ju na celé okno.
- **Myš**: ktoré tlačidlo a kláves otáča, posúva a približuje pohľad, rýchlosť otáčania, krok a smer kolieska, približovanie ku kurzoru.
- **Klávesové skratky**: skratka každého príkazu sa dá zmeniť, vymazať alebo vrátiť na predvolenú. Nástroje skice majú jednopísmenové skratky (L čiara, R obdĺžnik, C kružnica, A oblúk, T orezať, D kóta).

### Malý panel pri kliknutí

Po kliknutí v 3D okne sa pri kurzore objaví malý panel s príkazmi, ktoré sa hodia k tomu, na čo sa kliklo: pri ploche Skica, Diera, Škrupina, Úkos, Referenčná rovina a Merať; pri hranách Zaoblenie, Skosenie a Merať; v skici väzby a nástroje podľa vybraných entít; v zostave väzby, posun, otočenie a skrytie komponentu. Vypnúť sa dá v Nastaveniach > Zobrazenie.

### Preklady

Základným jazykom programu je angličtina: tak sú texty napísané v zdrojovom kóde. Každý ďalší jazyk vrátane slovenčiny je tabuľka `app/resources/i18n/<kód>.json`, ktorá každému anglickému textu priradí preklad. `python3 tools/i18n.py check` ukáže, čo v ktorej tabuľke chýba; v CI musia byť všetky tabuľky úplné. Text, ktorý tabuľke chýba, sa zobrazí po anglicky.

## MCP: ovládanie cez AI agenta

`ctrl3d-cli mcp` spustí server Model Context Protocol na štandardnom vstupe a výstupe. Agent cez neho číta strom prvkov a upravuje ho rovnakými príkazmi ako rozhranie, vrátane späť a znova.

V nastavení klienta MCP zadaj príkaz, ktorým sa server spúšťa:

```
<cesta>/ctrl3d-cli mcp
```

| Nástroj | Čo robí |
| --- | --- |
| `get_document` | Dokument a strom prvkov |
| `new_document` | Nový prázdny diel |
| `add_sketch`, `extrude`, `cut`, `fillet`, `chamfer`, `set_param` | Modelovanie: skica, vysunutie, odobratie, zaoblenie, skosenie, zmena rozmeru |
| `save_document`, `open_document` | Uloženie a otvorenie súboru `.ctrl3d` |
| `get_model` | Prepočet a stav telesa: objem, počty plôch a hrán, chyby |
| `add_feature`, `remove_feature`, `rename_feature`, `set_suppressed` | Úpravy stromu prvkov |
| `undo`, `redo` | Späť a znova |
| `kernel_info`, `make_box`, `export_step` | Test geometrického jadra a exportu STEP |
| `export_stl` | Export telesa do binárneho STL (mm) pre 3D tlač |
| `base_flange`, `edge_flange`, `sketched_bend`, `flat_pattern`, `export_flat_pattern` | Plechy: základná príruba zo skice, stena s ohybom na hrane, ohyb platne podľa čiary alebo presadenie (`jog`), prelis (`form`), rozvin a jeho export do DXF |
| `structural_member`, `cut_list` | Zvárance: profily pozdĺž čiar skice a rezací zoznam |
| `render` | Fotorealistický obrázok telesa alebo zostavy do PNG, s voľbou svetla a pozadia |
| `export_ifc` | Model stavby IFC4 z dielu alebo zostavy |
| `toolbox_list`, `toolbox_part` | Normalizované diely: zoznam druhov a rozmerov, vytvorenie dielu |
| `piping_list`, `piping_part` | Potrubia: druhy (rúry, tvarovky, príruby, tesnenia, svorníky), polia s možnosťami podľa noriem (norma, typ, tlak, rozmer, stena, konce…), vytvorenie dielu, porty |
| `route_fields`, `pipe_route`, `pipe_routes`, `remove_route`, `route_isometric`, `route_expansion`, `route_check`, `export_pcf`, `route_line_list`, `route_pid`, `nozzles`, `auto_route`, `pid_edits`, `nozzle_loads`, `route_test`, `route_weld_log`, `route_mto`, `auto_route_many`, `rack_fields`, `pipe_rack`, `pipe_racks`, `remove_rack` | Trasy potrubia v zostave: trieda potrubia, položenie trasy po bodoch (rúry, kolená, T-kusy, redukcie, príruby, prírubové spoje, armatúry, podpery, dná), kusovník, zoznam rezov, zvary, odstránenie, izometrický výkres, segmenty a zoznam zvarov (`spools`), P&ID, potrubné mosty |
| `add_joint`, `set_joints`, `remove_joint` | Pohyb v zostave: otočný alebo posuvný kĺb medzi dvoma komponentmi, nastavenie hodnôt kĺbov (celá póza ramena jedným volaním) |
| `collisions` | Dvojice komponentov zostavy, ktoré do seba zasahujú, v terajšej polohe kĺbov |
| `reach` | Inverzná kinematika: bod komponentu na konci ramena príde na dané súradnice, kĺby sa dopočítajú |
| `save_pose`, `go_to_pose`, `remove_pose` | Pózy kĺbov a pohyb cez ne: uloženie pózy, prechod do pózy alebo do daného času pohybu |

Server zatiaľ beží samostatne, bez okna.

## Vydania

Verzia je v `CMakeLists.txt` (`project(ctrl3D VERSION …)`) a ukazuje ju Pomocník > O programe ctrl3D. Zmeny každej verzie sú v `CHANGELOG.md`.

Nové vydanie: zvýš verziu v `CMakeLists.txt`, doplň sekciu do `CHANGELOG.md`, zlúč do `main` a na `main` vytvor značku `vX.Y.Z` (napríklad `v0.1.0`). CI zo značky zostaví program, skontroluje, že značka sedí s verziou, a zverejní vydanie na GitHube s inštalátorom `ctrl3D-X.Y.Z-windows-x64-setup.exe`, prenosným balíkom `ctrl3D-X.Y.Z-windows-x64.zip` a poznámkami z `CHANGELOG.md`. Inštalátor (Inno Setup, `tools/installer/ctrl3D.iss`) sa zostavuje aj pri každom behu CI a je medzi artefaktmi behu ako `ctrl3D-windows-x64-setup`. Kým je verzia pod 1.0, vydania sa označujú ako predbežné.

## Čo je dočasné

- **Kóta k rohu modelu** v skici si pamätá jeho polohu, pri zmene modelu sa sama neposunie.
- **Zaoblenie a skosenie** si pamätajú hrany podľa poradia. Po zmene skorších prvkov sa môžu preniesť na iné hrany, kým nebude hotové stabilné pomenovanie.
- **Ikony CAD príkazov** (vysunutie, zaoblenie, škrupina…) sú najbližšie ikony z Tabler. Vlastné sa dokreslia v rovnakom štýle.

## Licencia

Copyright © 2026 Palo Krnáč

ctrl3D je slobodný softvér: možno ho šíriť a upravovať podľa podmienok licencie GNU Lesser General Public License, ako ju vydala Free Software Foundation, vo verzii 2.1 alebo (podľa vlastného výberu) v ktorejkoľvek novšej. Je bez akejkoľvek záruky. Celé znenie je v súbore `LICENSE`. Modely, výkresy a iné súbory, ktoré v programe vytvoríš, sú tvoje.

## Licencie tretích strán

- Tabler Icons, MIT: `app/resources/icons/LICENSE-tabler.txt`
- open62541 (OPC UA), MPL 2.0: `third_party/open62541/LICENSE`
- Mbed TLS (šifrovanie OPC UA, sťahuje ho CMake), Apache 2.0

## Zobrazenie

Model kreslí grafická karta cez OpenGL (vyhladené hrany, plynulé otáčanie veľkých modelov). Ak OpenGL nie je k dispozícii, program sám prejde na softvérové kreslenie. Vynútiť ho možno premennou prostredia `CTRL3D_SOFTWARE=1`.

## Materiál a farba

**Prvky → Materiál** nastaví materiál dielu z knižnice (oceľ, nerez, hliník, mosadz, plasty, drevo…) a prípadne vlastnú farbu. Materiál určuje farbu dielu a hustotu; **Vyhodnotenie → Objem a hmotnosť** potom ukáže aj hmotnosť. Importované STEP diely si svoje farby nechávajú.

**Farba jednotlivých plôch.** Vyber jednu alebo viac plôch (so Shiftom) a daj **Prvky → Materiál**: program sa spýta, či chceš zafarbiť len vybrané plochy, alebo celý diel. Farba plochy má prednosť pred farbou dielu, ukladá sa do súboru, zapíše sa do STEP a ukáže sa aj v zostave. Farba drží na ploche, aj keď neskoršia zmena modelu (nový otvor, vrátenie kroku) plochy prečísluje – v okne programu aj pri úprave cez MCP server. Plocha, ktorú zmena rozdelí na dve, si farbu nechá len na jednej časti.

V stavovom riadku dole je vidieť, čo model kreslí (názov grafickej karty), koľko má trojuholníkov, koľko pamäte karty zaberá a ako dlho trvá jedna snímka.

## Viac otvorených dokumentov

Každý otvorený diel má vlastnú záložku nad pracovnou plochou, s vlastnou históriou krokov Späť a vlastným pohľadom. **Súbor → Otvoriť** vie otvoriť viac súborov naraz, Ctrl+Tab prepína medzi nimi, Ctrl+W zavrie aktuálny.

## Zostavy

**Súbor → Nová zostava** otvorí zostavu (súbor `.ctrl3dasm`). Na karte **Zostava**:

- **Vložiť komponent** pridá diel (`.ctrl3d`), inú zostavu (`.ctrl3dasm`) alebo hotovú geometriu (`.step`, `.stp`, `.brep`). Ten istý súbor možno vložiť viackrát. Prvý komponent je pevný.
- Polohu komponentu nastavíš v paneli Parametre (X, Y, Z) alebo cez **Posunúť** a **Otočiť**.
- **Skryť / zobraziť**, **Pevný / voľný**, **Otvoriť komponent** (otvorí jeho súbor v novej záložke; po uložení dielu sa zostava pri návrate prekreslí).
- Klik na model vyberie komponent, ktorému plocha patrí.

Zostava si pamätá cesty ku komponentom relatívne k svojmu súboru, takže priečinok so zostavou a dielmi sa dá presunúť. ### Väzby a ťahanie

Na karte **Zostava** sú väzby **Zhodné** (dve rovné plochy na seba), **Vzdialenosť** (rovnobežne v zadanej vzdialenosti) a **Sústredné** (dve valcové plochy, napríklad čap a diera, na spoločnú os). Klikni na väzbu, potom na plochu jedného a na plochu druhého komponentu; druhý komponent príde k prvému. Väzby sú v strome pod **Väzby**; po kliknutí na väzbu sa v paneli Parametre dá zmeniť vzdialenosť, otočiť plochy rovnakým smerom alebo väzbu potlačiť, klávesom Delete ju zmažeš.

Voľný komponent sa dá chytiť myšou priamo na modeli a ťahať; drží sa svojich väzieb a čo je s ním zviazané, ide s ním. Posun a otočenie cez panel sa tiež riadia väzbami. Väzby, ktoré si odporujú, program odmietne.

**Hrany a rohy.** Kým program čaká na miesto väzby alebo na os kĺbu, dá sa kliknúť aj na hranu a na roh dielu (klik blízko konca hrany znamená roh, označí sa bodkou). Zhodné a Vzdialenosť spoja ktorúkoľvek dvojicu: roh s rohom, roh s hranou alebo plochou, hranu s hranou alebo plochou; kruhová hrana je v nich svojím stredom. Sústredná berie aj kruhové hrany a roh na osi, Rovnobežná, Kolmá a Uhol aj rovné hrany. Hrana voči ploche sa meria tak, ako ju vidno: rovnobežná hrana leží pozdĺž plochy. Komponent sa k miestu najprv len posunie; otočí sa iba vtedy, keď väzby inak nesplní.

**Dotyčnica** položí oblú plochu na rovnú (os valca beží pozdĺž plochy, o polomer nad ňou, takže valček sa po doske môže kotúľať a posúvať) alebo k inej oblej ploche (osi sú rovnobežné a vzdialené o súčet polomerov). Pri dvoch oblých plochách sa v paneli Parametre dá zvoliť dotyk zvnútra, napríklad čap ležiaci na stene väčšej diery. Aspoň jedna z dvoch plôch musí byť oblá.

Väzba **Zhodné** sa pri vytvorení pýta na medzeru medzi plochami: nula znamená dotyk, väčšia hodnota spraví z väzby Vzdialenosť. Tú istú hodnotu možno neskôr zmeniť v paneli Parametre.

Ďalšie väzby len natáčajú: **Rovnobežné**, **Kolmé** a **Uhol** (uhol medzi normálami rovných plôch alebo osami valcových). Komponent pri nich ostáva voľný v posune.

### Pohyb: kĺby

Kĺb hovorí, ako sa jeden komponent hýbe voči druhému: **Otočný kĺb** ho otáča okolo osi, **Posuvný kĺb** posúva v smere. Klikni na príkaz na karte **Pohyb**, potom na plochu komponentu, ktorý stojí (valcová plocha dá svoju os; rovinná plocha dá priamku cez svoj stred kolmo na ňu, čiže os čela hriadeľa alebo smer posuvu), a nakoniec na komponent, ktorý sa má hýbať. Poloha, v ktorej komponenty práve sú, je hodnota 0.

Kĺby sú v strome pod **Kĺby**. Po kliknutí na kĺb alebo na komponent, ktorým kĺb hýbe, je v paneli Parametre posúvač, presná hodnota (uhol v stupňoch alebo posun v mm) a medze **Od** a **Do**. Ťahanie posúvača hýbe modelom naživo; krok späť vráti celé potiahnutie naraz. Komponent na kĺbe sa dá chytiť aj **myšou priamo na modeli**: otočný kĺb sa točí za kurzorom, posuvný sa posúva, oboje len po medze.

**Rameno sa ťahá za koniec.** Keď komponent nesú dva alebo viac kĺbov za sebou, potiahnutie myšou pohne celým ramenom: program dopočíta všetky kĺby nad ním tak, aby chytený bod išiel za kurzorom (inverzná kinematika), v rámci medzí a dosahu ramena. Pustenie je jeden krok späť. S klávesom **Ctrl** sa hýbe len vlastný kĺb chyteného článku. Cez MCP to isté robí `reach`: bod komponentu pošle na súradnice v zostave a vráti, koľko chýba. **Prehrať** ukáže pohyb od jednej medze k druhej a späť; po zastavení sa kĺb vráti na svoju hodnotu.

Kĺby sa dajú radiť za sebou: komponent, ktorým hýbe jeden kĺb, môže byť základňou ďalšieho, takže z článkov vznikne rameno a pohyb ramena v pleci nesie lakeť aj zápästie. Jedným komponentom hýbe najviac jeden kĺb a kĺby nemôžu ísť dokola. Polohu komponentu na kĺbe určuje kĺb, nie väzby. Kĺby sa ukladajú so zostavou; cez MCP ich vie pridať a nastavovať aj program zvonka (`add_joint`, `set_joints`), čo je základ pre robotiku.

Obmedzenia: zatiaľ len otočný a posuvný kĺb, pohyb medzi pózami nemá časovú os na úpravu a rameno sa dá poslať len do bodu, nie do bodu s danou orientáciou koncového článku.

### Prevody medzi kĺbmi

Kĺb nemusí byť voľný: v paneli Parametre mu v poli **Poháňa ho** vyberieš iný kĺb a zadáš **prevod**. Potom platí hodnota = prevod × hodnota hnacieho kĺbu (od polohy, v ktorej oba kĺby stáli pri spojení, takže nič neposkočí). Dva otočné kĺby sú ozubené kolesá (prevod je mínus zuby hnacieho kolesa deleno zubami hnaného, napríklad −20/40 = −0,5), otočný kĺb poháňajúci posuvný je skrutka s maticou (stúpanie deleno 360, v mm na stupeň) a posuvný poháňajúci otočný je hrebeň s pastorkom (360 deleno obvodom rozstupovej kružnice). Prevody sa dajú radiť za sebou; do kruhu nie.

Keď pohneš hnaným kĺbom (posúvač, myš), pohne sa to, čo ho poháňa, a všetko ostatné ide s tým. Každý kĺb si drží vlastné medze, takže pohyb zastane na prvej medzi v reťazi. Komponenty spojené prevodom sa pri kontrole kolízií nepočítajú (zuby do seba zapadajú). Cez MCP: `set_joints` s `driver` a `ratio`.

### Kolízie

Kým sa kĺby hýbu (posúvač, ťahanie myšou, Prehrať, Prehrať pohyb), program kontroluje, či komponenty na kĺboch do niečoho nenarážajú. Čo do seba naráža, je **červené** a stavový riadok povie, ktoré dva komponenty to sú; keď kolízia pominie, farba sa vráti. Dvojica spojená kĺbom (čap v diere) sa nepočíta, tá do seba pasovať má. Kontrola sa vypína tlačidlom **Kolízie** na karte Pohyb, ak sa veľká zostava hýbe pomaly.

**Vyhodnotenie → Prieniky** skontroluje celú zostavu tak, ako stojí: vypíše všetky dvojice komponentov, ktoré do seba zasahujú, a ukáže ich načerveno. Cez MCP to isté vracia `collisions`.

Kontrola pracuje so sieťou trojuholníkov, ktorou je zostava zobrazená. Plochy, ktoré sa len dotýkajú, a valcové plochy, ktoré do seba pasujú, sa nepočítajú; preto sa nepočíta ani veľmi plytký prienik (zhruba do 0,15 % veľkosti dielov pri strednej kvalite zobrazenia). 

**Zastaviť pri kolízii** (karta Pohyb): kĺb, ktorým hýbeš ručne (posúvač, myš, ťahanie ramena), ide len potiaľ, kým do ničoho nenarazí, a zastane tesne pred dotykom; cesta sa prechádza po malých krokoch, takže rýchly pohyb ruky prekážku nepreskočí. Ak už komponent v niečom stojí, dá sa z toho vytiahnuť. Prehrávaný pohyb sa nezastavuje, kolíziu len ukáže.

### Pózy a prehratie pohybu

**Uložiť pózu** (karta Pohyb) si zapamätá, kde kĺby práve stoja. Pózy sú v strome pod **Pózy** a za sebou tvoria pohyb: nastav kĺby, ulož pózu, pohni nimi, ulož ďalšiu. **Prehrať pohyb** prejde cez pózy od prvej po poslednú, medzi dvoma pózami sa každý kĺb plynulo rozbehne a plynulo dobehne; po skončení sa kĺby vrátia tam, kde boli. Po kliknutí na pózu sa v paneli Parametre dá zmeniť jej názov a čas na dosiahnutie z predošlej pózy, prejsť do nej (aj dvojklikom v strome), posunúť ju v poradí **Skôr** alebo **Neskôr**, alebo do nej prevziať terajšie hodnoty kĺbov; Delete ju zmaže. Cez MCP: `save_pose`, `go_to_pose` (póza alebo čas v pohybe), `remove_pose`.

**Import zostavy zo STEP.** Pri otvorení alebo vložení súboru STEP s viacerými dielmi sa program opýta, či ho **rozobrať na diely**, alebo vziať ako jedno teleso. Po rozobratí je každý rôzny diel vlastný súbor `.ctrl3d` s názvom a farbou, podzostavy sú `.ctrl3dasm` a všetko je na svojom mieste, zatiaľ pevné. Diely ležia v priečinku `<názov>.parts` vedľa zostavy a každý je tam raz, aj keď je v zostave stokrát. Diel zo STEP nemá históriu prvkov: dá sa naň pridávať, vŕtať doň a rezať, nie meniť jeho pôvodné rozmery. Cez MCP `import_step_assembly`.

**Export zostavy do STEP** (Súbor > Exportovať STEP) zapíše všetky viditeľné komponenty na ich miestach do jedného súboru aj s názvami, farbami a podzostavami. Každý diel je v súbore raz, preto je súbor zostavy s mnohými rovnakými dielmi malý. Komponenty zo súborov STL nie sú telesá, tie sa vynechajú a program to povie.

**Export IFC** (Súbor > Exportovať IFC) zapíše diel alebo zostavu ako model stavby IFC4 (ISO 16739-1) pre programy projektantov a statikov. Diely hál a ostatných oceľových konštrukcií v ňom sú tým, čím sú: stĺpy, nosníky, väznice, stužidlá, plechy, skrutky, kotvy, základy, dosky, opláštenie, brány a okná. Prúty majú prierez s rozmermi, oceľ, os, dĺžku a hmotnosť. Ostatné diely idú ako všeobecné prvky s tvarom. Pri exporte sa zvolí oceľ pre diely, ktoré ju nemajú uvedenú, a či majú byť v súbore aj skrutky.

Obmedzenia IFC: tvar dielov je sieť trojuholníkov, nie presné teleso; všetko je na jednom podlaží; zaťaženia a kĺby sa neprenášajú. Konštrukcie uložené staršou verziou programu nemajú údaj, čím ktorý diel je: treba ich vytvoriť nanovo, inak idú prúty ako všeobecné prúty a ostatné ako všeobecné prvky.

### Import z FreeCADu

**Súbor → Importovať FreeCAD (.FCStd)** prevedie dokument FreeCADu na zostavu. Každé viditeľné teleso sa stane komponentom na mieste, kde bolo vo FreeCADe; tvary sa uložia ako B-rep súbory do priečinka `<názov>.parts` vedľa zostavy. Podporené sú kontajnery `App::Part`, vstavaný workbench Assembly (od verzie 1.0), Assembly3, Assembly4 a A2plus, odkazy `App::Link` vrátane odkazov na iné `.FCStd` súbory (viac odkazov na jeden diel = viac inštancií jedného súboru).

**História prvkov.** Telesá z PartDesignu sa importér pokúsi previesť na diely ctrl3D s vlastným stromom prvkov: skice aj na šikmých rovinách (čiary, kružnice, oblúky, s kótami a väzbami, ktoré majú u nás obdobu), Pad ako Vysunutie, Pocket ako Odobratie, Revolution a Groove ako Rotácia (os skice, konštrukčná čiara skice alebo os modelu ležiaca v rovine skice), LinearPattern, PolarPattern a Mirrored ako Lineárne pole, Kruhové pole a Zrkadlenie (smer, os či rovina daná osou alebo rovinou skice, alebo osou či rovinou počiatku telesa), Fillet a Chamfer. Po každom prevedenom prvku sa diel prepočíta a porovná s telesom, ktoré si pre ten prvok uložil FreeCAD (objem, povrch, ťažisko); prvok sa ponechá, len keď sedí. Prvok, ktorý sa previesť nedá (MultiTransform, pole v smere hrany, elipsa či spline), sa v tom mieste histórie vloží ako hotové teleso a prevod pokračuje za ním. Diel je teda vždy geometricky presný a upraviteľná je tá časť histórie, ktorá nasleduje za posledným neprevoditeľným prvkom. Väzby (joints) zostavy sa neimportujú, komponenty ostanú tam, kde boli, a sú pevné. Polia odkazov sa importujú ako jedna inštancia. Farby sa prenesú zo starších súborov aj z FreeCADu 1.0 (farba celého objektu; farby jednotlivých plôch nie).
