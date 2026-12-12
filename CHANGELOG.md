# Zmeny vo vydaniach

Verzie sa číslujú MAJOR.MINOR.PATCH. Kým je program pred verziou 1.0, MINOR znamená nové funkcie a PATCH opravy; formát súborov sa môže medzi verziami MINOR zmeniť.

## Nevydané

### Program
- The drawing window: a drawing opens on a sheet of paper instead of the 3D view, zoomed with the wheel and moved with the right or middle button. Views are picked and dragged (projected ones along their line with the parent, the views projected from one moving with it), opened with a double-click, deleted with Delete; model and projected views are put down with the mouse. Sheets and views in the tree, their properties (direction, middle, distance, scale, hidden and tangent edges; paper, scale, standard, projection and every field of the title block) in the panel, sheet tabs under the paper, all undoable. File › New Drawing and the Drawing tab make a drawing of the open part or assembly with its standard views. Export to PDF, DXF and SVG, and printing at real size, each sheet on its own paper size.
- Settings › Drawings: the standard (ISO, ASME, DIN, STN / ČSN, JIS), projection, paper and orientation of new drawings, an isometric view or not, hidden and tangent edges, and what the title block starts with (company, drawn by, general tolerances; the date and the title come by themselves). The title block's captions are in the window's language.
- Files given on the command line (or double-clicked) are opened.
- Drawings: a new kind of document (`*.ctrl3ddrw`) with sheets (A4 to A0 or a size of one's own, ISO 5455 scales, ISO, ASME, DIN, STN or JIS, first or third angle), a frame with centring marks and grid reference zones, and an ISO 7200 title block that fills in material and mass from the model. Views of parts, assemblies and STEP files from any named or given direction, with visible, tangent and (when asked) hidden edges found by hidden-line removal; projected views that keep in line with their parent and follow the sheet's projection; standard views laid out at a fitting standard scale. Written as PDF (all sheets), DXF (R12, layers and line types) and SVG at real size; line widths, dashes and lettering follow the sheet's standard. In MCP for now: `new_drawing`, `add_drawing_view`, `add_projected_view`, `set_drawing_view`, `remove_drawing_view`, `set_sheet`, `add_sheet`, `remove_sheet`, `get_drawing`, `export_drawing`.
- A wall can stand on a side of a rolled part of a sheet drawn from its edge (an arc drawn in its sketch): its section turned about the roll's axis, a flange round the end of a rolled shell. Outward from the outer face or inward from the inner one, with gaps, as a hem; a strip in the flat pattern. Click the curved edge, or `sheet_arc` with `sheet_side` in `edge_flange`. A cut drawn on such a wall in the flat sheet is reported as made in the flat pattern only.
- Walls on the sides of a profile's pieces and rolled parts can be mirrored and repeated in a pattern: a copy stands on the side it lands on, with its gaps, also on the other side of the sheet or the other leg; one that lands on no side is reported.
- Fixed: suppressing the only wall a mirror or pattern repeated made the program crash (the part was rebuilt without end).
- A wall can stand on a side of a straight piece of a sheet drawn from its edge (an L, U or Z): on the side where the sheet was drawn or on the one at its depth. An end plate bent up from a channel's web, a tab or a hem on a leg; with gaps, either way, in the flat pattern and its DXF. Click the edge and Edge Flange or Hem; in `edge_flange` it is `sheet_piece` with `sheet_side`.
- A hole drawn on the flat sheet in a rolled edge (which is all bend) is made in the bent part; it was left out without a word. A circle on a dish's plate that reaches just over the start of the bend of a wall not at 90 degrees is made too (it stayed in the flat pattern only).
- A teardrop hem finds its own length: with `to_sheet` (in the Hem window "Length by itself", on by default) its straight end is as long as brings it back to the sheet, a tenth of a millimetre short of touching.
- A hem on a hem folds either way. Folded in, it lies between the first hem and the sheet, and the first hem's gap is opened as far as holds it (before, it ran into the sheet unless that gap was made wide enough by hand).
- Teardrop hems and rolled edges go on round edges: a rolled rim round a disc, a curl along an arc, a curled collar round a hole. A cut drawn on the flat sheet is made on them too, in the curl and on the straight end that runs back down. A disc too small for its rim to curl back over it is refused with a message.
- Two lips mitred to meet in a corner are two pieces in the body (its mitres are cut a hair more slanted than in the flat sheet, a few thousandths of a millimetre at the lip's end). Before, they met all along the mitre and were one ring of sheet, and such a part read back from a STEP file could be laid flat with a lip torn off its wall.
- Hems: besides the open hem there are a teardrop hem and a rolled edge. An edge flange may bend past 180 degrees, up to 330: the sheet curls on its inside radius, and what is left of the height after the curl is the straight end of a teardrop (none for a rolled edge). The flat pattern, its DXF and a body unfolded on its own carry such an edge as one bend of that angle. An edge that would come back into the sheet is reported, and a round edge takes 180 degrees at most. The Hem window asks for the kind.
- A hem, a rolled edge or any wall bent by 90 degrees or more can be set with its outside flush with the side (`material_inside`): the part is then no wider than the sheet was. Before, only a square wall could.
- Hems meeting at a corner give way to each other by themselves in more cases: hems set flush with the sides (mitred, and each set back by what the other is set in), rolled edges and teardrop hems (each stops before the other), and folds turned in from the tops of the walls of a box (a gap at the corner, for walls standing any of the three ways on their sides and whichever is made first). A gap given by hand at that end is left alone.
- A cut drawn on the flat sheet is made in the bent part on the whole of a wall on a round edge: in its round bend too, and on a wall that leans (out or in), not only on the straight part of a wall standing square - a wall folded right back over the plate (180 degrees) too. An outline that runs from the plate over the bend up the wall is cut in all three, and an island drawn in it is left standing. Such a cut is also made several times faster than it was on the straight part (one smooth face of the tool where there were dozens of short ones).
- A circle or an arc drawn on the flat sheet across a bend has one smooth side in the bend (it was made of up to 360 short flat faces), and meets its side on the flat faces without a step. Arcs of other outlines are followed as closely as circles there.
- An opening cut through the sheet at a slant (in the bent part, at an angle to the sheet, across a bend too) is drawn in the flat pattern as far as it reaches on both faces of the sheet, so that a beam square to the sheet clears it. Before, it was drawn as it lies on one face only, and which face could differ. A countersink is not such an opening: its hole is drawn, as before. `export_flat_pattern` reports the area left out as `slantedArea`.
- Curved edges in a bend are taken into the flat pattern in pieces a quarter of a millimetre long at most (they were always 32 pieces, coarse on a large hole).
- A body unfolded on its own and the same body read back from a STEP file give the same drawing: of two faces of the sheet that are as large, the one to start from no longer hangs on the last digit of their areas (it did on a sheet standing at 45 degrees, where an opening cut at a slant then came out differently).
- A cut that reaches into the bend of a wall set into the plate (its outer or inner face flush with the side) is drawn in the flat pattern as long as it really is there, from the body unfolded. Before, it was drawn as on the plate: a little too short.
- A flat sheet that has to be unfolded from the bent body (a cut goes through it at a slant or through a bend) lies where its plate was drawn, like every other flat sheet. Before, on a plate whose side with the origin was the one bent up, it lay in the plane of the turned side: a cut drawn on it landed elsewhere in the flat pattern than in the bent part, and was larger there.
- The outline of a sheet unfolded from the body no longer holds sides a micrometre or so long (left where two pieces met a hair apart); a laser program read such a side as a separate open cut.
- Colours of single faces go with their faces through the server too (an agent's edits no longer leave a colour on another face), and a part's coloured faces show in assemblies.
- A cut drawn on the flat sheet is made on a wall that stands on a round edge too (a rim round a disc, a collar round an opening, a wall along an arc): a hole, a window or a notch from the rim lands where it lies round the edge and up the wall. Only an outline that reaches into the round bend of such a wall, or lies on one that leans, still stays in the flat pattern, and says so.
- A wall that digs into the sheet even by a few hundredths of a cubic millimetre is told ("the wall runs into the sheet"); before, so small a collision passed unnoticed on a large part.
- A cut drawn on the flat sheet is made in the bent part wherever it lies: across the bends of walls and across bends made along a line, on a sheet drawn from its edge, over the edges of the sheet (a notch), on walls with mitred ends, and with islands left standing in it. Before, such a cut stayed in the flat pattern only.
- A jog steeper than upright (and any bend made next to one that folds the sheet back over it) no longer tears the part in two: the bend takes what hangs on its side instead of slicing straight through everything above and below its line.
- A wall set into the plate takes its bend out of the plate: what is drawn there on the flat sheet is now cut in the bend, not beside it.
- A ring cut drawn on a wall kept nothing of its island when bent: fixed.
- Louvers and bridges bring their cuts into the flat pattern: the open side of a louver and the two long sides of a bridge are lines of the cutting layer in the DXF.
- Walls that share an inner corner of the plate keep the right gap when the thickness, a radius or a height is changed afterwards: the part is the same as one built with the new values.
- Unfolding a body (an imported STEP part too): where a piece of the sheet only rests against another (the end of a hem against a wall, a tab behind the next wall), the sheet under it is no longer left out or notched.
- Colours of single faces are written into STEP files, so another program opens the part coloured.
- A coloured face keeps its colour when a later change of the model renumbers the faces.
- A form drawn over the edge of the sheet or over a hole is refused with a message instead of tearing the edge.
- **Plechy: výrez z rozvinu aj cez ohyb.** Obrys nakreslený na rozvine cez ohyb steny sa na ohnutom diele vyreže celý: v platni, okolo ohybu aj v stene. Predtým ostal len v rozvine.
- **Panel Parametre už neodtláča model.** Pri prvku s dlhými parametrami (stena plechu) sa ľavý stĺpec rozšíril takmer na dvojnásobok. Teraz ostáva rovnako široký: dlhé popisy idú nad svoje pole, panel si vezme výšku podľa počtu riadkov a pri nedostatku miesta sa posúva.
- **Strom:** prvok, ktorý pracuje na telese (výrez, stena, zaoblenie), sa nedá presunúť pred prvok, ktorý teleso vytvára.
- **Farba jednotlivých plôch.** Vyber plochy (Shift pridáva ďalšie) a klikni na Materiál: program sa spýta, či zafarbiť vybrané plochy, zrušiť ich farbu, alebo nastaviť celý diel. Farby plôch sa ukladajú do súboru a dajú sa vrátiť späť. Cez MCP `set_face_color`.
- **Lišta pohľadov v nastaveniach.** Nastavenia → Zobrazenie → Lišta pohľadov: hore, dole alebo skrytá (pohľady ostávajú na Ctrl+1 až Ctrl+7 a na kocke). Kocka pohľadov v hornom rohu stojí až celkom hore; zelená fajka sa jej vtedy uhne.
- **Kocka pohľadov: roh v nastaveniach.** V Nastaveniach → Zobrazenie sa dá zvoliť, v ktorom rohu kocka stojí (vľavo dole, vpravo dole, vľavo hore, vpravo hore), alebo ju skryť.
- **Strom: prvky sa dajú presúvať myšou.** Prvok chytíš v strome a pustíš nad iný alebo pod neho; presunie sa aj so svojou skicou. Poradie v strome je poradie, v akom sa diel stavia. Presun, pri ktorom by prvok skončil pred tým, z čoho vznikol (pole pred svojím výrezom), program odmietne s dôvodom. Dá sa vrátiť späť. Cez MCP `move_feature`.
- **Kocka pohľadov.** Vľavo dole je namiesto samotných osí kocka, ktorá sa otáča s modelom. Klik na stranu ukáže ten pohľad (Spredu, Zhora, Sprava…), klik na roh pohľad z toho rohu.
- **Výber viacerých plôch.** Shift alebo Ctrl s klikom pridá ďalšiu plochu k vybraným (druhý klik ju odoberie); hrana pridaná so Shiftom už vybrané plochy nezruší. Meranie ukáže súčet plôch.
- **Lineárne pole: smery podľa skice.** V dialógu sú ako prvé smery „po skici vodorovne" a „po skici zvislo", takže kópie padnú na diel bez ohľadu na to, ako stojí v priestore (na plechu z hornej roviny išlo dovtedy len X). Keď všetky kópie výrezu minú teleso, program to oznámi a poradí opačný smer.
- **Plechy: výrezy nakreslené na rozvine ostanú po ohnutí.** Výrez (aj jeho pole či zrkadlenie) spravený na rozvinutom plechu po vypnutí rozvinu zmizol. Teraz sa vyreže aj na ohnutom diele, na platni aj na stenách. Obrys cez ohyb ostane len v rozvine a program to oznámi.
- **Plechy: mostík.** Nový tvar prelisu a hotový tvarovací nástroj: pásik medzi dlhými stranami obdĺžnika sa po oboch stranách odreže a zdvihne, na koncoch stúpa pod 45°. Je vo Forme (tvar Mostík), v hotových nástrojoch aj cez MCP (`shape: bridge`); dá sa opakovať poľom.
- **Plechy: stena zarovno vedľa steny von sa už neodmieta.** Stena zapustená do platne (materiál dnu/von) vedľa steny, ktorá stojí von až po roh, začne o hrúbku plechu od rohu a pásik platne nesie susednú stenu. Predtým to program odmietol s radou.
- **Plechy: diely zo STEP so stenami v rohoch a s lemami.** Steny, ktoré sa v rohu len dotýkajú, sa pri rozvinutí cudzieho telesa už neberú ako ostrý ohyb (rozvin bol zlý bez hlášky); ostré ohyby sa použijú len vtedy, keď ohyby s polomerom nepokryjú celý plech. Dva lemy zrezané do rohu stoja o 0,1 mm od seba, takže v telese aj v STEP ostanú dvoma kusmi a rozvinú sa správne.
- **Otvoriť berie aj STEP.** Súbor STEP vybraný cez Súbor → Otvoriť (alebo pustený do okna) sa načíta ako nový diel; predtým program hlásil poškodený súbor. Na plochú platňu zo STEP potom karta Plechy ponúkne prevod na plech.
- **Plechy: veľké pretestovanie a opravy.** Pribudol generátor, ktorý postaví cez tisíc dielov (každý parameter steny zvlášť, náhodné kombinácie stien, lemov, ohybov, výrezov, prelisov, polí, valcovaných plechov) a každý overí viacerými nezávislými spôsobmi. Našiel a sú opravené: pole a zrkadlenie otvorov sa do rozvinu kreslí priamo (predtým len cez rozvinutie telesa, ktoré pri stene so štrbinou zlyhalo a otvory chýbali); otvor cez obe ramená U je v rozvine dvakrát; výrez cez platňu a stenu naklonenú nad ňu alebo cez koniec lemu už v rozvine nechýba; výrezy, ktoré sa dotýkajú alebo prekrývajú, sú jeden otvor; zle rozvinuté teleso sa už neukáže ako rozvin (program povie, čo chýba); jazýčky dlhšie než okno sa hlásia ako prekrytie; presadenie na najmenšej možnej hodnote má správnu hlášku.
- **Plechy: rozvinutie dielov zo STEP.** Diel s viacerými ohybmi načítaný zo STEP sa často rozvinul len čiastočne (časti po ohyboch neležali presne v jednej rovine) a lem (180°) sa rozvinul na opačnú stranu. Oboje je opravené.
- **Plechy: hotové tvarovacie nástroje.** Prelis bez pripraveného obrysu po kliknutí na plochu ponúkne hotový nástroj: okrúhly prelis, žalúziu alebo pozdĺžny prelis. Zadáš rozmery a otočenie a nástroj sa položí tam, kde si na plochu klikol. Vlastný obrys sa dá nakresliť ako doteraz.
- **Plechy: jazýček z okna.** Stena sa dá postaviť aj na rovnú hranu otvoru v platni (okna): vznikne jazýček ohnutý z okna, otvor je v rozvine o jeho rozvinutú šírku menší.
- **Plechy: valcované plechy.** V skici plechu pri pohľade z hrany môžu byť aj oblúky: oblúk je plech zvalcovaný na ten polomer. Dá sa tak spraviť žľab, polrúra, rúra so škárou alebo tvar S; ostré rohy medzi čiarami ohne program ako doteraz. Rozvinutá dĺžka sa počíta po neutrálnej vrstve, zvalcovaná časť nemá v rozvine čiaru ohybu.
- **Plechy: K-faktor zo skrátenia na ohyb.** V dialógu Základnej príruby je tlačidlo „Zo skrátenia na ohyb“: zadáš polomer a skrátenie pri 90°, ako ho pozná dielňa, a program dopočíta K-faktor. Cez MCP parameter `bend_deduction`.
- **Plechy: pole z poľa stien.** Pole alebo zrkadlenie, ktoré má medzi zdrojmi iné pole stien alebo ohybov, zopakuje aj jeho kópie (rad jazýčkov zrkadlený na druhú stranu).
- **Plechy:** panel Parametre pri stene na oblej hrane ukazuje len to, čo sa jej týka.
- **Plechy: plech z ľubovoľnej platne.** Platňa zložená z viacerých prvkov (druhé Vysunutie, výrezy do obrysu, zaoblené rohy) alebo importovaná zo súboru STEP sa dá premeniť na plech tak, ako práve vyzerá: program z jej telesa zoberie obrys s otvormi a hrúbku, prvky, ktoré ju vytvorili, vypne (ostanú v strome) a namiesto nich dá skicu obrysu a Základnú prírubu. Steny potom môžu stáť na každej hrane, aj na tej, ktorú vytvoril výrez alebo pridaný jazýček. Cez MCP nástroj `sheet_from_body`.
- **Plechy: navádzanie aj pre Základnú prírubu a Prelis.** Základná príruba v prázdnom diele sama otvorí skicu, nad modelom napíše, čo nakresliť, a po potvrdení zelenou fajkou otvorí svoj dialóg. Keď je v diele vysunutá platňa, ponúkne z nej spraviť plech. Prelis bez pripraveného obrysu povedie krok za krokom: klik na plochu, nakresliť uzavretý obrys, zelená fajka, dialóg.
- **Plechy: golier aj na otvore z Odobratia a Diery.** Na okraj kruhového otvoru, ktorý vznikol Odobratím alebo Dierou, sa dá kliknúť a postaviť golier rovnako ako na otvor nakreslený v obryse platne. Dialóg pri oblej hrane ukazuje len to, čo sa jej týka (výška, uhol, polomer, strana).
- **Plechy: platňa vysunutá symetricky.** Aj platňa vysunutá na obe strany skice sa dá premeniť na plech; ostane na svojom mieste.
- **Plechy: ohyb aj na platni z Vysunutia, s navádzaním.** Keď je platňa vymodelovaná Vysunutím, príkazy z karty Plechy ponúknu, že z nej spravia plech (Základnú prírubu rovnakej hrúbky, na tom istom mieste v strome). Príruba na hrane a Lem bez vybranej hrany už nič nehlásia v stavovom riadku, ale nad modelom napíšu, kam kliknúť, a po kliknutí na hranu otvoria dialóg. Ohyb podľa čiary a Presadenie povedú krok za krokom: klik na plochu, nakresliť čiaru, zelená fajka, dialóg ohybu.
- **Plechy: golier na otvore.** Príruba na hrane sa dá postaviť aj na okraj kruhového otvoru platne (alebo na oblúk otvoru): vznikne vytiahnutý golier, hore alebo dole. V rozvine je otvor o rozvinutú šírku goliera menší.
- **Plechy: stena na oblej hrane.** Príruba na hrane sa dá postaviť aj na oblú stranu platne (oblúk obrysu, vypuklý aj vydutý) a dookola kruhovej platne: vznikne lem po oblúku, pri kruhu miska. V rozvine je obrys o rozvinutú šírku steny širší a čiara ohybu ide po oblúku. Stena berie celú oblú hranu, bez medzier, úkosov a výstuh.
- **Plechy: ohyb podľa čiary cez otvor a cez oblú stranu.** Čiara ohybu môže ísť cez otvor platne (kruhový, drážku, ľubovoľný), cez zárez, cez oblú stranu alebo naraz cez dve ramená platne. Ohyb otvor obíde a v rozvine je jeho čiara rozdelená na kusy. Dá sa tak ohnúť aj kruhová platňa.
- **Oprava:** otvor spravený Odobratím alebo Dierou pred ohybom podľa čiary ohyb v mieste otvoru zaplnil. Teraz ho ohyb obíde.
- **Plechy: pole a zrkadlenie ohybov podľa čiary.** Ohyb podľa čiary sa dá vybrať do Lineárneho poľa, Kruhového poľa a Zrkadlenia: čiara sa nakreslí znova tam, kam kópia dopadne, a platňa sa pozdĺž nej ohne ako pri ohybe nakreslenom na tom mieste. Zrkadlením jedného ohybu vznikne profil U, poľom rad ohybov za sebou.
- **Plechy: výstuha v ohybe je prelisovaný plech.** Výstuha širšia ako dve hrúbky plechu je zvonka dutá: za rebrom je priehlbina, ako keď ju vtlačí nástroj. Užšia ostáva plná.
- **Plechy: zaoblený prelis ľubovoľného tvaru.** Prelis s polomerom hrany sa spraví aj pri obryse s vnútorným rohom (tvar L a podobné), kde to doteraz hlásilo chybu.
- **Plechy: zaoblený okraj prelisu.** Prelis s polomerom hrany má zaoblené aj ústie: plech prechádza do steny prelisu polomerom ako pri ohybe (zadaný polomer vnútri, o hrúbku väčší zvonka). Platí, keď medzi oboma zaobleniami ostane rovná časť steny (hĺbka väčšia ako dva polomery a hrúbka); inak ostáva ústie ostré ako doteraz.
- **Plechy: čiara ohybu končí na výreze.** Keď výrez nakreslený na rozvine (otvor alebo zárez do obrysu) pretne ohyb, čiara ohybu v rozvine aj v DXF sa pri ňom skončí a pokračuje za ním; ohyb sa v zozname počíta stále raz.
- **Plechy: pole a zrkadlenie stien.** Príruba na hrane (aj lem a stena s vráteným okrajom) sa dá vybrať do Lineárneho poľa, Kruhového poľa a Zrkadlenia. Každá kópia je skutočná stena na hrane platne, kam dopadne: ohne sa, je v rozvine aj v DXF s čiarou ohybu. Rad jazýčkov pozdĺž hrany, steny dookola štvorcovej platne, stena zrkadlená na druhú stranu.
- **Plechy: šikmý ohyb podľa čiary.** Čiara ohybu už nemusí byť kolmá na strany platne, ktoré pretína: dá sa ohnúť lichobežníková platňa aj obdĺžnik šikmou čiarou. Konce ohybu sú presné skrutkové plochy, takže teleso rozvinuté späť dá pôvodný obrys.
- **Plechy: stena na strane, ktorú pretína ohyb.** Po ohybe podľa čiary sa dá stena postaviť aj na kusy bočných strán po oboch stranách ohybu; doteraz program takú hranu odmietol.
- **Plechy: medzera vo vnútornom rohu sleduje ohyb.** Keď sa po pridaní stien zmení hrúbka plechu alebo polomer, medzera vo vnútornom rohu sa prispôsobí; doteraz ostala pôvodná a steny sa mohli znova prekryť.
- **Plechy: súmerné lemy v rohu zapustených stien.** Návratové lemy na stenách „materiál dnu/von“ sa v rohu stretnú úkosmi po uhlopriečke; po predošlej oprave medzi nimi ostávala medzera.
- **Rýchlosť: pole prelisov a žalúzií.** Mriežka 40 žalúzií: 13,8 s → 1,0 s. Inštancie sa robia dvoma spoločnými operáciami namiesto štyroch za každú žalúziu.
- **Rýchlosť: MCP.** Server si pamätá postavený model po prvkoch ako okno programu; `get_model` na diele s mriežkou 15 s → 0,1 s, každý ďalší krok prestavia len to, čo sa zmenilo.
- **Plechy: návratový lem na zapustených stenách.** Krabica so stenami „materiál dnu/von“ a návratovým lemom hlásila kolíziu lemov v rohoch. Lemy teraz dostanú v rohoch medzeru a stoja na konci steny s ohybom von.
- **Plechy: pole z poľa prelisov.** Značky v rozvine má každá inštancia aj pri poli z poľa; doteraz boli len z prvého poľa.
- **Plechy: pole prelisov a žalúzií.** Prelis a žalúzia sa dajú opakovať poľom a zrkadlením (vetracia mriežka zo žalúzií); doteraz to program odmietol. V rozvine je vyznačená každá inštancia.
- **Plechy: vnútorný roh pre všetky steny.** Medzeru a úkos vo vnútornom rohu platne dostanú aj lemy, šikmé steny a steny v polohe „materiál dnu/von“, nielen kolmé steny s ohybom von.
- **Plechy: lemy dookola.** Lemy na susedných stranách platne dostanú v rohu úkos 45°; doteraz program hlásil, že lem vchádza do plechu.
- **Plechy: úkosové lemy s poľom otvorov.** Dva úkosové lemy, ktoré sa v rohu stretnú, sa v telese zliali do jedného kusu; keď diel mal aj pole otvorov alebo zaoblenie, rozvin položil kus lemu na nesprávnu stranu. Opravené, a rozvin z telesa sa odteraz porovnáva s rozvinom z prvkov plechu: keď nesedia, výrezy sa ohlásia ako nerozvinuté namiesto zlého výkresu.
- **Plechy: kontrola dvoma cestami.** Rozvin každého z 51 kontrolných dielov sa počíta dvakrát nezávisle (z prvkov plechu a rozvinutím hotového telesa) a porovnáva sa obrys, otvory a čiary ohybov vrátane polohy. `export_flat_pattern` má na to `from_body`.
- **Plechy: steny vo vnútornom rohu platne.** Stena pridaná vedľa steny vo vnútornom rohu (L, U výrez) dostane spolu s ňou medzeru a úkos 45°; doteraz program len hlásil, že sa diel nedá vyrezať.
- **Plechy: rozvin so zatvorenými rohmi.** 3D rozvin dielu so zatvorenými rohmi sa kreslil rozbitý (biele trojuholníky) a obrys v DXF sa v rohoch vracal sám po sebe. Teraz je obrys čistý a v rohoch sú zárezy.
- **Plechy: kontrola 40 bežných dielov.** Objem rozvinutého telesa sa porovnal s plochou DXF krát hrúbka. Opravené tiché chyby: pásik pridaný vysunutím v rovine plechu v rozvine chýbal; výrez mimo plechu sa do DXF dostal ako otvor; zárez cez okraj bol v DXF ako samostatná slučka cez obrys, teraz je súčasťou obrysu.
- **Plechy: nové hlásenia.** Výrez, ktorý nič neuberá, to povie. Rozvin hlási, keď časť telesa nie je plech danej hrúbky a v rozvine nie je. Dve steny vo vnútornom rohu platne majú vlastné hlásenie s radou (medzera pri rohu).
- **Plechy: drobnosti z preklikania.** Lem má v paneli medzeru medzi vrstvami rovnako ako v dialógu (doteraz polovicu); nápoveda pri lemu bez vybranej hrany menuje Lem, nie prírubu; skica výrezu z rozvinu sa na ohnutom diele nekreslí ani keď je vybraná.
- **Plechy: zaoblený prelis.** Prelis má polomer hrán: dno prechádza do stien oblúkom (šošovka, zaoblený prelis ľubovoľného obrysu).
- **Plechy: výstuhy cez ohyb.** Stena na hrane môže mať výstuhy (počet, šírka, hĺbka), rovnomerne rozložené po dĺžke. V rozvine a DXF sú vyznačené na vrstve FORM.
- **Plechy: výrez na rozvine.** Čo sa pridá na rozvinutom plechu (výrez, zaoblenie rohov, pole), ostáva na rozvine: je v DXF a na ohnutom diele nie je. Doteraz taký výrez v DXF chýbal a po ohnutí potichu zmizol alebo rezal na nesprávnom mieste.
- **Plechy: stena pridaná po rozvinutí.** Stena alebo otvor pridané po tom, čo bol plech raz rozvinutý a znova ohnutý, sa rozvinú tiež; doteraz ostala taká stena v rozvine ohnutá.
- **Rýchlosť: polia otvorov.** Pole s mnohými inštanciami sa robí jednou operáciou namiesto jednej za každú inštanciu. Pole 153 otvorov na plechovej krabici: 5,3 s → 0,9 s; rozvin toho istého dielu 9,8 s → 1,3 s.
- **Oprava rozvinu: vzory a zaoblenia.** Pole otvorov (lineárne, kruhové, zrkadlenie) a zaoblené rohy platne v rozvine a DXF chýbali: z poľa ôsmich otvorov bol v DXF jeden a program na to neupozornil. Teraz sú v rozvine všetky, aj na rovnej platni bez ohybov.
- **Oprava:** dlhšie poznámky v paneli Parametre boli orezané (bolo vidno len časť textu).
- **Plechy: rozvin zvinutých dielov a kužeľov.** Rozvin tela zvládne zvinutý plech bez rovnej plochy (časť rúry) aj zvinutý kužeľ (lievik), ak sú otvorené. Ohyb môže mať aj viac než 180°.
- **Plechy: krabica jedným krokom.** Príruba na hrane bez vybranej hrany postaví steny na všetkých stranách platne; pole Vrátený okraj pridá okraje s úkosom 45° v rohoch. Pri Základnej prírube sa dá zadať skrátenie ohybu namiesto K-faktora.
- **Plechy: žalúzia, ostré ohyby, poloha okraja.** Prelis má tvar Žalúzia (obdĺžnik vyklopený pozdĺž dlhej strany). Rozvin tela zvládne ostré ohyby bez polomeru. Stena na konci inej steny môže mať polohu Materiál dnu alebo von. MCP: `form` má `shape` a `reverse`.
- **Plechy: Prelis.** Nové tlačidlo vtlačí do plechu tvar podľa uzavretej skice (jamka, výstupok, panel). Rozvin ostáva celý a obrys prelisu je v DXF vo vrstve `FORM`. MCP: `form`.
- **Plechy: výrez cez ohyb.** Výrez, ktorý zasahuje z platne cez ohyb do steny, je v rozvine a DXF správne dlhý (rozvinie sa s ohybom). Predtým sa vzal tak, ako bol nakreslený, a v rozvine bol dlhší, než mal byť.
- **Plechy: rozvin importovaného dielu.** Rozvin a Export DXF fungujú aj na diele bez základnej príruby (STEP), ak je to jeden plech rovnakej hrúbky s ohybmi s polomerom. K-faktor sa nastavuje pri Rozvine. MCP `flat_pattern` má `k_factor`.
- **Oprava MCP:** export STEP vypisoval poznámku jadra na štandardný výstup a rozbil tým odpoveď servera.
- **Plechy: odľahčenie ohybu.** Zapustená stena má pole Šírka odľahčenia: vedľa konca ohybu sa platňa vyreže na zadanú šírku. S nulou ostáva nárez, ktorý je v rozvine a DXF (vrstva `CUT`). MCP `edge_flange` má `relief`.
- **Plechy: poloha steny.** Príruba na hrane platne môže stáť s materiálom dnu (vonkajší rozmer dielu = rozmer platne), s materiálom von alebo s ohybom von. Susedné steny sa v rohu samy skrátia. Klik na skrátenú hranu doplní medzery. MCP `edge_flange` má `position`.
- **Plechy: úkos na koncoch steny.** Príruba na hrane vie zrezať konce steny šikmo (napríklad 45°), aby sa vrátené okraje susedných stien stretli v rohu. Rozvin a DXF s tým počítajú. MCP `edge_flange` má `mitre_start` a `mitre_end`.
- **Plechy: Presadenie.** Nové tlačidlo urobí na platni schod podľa čiary: dva protismerné ohyby so zadaným presadením, uhlom a polomerom. Rozvin má obe čiary ohybu. MCP `sketched_bend` má parameter `jog`.
- **Plechy: stena na boku steny, údaje o ohyboch, kontroly.** Príruba na hrane sa dá postaviť aj na bočnú hranu steny (záložka za roh). Rozvin vypíše pri každom ohybe smer, uhol a polomer a DXF ich má ako text vo vrstve `BEND_TEXT`. Program upozorní, keď stena vojde do plechu alebo keď sa rozvin prekrýva sám so sebou. MCP `edge_flange` má `wall_side`, `export_flat_pattern` vracia `bendList` a `overlapping`.
- **Plechy: Ohyb podľa čiary.** Platňa sa ohne pozdĺž čiary nakreslenej na jej ploche (uhol, polomer, ktorá strana, ktorým smerom). Rozvin si necháva obrys platne a čiara je čiarou ohybu; steny a otvory pridané po ohybe sú v rozvine na správnom mieste. MCP `sketched_bend`.
- **Plechy: zatvorenie rohov.** Príruba na hrane vie pokračovať po vonkajšiu plochu steny na susednej strane platne (voľba Zavrieť rohy k susedným stenám). MCP `close_corners`.
- **Plechy: Lem.** Prehnutie okraja o 180° naspäť na seba, s dĺžkou a medzerou medzi vrstvami; v rozvine aj DXF.
- **Plechy: steny na koncoch plechu kresleného z hrany** (L, U, Z), vrátane medzier, stien na stenách, otvorov a rozvinu.
- **Plechy: zatvorenie rohu** zápornou medzerou (stena dlhšia než hrana); K-faktor aj pri platni; rozvinutý plech ukazuje čiary ohybov a panel jeho rozmer, počet ohybov a otvorov. MCP `edge_flange`: `sheet_end`, `angle` 180.
- **Plechy: otvory v stenách v rozvine, viac stien na hrane.** Odobratie a Diera kolmo cez rovnú časť steny sú v rozvine aj v DXF; na jednej hrane môže stáť viac užších stien vedľa seba.
- **Plechy: stena na stene a užšia stena.** Príruba na hrane sa dá postaviť na voľný koniec inej steny (tvar Z, vrátený okraj) a medzerami na koncoch zúžiť na časť hrany. Rozvin a DXF s tým počítajú. MCP `edge_flange` s `parent`, `start`, `end`.
- **Plechy: Príruba na hrane.** Stena so skutočným ohybom na rovnej hrane platne: výška, uhol, polomer ohybu, smer. Rozvin a DXF ju obsahujú aj s čiarou ohybu. Doteraz sa stena k platni dala pridať len druhou základnou prírubou, čo dalo ostrý roh bez ohybu. MCP: `edge_flange`.
- **Prevody medzi kĺbmi.** Kĺb môže poháňať iný kĺb v zadanom prevode: ozubené kolesá (otočný–otočný), skrutka s maticou (otočný–posuvný), hrebeň s pastorkom (posuvný–otočný); prevody sa radia za sebou. Pohyb hnaným kĺbom pohne hnacím. Ukladá sa so zostavou; MCP `set_joints` s `driver` a `ratio`.
- **Zastaviť pri kolízii** (karta Pohyb): kĺb, ktorým sa hýbe ručne, zastane tesne pred dotykom; rýchly pohyb prekážku nepreskočí.
- Pohyb medzi pózami sa plynulo rozbieha a dobieha; póza sa dá posunúť v poradí (Skôr, Neskôr).
- **Kolízie pri pohybe.** Kým sa kĺby hýbu, komponenty, ktoré do seba narážajú, sú červené a stavový riadok ich pomenuje; dvojica spojená kĺbom sa nepočíta. Vypína sa tlačidlom Kolízie na karte Pohyb.
- **Vyhodnotenie → Prieniky**: všetky dvojice komponentov zostavy, ktoré do seba zasahujú. MCP: `collisions`.
- **Rameno sa ťahá za koniec (inverzná kinematika).** Potiahnutie článku, ktorý nesú aspoň dva kĺby, dopočíta všetky kĺby nad ním tak, aby chytený bod išiel za kurzorom, v rámci medzí a dosahu. S Ctrl sa hýbe len vlastný kĺb článku. MCP: `reach`.
- **Pózy a prehratie pohybu.** **Uložiť pózu** si zapamätá hodnoty kĺbov; pózy za sebou tvoria pohyb, ktorý **Prehrať pohyb** prejde od prvej po poslednú (každá póza má čas na dosiahnutie). Póza sa dá premenovať, prejsť do nej, prepísať terajšími hodnotami a zmazať. Ukladajú sa so zostavou.
- Komponent na kĺbe sa dá ťahať myšou priamo na modeli: kĺb ide za kurzorom po svoje medze.
- Kĺby a pózy majú vlastnú kartu **Pohyb**; karta Zostava sa znova zmestí do okna.
- MCP: `save_pose`, `go_to_pose`, `remove_pose`.
- **Pohyb v zostave: kĺby.** Pribudli **Otočný kĺb** a **Posuvný kĺb**: klik na plochu komponentu, ktorý stojí (valcová dá os, rovinná priamku cez svoj stred), a na komponent, ktorý sa hýbe. V paneli Parametre má kĺb posúvač, presnú hodnotu, medze a **Prehrať**; model sa hýbe naživo a krok späť vráti celé potiahnutie. Kĺby za sebou tvoria rameno: čo visí na článku, ide s ním. Ukladajú sa so zostavou.
- MCP: `add_joint`, `set_joints` a `remove_joint`; stav dokumentu vracia aj kĺby, takže program zvonka vie rameno postaviť a nastaviť mu pózu jedným volaním.
- Knižnica má rozbaľovacie skupiny: kliknutím na nadpis sa skupina zbalí alebo rozbalí a program si pamätá, ktoré boli otvorené.
- Knižnica je rozdelená na kapitoly: **Spojovací materiál** (skrutky, matice, podložky, kolíky a perá, poistné krúžky), **Ložiská a jednotky**, **Konštrukčné profily** a **Pohony**; pod nimi Moje diely.
- Pohony: **krokové motory NEMA 17, 23 a 34** (príruba, rozstup dier a osadenie podľa NEMA ICS 16; dĺžky tela s prídržným momentom) a **servomotory s prírubou 40, 60 a 80 mm** (100 W až 1 kW; menovitý moment, otáčky a výkon). Dialóg veľkosti ukazuje moment, otáčky a výkon. Sú to typické hodnoty veľkosti, nie údaje jedného výrobcu.
- Pohony: **planétové prevodovky** veľkostí 40, 60, 80 a 120 s prevodmi 3 až 100 (jeden a dva stupne); pri každej prevod, dovolený moment na výstupe a účinnosť.
- **Návrh pohonu** (karta Vyhodnotenie): zo záťaže (otáčavá, hmota na guľôčkovej skrutke, hmota na remeni alebo hrebeni), rýchlosti, času rozbehu a bezpečnostného súčiniteľa vypočíta moment a otáčky na hriadeli a vypíše motory z knižnice, priamo alebo s prevodovkou, ktoré záťaž utiahnu: potrebný moment motora, vyťaženie, otáčky a pomer zotrvačností. Je to prvý odhad z typických menovitých hodnôt.
- Knižnica: **Moje diely**. Vlastné diely (`.ctrl3d`) a telesá (STEP, BREP) sa do knižnice pridajú tlačidlom **Pridať vlastné diely…** alebo **Pridať otvorený diel**, voliteľne do kategórie. Dvojklik diel vloží do otvorenej zostavy alebo ho otvorí; pravé tlačidlo ponúkne odstránenie, otvorenie priečinka knižnice a obnovenie.

## 0.2.0

### Diely
- Inteligentná kóta: priama vzdialenosť dvoch bodov, vzdialenosť bodu od čiary a dvoch rovnobežných čiar, uhol dvoch čiar; kóta medzi dvoma vecami vznikne kliknutím na druhú z nich.
- Kóty od rovných hrán modelu v skici: vzdialenosť bodu, kružnice a rovnobežnej čiary od hrany, uhol čiary k hrane.
- Šikmá čiara sa dá okótovať aj vodorovne alebo zvisle, podľa miesta textu; text kóty sa dá presunúť myšou.
- Meranie kruhovej hrany ukáže aj obvod alebo presnú dĺžku oblúka.
- Skica nakreslená na ploche telesa sleduje túto plochu a kóty od rohov a hrán modelu sledujú model, keď sa teleso zmení.
- Slabé pomocné čiary pri kreslení, keď je kurzor v jednej úrovni s existujúcim bodom.
- Riadené kóty: kóta niečoho, čo je už určené, sa pridá v zátvorke, rozmer len ukazuje a sleduje geometriu; dá sa prepnúť v paneli Parametre.
- Určenosť skice: geometria držaná kótami a väzbami je tmavá, voľná modrá; stavový riadok ukazuje, či je skica plne určená a koľko voľností ostáva.
- Prvá kóta v novom diele prispôsobí skicu zadanému rozmeru a zobrazí ju na celé okno (dá sa vypnúť).
- Meranie na modeli: Inteligentná kóta mimo skice meria hrany, rohy a plochy dielu aj zostavy.
- Export STL pre 3D tlač (aj cez MCP nástroj `export_stl`).
- Duplikovanie skice, referenčnej roviny a prvku zo skice.
- Rebro: tenká stena od otvorenej čiary skice po teleso.
- Plechy: Základná príruba ohne plech podľa otvorenej reťaze čiar (alebo spraví rovnú platňu z uzavretého obrysu), Rozvin ukáže plech rozvinutý do roviny s dĺžkou podľa K-faktora a rozvin sa dá uložiť ako DXF s čiarami ohybov; otvory a výrezy urobené kolmo cez rovnú plochu ohnutého plechu sa prenesú do rozvinu aj do DXF (aj cez MCP nástroje `base_flange`, `flat_pattern`, `export_flat_pattern`).
- Zvárance: Konštrukčný profil položí rúrku, uholník alebo tyč pozdĺž každej čiary skice, v rohoch ich zreže na pokos a profil končiaci na boku iného skráti po jeho stenu; Rezací zoznam ukáže dĺžky, uhly rezov a počty kusov a uloží ich do CSV (aj cez MCP nástroje `structural_member`, `cut_list`).
- Závity: prvok Závit reže skutočnú skrutkovicovú drážku; Diera vie závitovú dieru (menovitý priemer a stúpanie, predvoľby M3 až M20). Závit má vlastné tlačidlo na karte Prvky s dialógom (rozmer M3 až M24, stúpanie, dĺžka, závit na čape alebo v otvore).

### Zostavy
- Ťahanie komponentu má živý náhľad aj vo veľmi veľkej zostave: posúva sa len časť siete, ktorá komponentu patrí (a komponentom, ktoré s ním vezmú väzby), a len tá sa posiela na grafickú kartu. Zostava sa skladá nanovo až po pustení tlačidla.
- Kliknutie v zostave vždy vyberie komponent pod kurzorom; predtým kliknutie blízko hrany vybralo hranu a s komponentom sa nedalo nič robiť.
- Väzba Dotyčnica: oblá plocha na rovnej alebo pri inej oblej, aj zvnútra.
- Inštalátor pre Windows (`ctrl3D-X.Y.Z-windows-x64-setup.exe`): ponuka Štart, voliteľná ikona na ploche, odinštalovanie; inštaluje sa aj bez práv správcu.
- Import z FreeCAD je pri telesách s dlhou históriou mnohonásobne rýchlejší: každý prvok sa overuje oproti telesu, ktoré FreeCAD uložil po predchádzajúcom prvku, namiesto stavania celej histórie od začiatku pri každom overení (teleso s 80 prvkami: 51 s → 4,7 s). Celá história sa na konci overí ešte raz.
- Veľké zostavy: skrytie, zobrazenie a presun komponentu sú niekoľkonásobne rýchlejšie. Skladanie zostavy už nepočíta plochy cez všetky trojuholníky pri každom komponente a nekopíruje sieť každého komponentu; strom nekreslí tú istú ikonu pre každý riadok znova; sieť sa do okna presúva bez kópie a na grafickú kartu sa zapisuje vo vláknach priamo do jej pamäte.
- Knižnica: každý diel má v zozname obrázok, väčší náhľad v bubline a v dialógu veľkosti (obrázky kreslí `tools/toolbox_previews.py`).
- Diel sa po úprave stavia len od prvku, ktorý sa zmenil: teleso po každom prvku ostáva v pamäti z predchádzajúceho stavania. Zmena posledného prvku dlhej histórie tak stojí jeden prvok, nie všetky.
- Zostavy: sieť každého dielu a telesa sa ukladá do vyrovnávacej pamäte na disku (priečinok cache používateľa), takže opätovné otvorenie veľkej zostavy nečíta a nesieťuje každý súbor znova; zmenený súbor sa sieťuje nanovo, siete staršie ako dva mesiace sa mažú. Presné teleso sa načíta až pri exporte.
- Veľké modely: kliknutie na model s miliónmi trojuholníkov už nezamŕza. Výber sa hľadá len v malom okolí kurzora (vo vláknach) a zvýraznenie vybranej plochy sa kreslí z vlastného malého zásobníka, takže sa po každom kliknutí neposiela celý model nanovo na grafickú kartu. Vo veľmi veľkej zostave (nad milión trojuholníkov) sa ťahaný komponent presunie až po pustení tlačidla.
- Ovládanie: držanie pravého tlačidla myši a ťahanie posúva pohľad (ak pravé tlačidlo nemá v nastaveniach inú úlohu); krátke kliknutie pravým v skici ďalej ukončí reťaz čiar.
- Knižnica normalizovaných dielov (Toolbox) v paneli Knižnica: skrutky (šesťhranná hlava s plným aj čiastočným závitom, valcová, polguľatá a zápustná hlava, drážka, nastavovacie, závitová tyč), matice (aj nízka a poistná), podložky (aj veľká a pružná), kolíky, perá, poistné krúžky s očkami, guľkové ložiská s guľôčkami a klietkou (priemer a počet guľôčok podľa katalógu), vkladacie ložiská UC a jednotky UCP, UCF, UCFL, UCT, so závitmi; profily IPE, HEA, HEB, UPE, UPN, L rovnoramenné aj nerovnoramenné, jäkle a rúry sa pridajú ako skica na vysunutie; norma ISO alebo DIN sa vyberá v nastaveniach (aj cez MCP nástroje `toolbox_list`, `toolbox_part`).

### Program
- Windows na notebooku s dvoma grafickými kartami: program si pýta výkonnú kartu (NVIDIA, AMD) namiesto karty v procesore, na ktorej ho Windows inak spustí.
- Render je rýchlejší: strom na hľadanie trojuholníkov sa delí podľa plochy obálok, lúč prezerá bližšiu vetvu prv a údaje na prienik sú uložené husto (na skúšobnej scéne 275 → 140 ms na prechod).
- Render: voľba **Vyhladiť zrno** (zapnutá) spriemeruje svetlo medzi susednými bodmi tej istej plochy, nikdy cez hranu; 16 vzoriek tak vyzerá ako stovky bez nej. Čím viac vzoriek, tým menej vyhladzuje.
- Render veľkého modelu (nad 300 tisíc trojuholníkov) sa otvorí hneď: použije sieť, ktorá je na obrazovke, namiesto prepočítania celého modelu na jemnejšiu, a triedenie modelu pre lúče beží vo vláknach na pozadí (v okne je zatiaľ „Pripravujem model…").
- Render už nezamŕza okno: strom sa stavia a obraz sa pripravuje vo vlákne renderu, prechod sa dá prerušiť v strede (Stop a Zavrieť nečakajú na koniec prechodu, ktorý pri 4K trvá dlho) a jedno jadro ostáva voľné pre okno.
- Zelená fajka v 3D okne potvrdí rozrobenú prácu a zruší výber; výber zruší aj klik do prázdna.
- Ponuka pravého tlačidla v strome: úprava, premenovanie, duplikovanie, potlačenie, zmazanie.
- Základné roviny sa po prvej skici skryjú (dá sa vypnúť).
- Zobraziť všetko vycentruje model a vyplní ním okno.
- Ikony prvkov v strome sú viditeľné aj pri rozbalených prvkoch a rovinách.
- Fotorealistický render (karta Render > Finálny render): sledovanie dráh svetla so štúdiovým osvetlením, mäkkými tieňmi, odrazmi, podlahou a vzhľadom podľa materiálu; obrázok sa postupne čistí a dá sa uložiť ako PNG (aj cez MCP nástroj `render`).

## 0.1.0

Prvé očíslované vydanie. Testovacie zostavenie pre Windows; Linux a macOS sa zatiaľ zostavujú len v CI.

### Diely
- Skica: čiary, obdĺžnik, kružnica, oblúk, drážka, orezanie, zaoblenie rohu, odsadenie, zrkadlenie, konštrukčné čiary; kóty a väzby (vodorovne, zvisle, rovnobežne, kolmo, rovnaké, sústredne, dotyčnica, na čiaru); skica na ľubovoľnej rovnej ploche a na referenčnej rovine.
- Prvky: vysunutie, odobratie, rotácia, ťahanie po dráhe, spojenie profilov, diera (obyčajná, s valcovým a kužeľovým zahĺbením), zaoblenie, skosenie, škrupina, úkos, lineárne a kruhové pole, zrkadlenie, referenčná rovina.
- Materiál, farba, objem, hmotnosť, meranie.

### Zostavy
- Komponenty z dielov, zostáv a súborov STEP; väzby zhodné, vzdialenosť, sústredné, rovnobežné, kolmé, uhol; ťahanie komponentov myšou.
- Import STEP, export STEP dielu aj zostavy.
- Import z FreeCADu (.FCStd) vrátane histórie prvkov, kde sa dá previesť.

### Program
- Zobrazenie cez grafickú kartu, viac otvorených dokumentov.
- Okno nastavení: zobrazenie, farebné schémy, jazyk, jednotky (mm, palce), skica, myš, klávesové skratky.
- Malý panel s príkazmi pri kliknutí v 3D okne.
- Jazyky: angličtina, slovenčina, čeština, nemčina, poľština, maďarčina, francúzština, španielčina, taliančina.
- MCP server pre ovládanie AI agentom.

### Známe obmedzenia
- Chýba rebro, väzba dotyčnica v zostavách, plechy, zvárance a finálny render.
- Skica nie je naviazaná na plochu, na ktorej vznikla: keď sa plocha posunie, skica ostane.
- Preklady okrem slovenčiny a angličtiny neprešli kontrolou rodeného hovoriaceho.
