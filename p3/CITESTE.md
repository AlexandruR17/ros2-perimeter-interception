# SAII4.0 · P3 · Interceptarea autonomă a amenințărilor fizice în perimetre militare folosind ROS 2 și Nav2

- **Nume și prenume:** Rizea Marian-Alexandru
- **Program:** ISII
- **Proiect:** individual
- **Misiunea (din P1):** apărarea perimetrului bazei fictive FOB-3. Senzorul de gard sau lidarul
  semnalează trecerea gardului, urmărirea confirmă persoana, IFF o declară ostilă, un UGV este alocat
  și se interpune între ea și depozitul de muniție, o somează prin difuzor, menține contactul, cere
  personal, predă persoana celui mai apropiat militar din grupa de intervenție rapidă (GIR) după
  confirmarea operatorului și revine la patrulare.
  Al doilea UGV păzește obiectivul tot timpul. Sistemul este non-letal: robotul nu capturează.
- **Pasul din P2 refolosit:** pasul 5, „Interceptează" (`noduri/pas.py`), cu verificarea poziției de
  blocare din pasul 6.
- **Modul:** gazebo (simularea proprie: lumea FOB-3, doi UGV cu Nav2 și cei cinci militari GIR de la
  posturile lor, pornită prin `LANSARE`)
- **Componenta inteligentă:** nivelul 1, o decizie deterministă cu scor: dintre incidentele deschise
  alege pe cel cu marja estimată cea mai mică și UGV-ul care ajunge primul în poziția de blocare,
  penalizând UGV-ul care păzește obiectivul.

> Titlurile de mai jos sunt cele din kit, în aceeași ordine. `./impacheteaza.sh 1` cere secțiunile 1–3,
> `./impacheteaza.sh 2` secțiunile 1–4, `./impacheteaza.sh 3` toate.

## 1. Misiunea și pașii

**Ce este o misiune.** O misiune este un incident de securitate cu mai multe persoane: în aceeași
misiune, două sau trei persoane trec gardul la momente diferite, prin breșa de nord (30.5, 27.2) sau
prin cea de vest (0.8, 9.5), și merg în același timp spre depozitul de muniție (20.5, 9.2). Lista lor
este în `date/scenarii.json`: fiecare **sarcină** este un intrus, cu breșa, ruta, secunda alarmei
(`alarma_s`, față de începutul misiunii) și viteza de mers. Cei doi UGV sunt doar doi, deci incidentele
se rezolvă pe rând, iar unul dintre roboți păzește obiectivul cât timp celălalt interceptează. Exact
de aici vine decizia măsurată la secțiunea 5: ce incident se tratează întâi și cu care robot.

**Coordonatorul** (`noduri/misiune.py`) înlănțuie pașii misiunii din P1:

| Pasul din P1 | Unde este în P3 | Măsurat |
|---|---|---|
| 1–2. trecerea gardului, detecția și urmărirea persoanei | nodurile reale `tracker` și `iff`, pe detecțiile emulate | nu, este starea pe care o citește misiunea |
| 3. alocarea: ce robot pleacă, ce incident urmează | decizia misiunii (`alege_referinta` / `alege_inteligent`), transmisă alocatorului pe `/c2/tasking` | nu direct; efectul ei se vede în măsurători |
| 4–5. apropierea și interceptarea | `noduri/pas.py`, pasul din P2 | **da**, ca la P2 |
| 6. somația și menținerea contactului | tot în `noduri/pas.py`: condiția de succes cere ca alocatorul să fi trecut la WARN sau CONTACT | **da** |
| 7–8. cererea de personal, sosirea militarului GIR, confirmarea operatorului, predarea, revenirea la patrulare | `noduri/pas_predare.py` | **da**, pas nou în P3 |
| după P1: izolarea persoanei în clădirea de detenție și preluarea breșei de către un militar | starea finală a misiunii (`incheie`, `noduri/final.py`) | nu ca pas; este condiția de încheiere a misiunii |

**Ce rulează pentru o sarcină.** `executa_sarcina(s)` leagă sarcina de track-ul urmăritorului, apoi
rulează cei doi pași măsurați, în ordine: întâi interceptarea, apoi predarea. Sarcina este reușită
numai dacă ambii pași sunt confirmați. Dacă interceptarea nu este confirmată, predarea nu mai
pornește, iar misiunea trece la `trateaza_esec` (secțiunea 4).

**Legarea sarcinii de track.** Urmăritorul numerotează ținte (T1, T2, …), nu persoane. Misiunea leagă
o sarcină de prima țintă nouă apărută la cel mult 12 m de breșa sarcinii, dintre sarcinile a căror
alarmă a trecut deja. Se folosesc numai poziții estimate, niciodată cele adevărate.

**Când este misiunea completă.** Sarcinile confirmate nu mai sunt de ajuns. O persoană predată
militarului este încă în mijlocul bazei, iar gaura prin care a intrat este tot gaură: următorul intră
pe acolo la fel. Misiunea este `COMPLETA` numai dacă sarcinile au fost confirmate **și** starea
finală este `SECURIZAT`, adică toate patru deodată, verificate pe lume și nu pe sarcini:

1. **niciun ostil liber în perimetru** — orice țintă ostilă dinăuntrul gardului este fie în custodie,
   fie a ieșit;
2. **fiecare persoană oprită este izolată** — `Custody.DETAINED`, adică escorta chiar a dus-o în
   clădirea de detenție, nu doar a preluat-o de la robot;
3. **fiecare breșă folosită este ținută de un om** — un militar GIR la post în dreptul ei, înăuntrul
   gardului și cu fața spre afară, ținută douăzeci de secunde, de unde se consideră preluată
   (`/perimeter/breaches_held`);
4. **obiectivul a rămas păzit tot timpul și ambii UGV sunt înapoi în patrulare**.

Dacă o persoană rămâne neservită (a ajuns la depozit sau nu a mai fost găsită), misiunea este
`PARTIALA`; dacă legătura radio cu un robot se pierde, misiunea se oprește în stare sigură (`OPRITA`).
Dacă sarcinile au fost confirmate dar baza nu a fost securizată, misiunea trece pe `PARTIALA`, cu
motivul care spune care condiție a lipsit.

**De ce sunt în coloane separate.** În `rezultate/misiuni.csv` stau și `rezultat`, și `stare_finala`,
cu `izolati` și `brese_preluate` ca „2/2" și cu `t_securizat_s`. Una măsoară decizia, cealaltă
logistica de după ea. Dacă o misiune se pierde fiindcă un militar a mers încet spre clădirea de
detenție, vreau să se vadă negru pe alb că nu regula care a ales ordinea a greșit; altfel comparația
de la secțiunea 6 ar putea fi contestată de oricine.

**Cât se așteaptă.** Starea finală se verifică la sfârșitul misiunii, după ce durata ei a fost deja
măsurată, deci așteptarea nu umflă durata. Escortarea și militarul trimis la breșă pleacă în timpul
misiunii și lucrează în paralel cu ea, așa că de așteptat rămâne numai coada: `stare_finala_s`, 90 s,
și se termină în clipa în care condiția e îndeplinită. O misiune deja pierdută nu este ținută în loc:
atunci starea finală este doar citită, o singură dată, și trecută în coloane ca informație.

**Jurnalul.** Fiecare schimbare de stare este trecută într-un jurnal: trecerea gardului, detecția,
verdictul IFF, decizia cu motivul ei, alocarea, blocarea cu marja, cererea de personal, sosirea
militarului, predarea, escortarea, izolarea, preluarea și fixarea breșei, eșecul, pierderea țintei,
reluarea incidentului, starea sigură și starea finală. Ies două fișiere, lângă rezultate și urmând
aceeași redirectare ca ele:

- `rezultate/misiuni_jurnal.csv` — un rând pe eveniment, în ordinea în care s-au petrecut:
  `serie,misiune,t_s,sursa,eveniment,subiect,detaliu`;
- `rezultate/misiuni_interventii.csv` — un rând pe intervenție, cu momentele de mai sus întoarse în
  durata fiecărei faze: `reactie_s` (de la alarmă la identificare), `asteptare_s` (cât a mai mers
  liber până i-a venit rândul), `interceptare_s` (cât i-a luat robotului să ajungă în față),
  `predare_s`, `izolare_s` și `total_s`.

`asteptare_s` este faza pe care o decide chiar ordinea incidentelor, și de aceea nu se numește timp de
decizie: în secundele acelea nu gândește nimeni, persoana merge. Pentru al doilea intrus dintr-o
misiune nominală iese în jur de 20 s, iar aceea este exact miza deciziei de la secțiunea 5.

Același jurnal se publică și viu, pe `/mission/state`, de unde îl ia centrul de comandă
(secțiunea 2): panoul din browser și fișierul predat sunt construite de aceeași funcție, deci nu pot
arăta cifre diferite pentru aceeași intervenție.

`reactie_s` iese aproape de zero, și nu e o scăpare: detecția este emulată (secțiunea 2), deci nodul
vede persoana la breșă din prima clipă în care intră. Faza rămâne în tabel pentru că aici s-ar vedea
întârzierea unui lanț de percepție real, dacă acesta ar înlocui emulatorul. Coloana `robot` nu vine
din scenariu, ci din alocarea pe care a făcut-o regula în timpul misiunii.

**Pașii nemăsurați.** `pregateste_misiunea()` aduce sistemul în starea de început: închide incidentul
anterior (ținte neutralizate, piste pierdute închise de operator cu `CLOSE <id>`), golește tasking-ul
C2 și așteaptă ca ambii UGV să fie din nou în patrulare, cu fix radio și fără nicio amenințare în
perimetru. Recuperarea de după eșec (secțiunea 4) este tot nemăsurată ca pas, dar timpul ei intră în
durata misiunii.

**Același start pentru fiecare misiune.** Tot în `pregateste_misiunea()`, UGV-urile sunt aduse la
primul punct al rutei lor de patrulare, adică exact unde le pune simularea la lansare, iar militarii GIR
la posturile lor. Cererea merge pe `/exercise/return_to_start`, fiecare răspunde pe `/exercise/at_start`,
iar misiunea începe doar când au ajuns toți. Înainte, fiecare misiune pornea de unde îi lăsase pe roboți
cea anterioară, iar locul acela depindea de regula de decizie: cu referința, LUP-2 rămânea des lângă
breșa de nord, pe unde intră primul intrus al misiunii următoare. Comparația măsura astfel și locul de
pornire, nu doar decizia. Rulările de dinaintea acestei schimbări nu se compară cu cele de după.

**Ce am schimbat la pasul din P2.** Trei lucruri, marcate cu „P3:" în `noduri/pas.py`:

1. ținta vine din sarcina curentă (`self.sarcina['track']`), nu mai este „prima țintă ostilă găsită",
   iar UGV-ul cerut de decizie (`self.sarcina['robot']`) este trimis alocatorului pe `/c2/tasking`,
   sub forma `ENGAGE T<track> <ugv>`;
2. în misiune, `pregateste()` nu mai închide incidentul anterior: starea de început o face misiunea;
3. pasul se încheie când UGV-ul este în poziția de blocare **și oprit**, în același moment. Înainte se
   încheia la prima clipă în poziție, verifica din nou după oprire și renunța dacă intrusul mai făcuse un
   pas, chiar cu 20 s rămase din timpul maxim. Acum continuă până ține poziția sau până expiră timpul.

Criteriul de succes nu s-a relaxat: aceeași poziție de blocare, măsurată pe pozițiile reale, aceeași
oprire confirmată din `/odom`, reverificate la sfârșitul pasului. Precondițiile, timpul maxim (dublul
ETA, între limitele din `noduri/pas.py`) și starea sigură au rămas aceleași. Schimbarea se aplică la fel
ambelor reguli de decizie. Rulările făcute înaintea ei nu se compară direct cu cele de după.

Tot în misiune, sarcina urmărește persoana, nu numărul: când urmăritorul unește trackul lidar al unui
intrus cu alerta care l-a anunțat, trackul lidar dispare, iar sarcina trece pe numărul alertei
(`noduri/urmarire.py`).

**Ce am adăugat în proiect.** Alocatorul (`interceptor_allocator`) a primit o intrare nouă,
`/c2/tasking`: `ENGAGE <track> [ugv]` pune o țintă prima în ordine și, când este numit un robot, îi dă
acelui robot ținta; `CLEAR` îi redă alocatorului propria ordine. Fără mesaje pe acest topic, alocatorul
se comportă exact ca la P2. Era necesar pentru că altfel decizia misiunii ar fi fost doar declarativă:
alocatorul își alegea singur cea mai urgentă țintă și ignora alegerea coordonatorului.

## 2. Ce este simulat, emulat sau exclus

| Element | Simulat (Gazebo / Nav2) | Emulat (nod, ce publică) | Exclus |
|---|---|---|---|
| UGV-urile LUP-2, LUP-3 | Gazebo Harmonic, tracțiune diferențială, lidar 2D, Nav2 + AMCL pe harta bazei | zgomotul odometriei (`odom_noise`) | al treilea UGV, robotul de transport |
| Baza FOB-3 | gardul, breșele, clădirile, depozitul, plus decorul (stâlpi de iluminat, poarta cu gheretă și barieră, parapeți, camioane parcate, antene, rezervoare), toate din `perimeter_defense_world` | — | relieful și vegetația detaliată; decorul are numai parte vizuală, fără coliziuni, ca să nu schimbe harta |
| Intrușii (2–3 pe misiune) | — | `noduri/emulator.py`: trasee A* de la breșă la depozit, viteze din `date/scenarii.json`; merg toți în același timp; nu trec prin UGV-ul aflat în fața lor | actorii animați din Gazebo; intrușii ca obstacole în costmap-urile Nav2 |
| Detecția persoanelor | — | `noduri/emulator.py`: `/perimeter/detections` (`DetectionArray`, reperul `map`, 10 Hz, zgomot 0,10 m) | senzorul de gard, detectorul lidar |
| Prin ce breșă a intrat cineva | — | senzorul de gard nu rulează cu detecție emulată, așa că breșa se deduce din locul în care ținta a fost văzută prima oară: cea mai apropiată breșă, dacă este la cel mult 12 m (`nearest_breach`). Aceeași deducție o face și misiunea când leagă sarcina de track | senzorul de gard propriu-zis (`/perimeter/fence_alert`); nodul militarilor îl ascultă totuși, ca să meargă și cu percepția întreagă |
| **Sursa de informație a deciziei** | — | pozițiile și vitezele estimate de `tracker` (filtru Kalman peste detecțiile cu zgomot) și pozițiile proprii ale UGV-urilor din `/fleet/transponders` (eroare circa 1 m) | — |
| Urmărirea, IFF, alocarea | nodurile reale `tracker`, `iff`, `interceptor_allocator` (contribuția mea) | — | — |
| Reacția intrusului la somație | — | se oprește la o avertizare (`/fleet/alerts`, ROBOT_WARNING) emisă la sub 3 m de el, de un UGV aflat la sub 5 m | ocolirea, ignorarea |
| Militarii GIR-1 ... GIR-5 | actori în Gazebo, ficși la posturile din `zones.yaml`, cu transponder și rapoarte radio (`soldier_controller`); pleacă când un UGV în contact cere personal, iar cel mai apropiat liber este trimis; unul este trimis și să țină breșa prin care s-a intrat, înăuntrul gardului la 1,5 m și cu fața spre afară, iar după 20 s de ținut breșa se consideră fixată | poziția intrușilor pe care îi văd: `/sim/actors/<id>/pose`, de la emulator, pentru că intrușii nu sunt actori | cei trei soldați în patrulare (`soldiers:=false`) |
| Cine are voie să plece la o breșă | predarea are întâietate: un militar pleacă la o breșă numai cât timp rămân liberi mai mult de `handover_reserve` (1) militari, iar dacă o predare nu mai găsește pe nimeni liber, unul este chemat înapoi de pe breșă — întâi cel de pe o breșă deja fixată | — | — |
| Confirmarea operatorului | — | `noduri/pas_predare.py` publică `HANDOVER T<id>` pe `/c2/ack` în numele operatorului (`confirmare:=auto`); cu `confirmare:=manual` o dă un om | interfața grafică a operatorului |
| Legătura radio | canalul radio simulat (`radio_channel`), monitorul de legătură la bord | — | bruiajul |
| Echipa de intervenție din afara bazei (opțională, `INTERVENTIE=true`) | duba, cei doi cercetași (modele cu tracțiune diferențială) și cei trei militari (actori animați) sunt corpuri în Gazebo, iar nodul le citește pozițiile din simulare, nu le presupune | `reinforcement`: sirena (`/base/siren`), duba care intră pe drumul de acces și oprește în fața porții la secunda 30, trei militari care coboară în linie și intră pe poartă, doi roboți de cercetare care caută breșele pe o pistă la 1 m în afara gardului, raportează breșa găsită și cer un militar care o păzește până la fixare (`/perimeter/sealed`) | planificarea Nav2: duba și cercetașii merg pe geometria fixă din `reinforcement.py`, nu pe plan, ca să nu mai pun trei stive Nav2 pe aceeași mașină |
| Centrul de comandă (opțional, `PANOU=true ./1_mediu.sh`) | — | `perimeter_defense_dashboard`: harta bazei, pistele, contactele, alertele și **tabloul misiunii** citit de pe `/mission/state` — a câta misiune din serie, regula, ordinea incidentelor, faza fiecărei intervenții pe o bară la aceeași scară și starea finală; în browser pe http://localhost:2525, prin rosbridge | bateria și legătura radio ale UGV-urilor sunt simulate în panou și marcate ca atare |
| Escortarea la celulă | militarul care a preluat persoana o duce la clădirea de detenție și raportează `Custody.DETAINED`, apoi se întoarce la postul lui | persoana predată intră **în custodie**: nu mai este detectată din clipa predării (ca până acum), dar rămâne un corp în bază și merge pe unde merge escorta lui, până când aceasta raportează că este în celulă (`/sim/actors/<id>/escort`); abia atunci iese din simulare | — |
| Izolarea și breșa preluată | ambele intră în **starea finală** a misiunii (secțiunea 1): sarcina nu se mai încheie la predare, iar misiunea nu este `COMPLETA` dacă persoana nu a ajuns în clădirea de detenție sau dacă breșa nu a fost ținută de un om | — | — |
| Unde stă militarul care ține breșa | lângă gol, nu în el: la 1,5 m în interiorul gardului și lateral cu o jumătate de breșă plus atât, pe partea opusă obiectivului (`breach_watch_post`) | doi oameni la un metru sunt un singur ghem de puncte pentru lidar: santinela din gol prelua detecțiile celui care intra, pista ei era trasă pe intrus, iar pista deschisă de senzorul de gard rămânea pe linia gardului — adică nici măcar în bază — și murea acolo | — |
| Identificarea celui care trece pe lângă un militar | transponderul unui militar revendică o pistă numai cât pista merge odată cu el (`claim_drift`, 1,2 m); una care se depărtează e altcineva, iar potrivirea se anulează cu totul | militarul care ține breșa stă la 1,5 m în interiorul ei, adică exact pe unde intră lumea: fără regula asta, intrusul citea „al nostru" cât dura trecerea pe lângă el, ieșea dintre amenințări și primea o pistă nouă, iar sarcina rămânea legată de pista moartă | — |
| Preluarea breșei față de închiderea ei | militarul GIR raportează pe `/perimeter/breaches_held` breșa pe care o ține; închiderea drumului de intrare rămâne treaba echipei de intervenție (`/perimeter/sealed`, `INTERVENTIE=true`) | emulatorul intrușilor citește numai `/perimeter/sealed`, deci un militar la breșă nu schimbă traseul niciunui incident din scenariu | — |

Valorile adevărate (pozițiile reale ale intrușilor, timpii lor până la depozit) sunt publicate de
emulator pe `/sim/emulated/intrusi` și sunt citite **numai** de `evalueaza()`, la finalul fiecărei
misiuni. Testul `test_no_ground_truth.py` din pachet verifică faptul că nodurile de decizie ale
proiectului nu se abonează la aceste topicuri.

## 3. Cum se rulează

**De ce are nevoie mașina.** ROS 2 Jazzy, Gazebo Harmonic și Nav2, ca la curs, plus dependențele
declarate în `package.xml`-urile din `ws/src` (`python3-pil`, `python3-scipy`, `python3-numpy`,
`python3-yaml`), instalate o dată cu:

```bash
cd ws && rosdep install --from-paths src --ignore-src -y
```

Pe o mașină fără Gazebo (un container ROS simplu, o verificare în care se citește doar codul) cele
zece pachete se compilează oricum: `perimeter_defense_gz_plugins` anunță printr-un avertisment CMake
că nu construiește cele două plugin-uri și compilarea continuă. Nodurile, fișierele de lansare și
testele unitare merg; simularea propriu-zisă, nu.

Pașii standard. `1_mediu.sh` compilează singur pachetele din `ws/src` la prima pornire (circa 2 minute),
apoi pornește lumea FOB-3, cei doi UGV cu Nav2 și militarii GIR. Lăsați T1 deschis cât lucrați.

```bash
./0_verifica.sh                       # o dată: verifică mediul
./1_mediu.sh                          # T1: simularea; așteptați ca ambii roboți să se localizeze
./2_pas.sh 2                          # T2: pasul din P2, singur, ca verificare
./4_misiune.sh 3                      # T2: 3 misiuni nominale, regula de referință
./5_esec_misiune.sh 2                 # T2: 2 misiuni cu eșecul la mijloc
./6_compara.sh 5                      # T2: aceleași 5 misiuni, referință și inteligent, plus tabelul
```

Decizia inteligentă, separat: `DECIZIE=inteligent ./4_misiune.sh 3`.

Două lucruri specifice acestui proiect:

- **Între două rulări**, opriți ce a rămas de la rularea anterioară. Altfel pornirea se blochează la
  `Waiting messages on topic [/lup2/robot_description]`, portul 11811 rămâne ocupat, sau unul dintre
  cei doi UGV nu mai apare în simulare, deși nodurile lui pornesc și panoul îl arată pe `PATROL`.
  Ctrl+C în T1 nu este de ajuns: containerul Nav2 supraviețuiește uneori și scrie mai departe.

  ```bash
  pkill -9 -f m2_track.launch.py; pkill -9 -f "gz sim"; pkill -9 -f component_container_isolated; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f fast-discovery; sleep 3
  ```

  Verificați că nu a mai rămas nimic; comanda următoare nu trebuie să afișeze nicio linie:

  ```bash
  pgrep -a -f "gz sim|component_container_isolated|parameter_bridge|fast-discovery"
  ```

  Iar după pornire, că amândoi roboții chiar există în simulare, nu doar ca noduri:

  ```bash
  timeout 5 ros2 topic echo --once /lup2/odom > /dev/null && echo "lup2 exista"
  timeout 5 ros2 topic echo --once /lup3/odom > /dev/null && echo "lup3 exista"
  ```

- **Uneltele din linia de comandă** (`ros2 topic echo`, `rqt_graph`, `dovezi/colecteaza.sh`) au nevoie
  de aceleași setări DDS ca simularea, pentru că `config.sh` pornește un server de descoperire:

  ```bash
  export ROS_DISCOVERY_SERVER=127.0.0.1:11811 ROS_SUPER_CLIENT=true
  ```

  Scripturile kitului fac asta singure, prin `config.sh`.

O misiune nominală cu două sarcini durează circa două minute, din care pregătirea (readucerea ambilor
UGV în patrulare) poate lua singură până la un minut.

- **Echipa de intervenție din afara bazei**, care pleacă atunci când primul intrus este confirmat în
  interiorul gardului, este stinsă implicit și se pornește cu `INTERVENTIE=true ./1_mediu.sh`. Nodul
  citește pistele și scrie numai pe topicurile lui: nu dă alerte, nu dă sarcini și nu atinge flota
  măsurată. De aceea rezultatele stau în fișiere separate: `rezultate/misiuni.csv` și
  `rezultate/misiuni_pasi.csv` conțin numai rulări făcute **fără** echipă, iar
  `rezultate/interventie/misiuni.csv` și `rezultate/interventie/misiuni_pasi.csv` conțin aceeași
  misiune nominală rulată **cu** `INTERVENTIE=true`. Niciun fișier nu este editat de mână: pentru
  rularea cu echipă, fișierele din rădăcină sunt mutate deoparte, kitul scrie altele noi de la zero,
  iar acelea sunt duse în subfolder și cele dintâi puse la loc. Cifrele raportate în acest document
  sunt luate din rulările fără echipă, pentru că cele șase corpuri în plus din Gazebo (duba, cei doi
  cercetași, cei trei militari) consumă procesor. Subfolderul are două rulări ale aceleiași misiuni
  nominale, una după alta pe aceeași simulare: seria `20261217_140935`, `PARTIALA` cu 0/2 sarcini în
  28,4 s, și seria `20261217_141226`, `COMPLETA` cu 2/2 în 22,6 s. Sunt păstrate amândouă, nu numai
  cea reușită. Că echipa își duce treaba la capăt se vede la pornirea celei de-a doua, unde
  emulatorul anunță `bresa north a fost fixata` și `bresa west a fost fixata`: până atunci, amândouă
  breșele erau închise. Rularea cu echipă este demonstrație, nu măsurătoare, și nu intră în
  comparație.

  Cronologia ei iese din parametrii impliciți ai nodului, din
  `ws/src/perimeter_defense_sim/config/reinforcement.yaml` (duba la 30 s de la alarmă, cercetașii cu
  1,8 m/s, militarii cu 1,4 m/s, douăzeci de secunde de ținut o breșă până se consideră fixată):
  sirena la secunda 0, duba oprită în fața porții la 30 s, militarii coborâți în linie în spatele ei și cei doi cercetași plecați în același
  moment, breșa de vest găsită la 47 s și cea de nord la 61 s (cercetașul de vest are 27,5 m de
  parcurs, cel de nord 53,5 m), militarii în poziție la 66 s și 70 s, breșele fixate la **86 s** și
  **90 s**.

  **Cum se vede alarma.** Nimic nu se desenează peste bază: harta trebuie să rămână citibilă cât
  timp sună. Starea stă într-o bandă deasupra hărții, lângă titlu, pe o singură linie care nu își
  schimbă cuvintele cu bătaia sirenei, ci doar culoarea, iar clipitul îl duc cele două blocuri de la
  capete: `ALARMA | INTRUS IN PERIMETRU | <faza echipei> | T+ mm:ss`. Pe bază rămân doar patru
  girofaruri mici pe acoperișuri, care clipesc în perechi. Alarma se și stinge singură, pentru că o
  alarmă care nu se termină nu mai este alarmă: când echipa și-a terminat treaba și niciun ostil din
  interiorul gardului nu mai este în libertate (nodul ascultă `/perimeter/custody`, iar cineva dus în
  arest nu mai contează), sirena tace, girofarurile se sting și banda trece pe linia liniștită
  `PERIMETRU SECURIZAT | BRESE FIXATE: n | T+ mm:ss`.

  **Sunetul sirenei.** Fișierul `ws/src/perimeter_defense_sim/sounds/siren.wav` este generat din
  calcul (`make_siren.py`, o baleiere 440-880 Hz pe 4 s, repetată), nu este luat de nicăieri. Nodul
  îl pornește singur dacă găsește un program de redare pe mașină, în ordinea `paplay`, `aplay`,
  `ffplay`; pe WSL acestea vin din pachetele `pulseaudio-utils`, `alsa-utils` și `ffmpeg`, instalate
  separat pentru că sunetul este opțional. Dacă nu există niciunul, nodul scrie o singură linie în
  jurnal și merge mai departe: lipsa difuzorului nu este o eroare și `0_verifica.sh` nu o verifică.
  Cu `siren_audio:=false` sunetul se oprește de tot, iar sirena rămâne pe `/base/siren` și în RViz.

  De aici vine o limită care trebuie spusă: în misiunile 1-5 fixarea nu poate opri pe nimeni. Intrușii
  de acolo intră la secundele 0, 2 și 20, iar un intrus trece gardul în circa 3 s de la pornire, deci
  toți sunt deja înăuntru cu peste un minut înainte ca prima breșă să fie fixată. Fixarea contează
  numai pentru cineva care vine mai târziu, iar scenariile măsurate nu au pe nimeni atât de târziu.
  Pentru asta există **misiunea 6, „bresa fixata la timp”**, adăugată la sfârșitul fișierului
  `date/scenarii.json` și nefolosită de comparație: acolo I3 intră la 120 s, pe breșa de nord, fixată
  la 90 s, și rămâne afară. Se vede cu:

  ```bash
  INTERVENTIE=true ./1_mediu.sh            # T1
  ./4_misiune.sh 6                         # T2
  ```

  Argumentul lui `4_misiune.sh` este **numărul de misiuni**, nu indicele uneia: `6` le rulează pe
  toate șase în ordine, iar a șasea este cea de mai sus. Durează în jur de zece minute.

  O misiune nu moștenește breșele fixate de misiunea dinainte: la fiecare anunț de rulare nouă pe
  `/saii4/rulare` echipa se retrage și breșele se redeschid, pentru că între două incidente baza este
  pusă la loc. Fără asta, pe `./4_misiune.sh 3` prima misiune ar decurge normal și următoarele două ar
  rămâne fără niciun intrus în bază, opriți la gard înainte să se întâmple ceva.

  Regula din emulator este `walk_limit` (`perimeter_defense_sim/reinforcement.py`, verificată de teste):
  un intrus a cărui breșă a fost fixată **înainte să fi intrat pe ea** merge până la o jumătate de metru
  de gard și se oprește acolo, în starea `blocked`; cine era deja înăuntru în momentul fixării merge mai
  departe. Fixarea închide drumul de intrare, nu scoate afară pe cine a intrat deja.

**Dacă rulați din nou comparația, cifrele nu vor coincide cu tabelul de mai jos.** Nu este o scăpare,
este măsurat: aceleași cinci misiuni, pe exact același cod și pe aceeași mașină, au dat întâi 3
câștigate / 2 pierdute și apoi 2 / 2 / 1 egală (secțiunea 6, „A doua rulare a aceleiași comparații”).
Cauzele sunt în secțiunea 7: Nav2 și AMCL nu sunt deterministe, iar pe o mașină mai lentă sau mai
rapidă decât cea pe care s-au făcut măsurătorile diferența crește. Ce se repetă este metoda și ordinul
de mărime al marjelor, nu numărul exact de misiuni câștigate.

## 4. Eșecul de la mijlocul misiunii

**Ce injectez și când.** `./5_esec_misiune.sh` pornește misiunile cu `ESEC_MISIUNE_DUPA_S=22.0`
(`config.sh`): la 22 s de la începutul pasului de interceptare, emulatorul nu mai publică detecții
pentru intrusul urmărit. Persoana există în continuare și merge mai departe spre depozit, dar sistemul
nu o mai vede. Nu este o defecțiune a robotului, ci pierderea informației pe care stă toată misiunea,
și cade exact peste pasul care tocmai se măsura.

**În ce pas cade.** În pasul care rula la secunda aceea. Dacă prinde interceptarea
(`noduri/pas.py`), urmăritorul trece ținta în `LOST` și pasul măsoară reacția cerută la P1
(`reaction_to_loss`): după cât timp de la ultima detecție a fost declarată pierderea (`pierdut_s`),
dacă alocatorul a pus UGV-ul angajat în rolul de căutare în cel mult 15 s (`cautare_s`,
`asteptare_cautare_s`) și dacă depozitul a rămas păzit tot timpul (`paza_ok`). În cele două misiuni
raportate mai jos interceptarea se terminase deja la secunda 22, așa că eșecul a căzut peste predare
(`noduri/pas_predare.py`): acolo contractul rabdă `pierdere_s` secunde de `LOST` înainte să renunțe,
apoi pasul iese `PIERDUT` cu motivul `T<id> lost for 4.0 s while the personnel was coming` și cere
starea sigură, confirmată prin depozitul rămas păzit de celălalt UGV. În niciunul dintre cazuri pasul
nu confirmă: o persoană pe care nu o mai vezi nu este o persoană oprită.

**Ce face misiunea.** `trateaza_esec(s, motiv)` alege după motivul raportat, nu după pasul care a căzut:

| Motivul pasului | Reacția misiunii | Starea misiunii |
|---|---|---|
| legătura radio pierdută sau starea sigură neconfirmată | `opreste`: flota nu mai este întreagă, misiunea se oprește în starea sigură | `OPRITA` |
| intrusul a ajuns la depozit | `renunta`: incidentul este pierdut, se închide și se trece la următorul | `PARTIALA` |
| ținta pierdută (`PIERDUT`) | `recuperare`: închide track-ul vechi cu `CLOSE <id>`, așteaptă până la 45 s (`reluare_s`) ca persoana să fie văzută din nou la cel mult 10 m (`reluare_m`) de locul unde a dispărut, leagă sarcina de track-ul nou și reia incidentul **o singură dată** (`REINCERCARI_MAX = 1`) | `COMPLETA`, dacă reluarea reușește |

**De ce este reacția potrivită.** Persoana este în continuare în perimetru și merge în continuare spre
depozit, deci incidentul nu se poate închide: se reia. Se reia însă o singură dată, pentru că altfel o
țintă care nu mai apare ar ține misiunea deschisă la nesfârșit, iar al doilea UGV ar rămâne legat de
obiectiv. Reluarea o caută unde a dispărut, în mijlocul bazei, nu la breșa ei: la reapariție are un
număr de țintă nou, iar legarea pe breșă din secțiunea 1 nu ar mai recunoaște-o. Cât ține recuperarea,
contractul nu se schimbă: UGV-ul angajat trece în căutare, celălalt păzește depozitul, iar timpul de
recuperare intră în durata misiunii, pentru că este timp în care persoana merge.

**Rezultatele** (`rezultate/misiuni.csv`, seria `20261217_142528`, `./5_esec_misiune.sh 2`): ambele
misiuni `COMPLETA`, 2/2 sarcini fiecare, cu `reincercari = 1` și ordinea `I1>I2>I2` — al doilea `I2`
este incidentul reluat după ascundere. În prima, I2 se ascunde la (13,8, 13,5) în timp ce militarul
venea, pasul iese `PIERDUT`, starea sigură este confirmată cu depozitul păzit de lup2, persoana
reapare pe loc, sarcina se reia și lup3 o oprește în 7,92 s; misiunea se închide în 35,86 s, cu o
marjă minimă de 8,8 s. În a doua, la fel la (5,6, 13,5), cu reluarea oprită în 3,96 s, misiunea în
31,89 s și marja minimă 15,7 s. Deci lanțul complet a fost parcurs de două ori pe rezultate:
pierderea țintei, starea sigură, reapariția persoanei, reluarea incidentului și predarea ei
militarului GIR.

## 5. Decizia

**Întrebarea.** La fiecare pas, coordonatorul are mai multe incidente deschise și doar doi roboți,
dintre care unul păzește obiectivul. Decizia răspunde la două lucruri deodată: **ce incident se
tratează acum** și **cu care UGV**. Atât: nu conduce robotul și nu schimbă nimic din pas.

**Ce vede decizia.** Numai estimări. Poziția și viteza persoanei vin de la `tracker` (filtru Kalman
peste detecții cu zgomot de 0,10 m), pozițiile UGV-urilor de la transpondere (eroare de circa 1 m), iar
timpul unui UGV până în fața ei este o estimare peste distanța de parcurs pe hartă, în jurul clădirilor.
Valorile adevărate nu sunt citite de nicio regulă; `test_no_ground_truth.py` verifică asta.

**Cele patru criterii** (`noduri/decizie.py`, funcții pure, fără ROS, testate separat):

| Criteriul | Ce înseamnă | Valorile |
|---|---|---|
| marja incidentului | secundele estimate până ajunge persoana la depozit, minus secundele de care are nevoie un UGV ca să fie în fața ei; negativ înseamnă că ajunge ea prima | se calculează pentru fiecare pereche (incident, UGV) |
| timpul UGV-ului | distanța de condus pe hartă, în jurul clădirilor, peste viteza presupusă, plus rotirea; un UGV lângă intrus, dar cu un hangar între ei, nu este cel mai apropiat | `viteza_planificare 1.6` m/s, `rotire_s 2.0`, `ocol 1.3` cât timp nu există hartă |
| penalizarea pazei | UGV-ul care păzește obiectivul costă mai mult, pentru că atunci celălalt trebuie să conducă până la punctul de pază | `penalizare_paza_s 6.0` s |
| toleranța marjei | două marje mai apropiate decât atât sunt la fel de urgente; între ele decide alarma cea mai veche, ca la regula de referință, nu eroarea de estimare | `toleranta_marja_s 3.0` s |

**Regula de referință** (`alege_referinta`), cea naivă din P1: incidentele în ordinea alarmelor (FIFO)
și UGV-ul cel mai apropiat de persoană în linie dreaptă. Nu folosește nici marja, nici paza.

**Componenta inteligentă** (`alege_scor`), nivelul 1: dintre incidentele care pot fi punctate, îl ia pe
cel cu marja realizabilă cea mai mică — cel care s-ar pierde primul — și îl dă UGV-ului care ajunge
primul în poziția de blocare, cu penalizarea pazei inclusă în cost. Dacă toate marjele sunt peste
`orizont_s 40.0`, nimeni nu este în pericol și se ia cel mai apropiat, ca să nu se consume drum degeaba.
Un incident a cărui estimare lipsește sau este veche nu se punctează; dacă nu se poate puncta niciunul,
răspunde regula de referință, iar propunerea este marcată `estimata=False` și numărată în coloana
`decizii_fara_estimare`.

**Nivelul.** Nivelul 1 declarat: o funcție de scor deterministă, fără memorie, fără învățare și fără
căutare peste viitoarele atribuiri. Alege lacom cel mai urgent incident și cel mai bun UGV pentru el,
nu secvența optimă de atribuiri pentru toate incidentele deodată. Limita se vede la secțiunea 7.

**Contractul.** Decizia doar propune. `valideaza()` verifică propunerea înainte de a fi executată, în
două straturi: partea fără ROS (`decizie.valideaza`) cere ca incidentul să fie unul dintre cele rămase,
să aibă deja un track și ca UGV-ul să fie din flotă și disponibil; partea din misiune cere în plus ca
track-ul să fie și acum o amenințare în perimetru, să nu fie declarat propriu de IFF și ca decizia să nu
se fi luat pe o estimare lipsă. O propunere respinsă este numărată în `propuneri_respinse` și misiunea
trece la prima sarcină rămasă. Pașii își păstrează neschimbate precondițiile, timpul maxim și starea
sigură, iar alocatorul ține obiectivul păzit cu robotul rămas. În ambele serii din secțiunea 6,
`propuneri_respinse = 0` și `decizii_fara_estimare = 0`: fiecare decizie s-a luat pe o estimare
proaspătă și a trecut de contract.

## 6. Comparația

Aceleași cinci scenarii din `date/scenarii.json`, în aceeași ordine, rulate întâi cu regula de
referință și apoi cu componenta inteligentă (`./6_compara.sh 5`). Seriile: referință
`20261215_021146`, inteligent `20261215_021443`. Metrica principală a kitului este `marja_min_s`, mai
mare fiind mai bine, dar întâi decide numărul de sarcini reușite.

| misiune | ordinea (referință) | sarcini (referință) | marja_min_s (referință) | ordinea (inteligent) | sarcini (inteligent) | marja_min_s (inteligent) | mai bun |
|---|---|---|---|---|---|---|---|
| 1. al doilea merge mai repede | I1>I2 | 2/2 | 9.4 | I2>I1>I1 | 0/2 | -60.0 | referință (sarcini) |
| 2. cel vechi e și cel urgent | I1>I2 | 2/2 | 14.5 | I1>I2 | 2/2 | 16.2 | inteligent |
| 3. același pas, două breșe | I1>I2 | 2/2 | 25.9 | I1>I2 | 1/2 | -60.0 | referință (sarcini) |
| 4. cel urgent e departe | I1>I2 | 2/2 | 9.8 | I2>I1 | 2/2 | 13.4 | inteligent |
| 5. trei intruși | I1>I2>I3 | 0/3 | -60.0 | I2>I1>I3 | 3/3 | 7.4 | inteligent (sarcini) |

Pe regula kitului: **componenta inteligentă câștigă 3 misiuni și pierde 2**. Misiuni complete:
referință 4/5, inteligent 3/5.

**Interpretarea, pe misiuni.** Ordinea aleasă diferă în doar trei dintre cele cinci misiuni: 1, 4 și 5.
În 2 și 3 ambele reguli au ales același incident primul, deci acolo nu se compară două decizii.

- **Misiunea 5 este câștigul care justifică tot.** I1 intră primul, dar merge cu 0,45 m/s și are 23 s de
  marjă; I2 intră la 2 s și merge cu 0,95 m/s, cu 4 s de marjă. Regula de referință ia incidentul vechi,
  adică pe cel lent, iar I2 ajunge la depozit cât timp lup2 se ocupă de I1: `OBIECTIV_COMPROMIS`, misiune
  `PARTIALA` cu 0/3. Componenta inteligentă citește marjele (I1 23 s, I2 4 s), ia I2 primul și termină
  3/3. Este exact situația pentru care a fost scrisă.
- **Misiunea 4, același mecanism, mai calm.** Urgentul este și cel depărtat: marje estimate I1 25 s,
  I2 11 s. Referința merge I1>I2 și rămâne cu 9,8 s în cel mai rău caz; componenta inversează ordinea și
  rămâne cu 13,4 s. Ambele termină 2/2, deci câștigul este doar marjă, nu sarcini.
- **Misiunea 1 este pierderea, și nu din cauza deciziei.** Marjele estimate erau I1 43 s și I2 7 s, deci
  alegerea lui I2 a fost corectă. Interceptarea lui I2 a căzut însă: UGV-ul a rămas la 5,16 m de el și nu
  a ajuns în poziția de blocare în 35 s. După acel eșec, I1 ajunsese deja la depozit, track-ul lui s-a
  pierdut, misiunea l-a reluat o dată, iar reluarea a fost `REFUZAT`, pentru că precondiția cere o
  amenințare în perimetru, nu una care a ajuns la obiectiv. Nicio decizie nu supraviețuiește unei
  interceptări de 35 s.
- **Misiunile 2 și 3 sunt martori, nu rezultate.** În amândouă, ambele reguli au ales `I1>I2`, aceeași
  ordine, cu același robot propus. Diferența dintre serii măsoară deci variația de la o rulare la alta,
  nu decizia: la misiunea 2, 1,7 s în plus pentru seria inteligentă, și la misiunea 3 o interceptare
  căzută (UGV oprit la 4,78 m). Pe regula kitului, una se numără câștig și cealaltă pierdere, dar niciuna
  nu este meritul sau vina deciziei. Raportez scorul 3-2 așa cum îl calculează scriptul, dar citirea
  onestă a lui este: **două câștiguri din decizie (4 și 5), o pierdere din interceptare (1) și două
  martori (2 și 3) care arată cât de mare este variația.**

**Despre celelalte coloane.** Durata medie (46,94 s față de 31,55 s) și drumul parcurs (79,64 m față de
52,86 m) sunt mai mari la seria inteligentă, dar aproape toată diferența vine din misiunea 1, care a
durat 101 s din cauza recuperării și a reluării. Nu sunt metrici de merit aici: o misiune care eșuează
repede are o durată mai bună decât una care insistă. `decizii_fara_estimare` și `propuneri_respinse` sunt
0 în ambele serii.

**A doua rulare a aceleiași comparații.** Pe exact același cod am rulat `./6_compara.sh 5` încă o
dată (seriile `20261215_025540` și `20261215_025855`). A ieșit: referință 3/5 misiuni complete,
inteligent 3/5, iar scorul calculat de script 2 câștigate, 2 pierdute, 1 egală. Tabelul de mai sus,
3-2, și acesta, 2-2-1, descriu același cod pe aceleași scenarii. Raportez tabelul de mai sus pentru că
este cel ales înainte de a-l vedea, ca rulare de referință, dar a doua rulare este măsura cinstită a
cât de mult înseamnă o diferență de o misiune: mai puțin decât zgomotul.

**Ce arată comparația în ansamblu.** Pe aceleași scenarii, componenta inteligentă schimbă ordinea doar
acolo unde incidentul vechi nu este și cel urgent, și exact acolo câștigă: în misiunea 5 salvează
obiectivul, iar în misiunea 4 crește marja cea mai mică cu 3,6 s. Acolo unde ordinea nu se schimbă, ea
nu are cum să ajute, iar acolo unde interceptarea cade, pierde indiferent cât de bine a ales. Costul
regulii naive se vede o singură dată, dar se vede foarte clar: un intruș ajuns la depozit.

## 7. Ce vine din kit și ce este al vostru; limite

| Din kit, nemodificat | Al meu |
|---|---|
| `noduri/saii4.py` (clasele `Misiune` și `Pas`, scrierea CSV-urilor, `ruleaza`), `compara.py`, `_comun.sh`, scripturile `0_verifica.sh` ... `6_compara.sh`, `impacheteaza.sh`, `dovezi/colecteaza.sh` | `misiune.py`, `pas.py`, `pas_predare.py`, `emulator.py` și modulele fără ROS `decizie.py`, `final.py`, `jurnal.py`, `tablou.py`, `urmarire.py`, toate din `noduri/` |
| forma contractului unui pas: precondiții, timp maxim, condiție de succes, stare sigură | scenariile din `date/scenarii.json` și parametrii din `config.sh` |
| coloanele măsurate și regula de comparație (întâi sarcinile reușite, apoi `marja_min_s`) | toate pachetele `perimeter_defense*` din `ws/src`: lumea FOB-3 și harta, cei doi UGV cu Nav2, urmăritorul, IFF, alocatorul cu modul de blocare, militarii GIR la posturi, panoul de stare |
| — | intrarea nouă `/c2/tasking` a alocatorului, prin care decizia misiunii chiar schimbă cine pleacă |

Nodul `emulator_posturi.py` din exemplul kitului este șters de `make_p3_kit.sh`: proiectul are propriul
emulator, cu intruși și detecții, nu cu posturi.

**Modele care nu sunt ale mele.** Ca să nu fie geometrii, corpurile din lume folosesc patru seturi de
plase 3D luate din proiecte publice, nemodificate, cu licența și sursa scrise lângă ele:

| plasele | de unde | licența | pentru ce |
|---|---|---|---|
| `walk.dae`, `run.dae`, `stand.dae` (plus copiile recolorate `soldier.dae` și `intruder.dae`) | fișierele media Gazebo Classic | Apache 2.0, OSRF | militarii GIR, cei trei din echipa de intervenție și intrușii |
| `jackal-base.stl`, `jackal-wheel.stl`, `jackal-fender.stl` | `jackal_description` (Clearpath Robotics) | BSD 3-Clause | corpul și roțile celor doi UGV |
| `pickup.dae` cu texturile ei | baza de modele Gazebo (`osrf/gazebo_models`) | CC BY 3.0 | duba echipei de intervenție |
| `pioneer_chassis.dae`, `pioneer_wheel.dae` | aceeași bază, modelul `pioneer3at` | CC BY 3.0 | cei doi roboți de cercetare |

Notițele de atribuire stau în `ws/src/perimeter_defense_description/meshes/THIRD_PARTY.md` și
`ws/src/perimeter_defense_world/models/fob3_vehicles/THIRD_PARTY.md`. Plasele sunt numai partea
văzută: coliziunile, masele, inerțiile, senzorii și parametrii de deplasare sunt scriși în proiect și
nu s-au schimbat când am pus plasele, fiindcă UGV-ul fusese dimensionat de la început după un Jackal
(0,42 x 0,31 m, roți de 0,098 m), iar cercetașii păstrează dimensiunile modelului `pioneer3at`. La fel
și decorul bazei (stâlpi de iluminat, poarta cu gheretă și barieră, parapeți, camioane parcate,
antene, rezervoare): are numai parte vizuală, cu bitul de vizibilitate care îl ascunde de lidare, și
nicio coliziune, deci nu schimbă nici harta, nici planificarea, nici timpii măsurați.

Fundalul aerian din RViz și din panou este o imagine randată din lumea Gazebo, păstrată gata făcută în
`ws/src/perimeter_defense_world/maps/`, pentru că randarea ei cere Gazebo pornit. Dacă se schimbă ceva
în lume și se vrea fundalul la zi, se reface cu Gazebo instalat:

```bash
cd ~/p3_rizea_marian_alexandru/ws/src/perimeter_defense_world
ros2 run perimeter_defense_world render_ortho --variant day --out maps/fob3_ortho_day.png
ros2 run perimeter_defense_world render_ortho --variant night --out maps/fob3_ortho_night.png
```

**Limite, ce nu funcționează încă.**

1. **Interceptarea nu reușește de fiecare dată, și știu cât de des.** Pe codul predat am cinci serii
   de misiuni nominale (`20261215_021146`, `021443`, `025014`, `025540`, `025855`): **46 de sarcini
   încercate, 33 confirmate**, adică aproape o interceptare din patru nu se încheie, și **14 misiuni
   complete din 21**. Motivul raportat este aproape mereu `not in block position after 25 s`: pasul
   expiră cu UGV-ul lângă persoană, dar nu în fața ei.
2. **Rezultatul pasului este binar, ceea ce arată un mecanism, nu zgomot.** Cele 33 de interceptări
   reușite se încheie la 1,39 - 2,67 m de persoană, toate în conul de blocare. Căderile se încheie la
   4,78 - 5,16 m, în afara conului, cu două excepții la 1,41 și 1,91 m, unde robotul ajunsese lângă ea,
   dar lateral. Între 2,7 și 4,8 m nu există niciun rezultat. Un defect întâmplător ar fi împrăștiat
   valorile; două stări stabile înseamnă o buclă, nu o eroare de măsură.
3. **Cauza nu este stabilită, și nu o declar stabilită.** Am verificat pe rezultate trei explicații și
   le-am infirmat pe toate trei: nu este ținta care se mișcă (la două căderi persoana era oprită de 10
   și de 20 de secunde, cu punctul de blocare fix), nu este UGV-ul care păzește și ocupă locul (la o
   cădere starea sigură a confirmat că niciun robot nu era sub 1,5 m de ea), și nu este nici poziția pe
   hartă (la (5.6, 13.5) interceptarea a reușit, iar la (5.2, 13.5), patruzeci de centimetri mai
   încolo, a căzut). Ce rămâne de verificat, și nu am apucat, este ce face planificatorul Nav2 în acele
   25 de secunde: punctul de blocare, la 2 m în fața persoanei pe traseul ei, cade uneori la o jumătate
   de metru de un perete, unde costul din costmap-ul global (`inflation_radius 1.0`) este mare, iar
   robotul se oprește pe lângă ea în loc să treacă în fața ei. Ar fi nevoie de jurnalul simulării în
   timpul unei căderi; a rămas de făcut.
4. **Variația de la o rulare la alta este mai mare decât diferența dintre cele două reguli.** Aceeași
   comparație, pe același cod și pe aceleași scenarii, a dat o dată 3 câștiguri la 2 pentru componenta
   inteligentă și a doua oară 2 la 2 cu o egalitate (secțiunea 6). La nivel de misiune, scenariile 2 și
   3, unde ambele reguli aleg aceeași ordine, au ieșit o dată amândouă complete și altă dată cu o
   interceptare căzută. Deci un tabel dintr-o singură rulare nu poate decide diferențe de câteva
   secunde. Pentru o concluzie tare ar trebui repetată fiecare serie de câteva ori și mediată, ceea ce
   înseamnă ore de rulare în Gazebo; nu am făcut-o.
5. **Starea sigură este cerută de fiecare dată, dar nu este confirmată de fiecare dată.** Din 14 stări
   sigure cerute în cele cinci serii, 7 au fost raportate `NECONFIRMATA`: în 5 cazuri un UGV era mai
   aproape de 1,5 m de persoană, de regulă chiar robotul care păzea obiectivul, peste care persoana a
   mers singură, iar în 2 cazuri depozitul rămăsese nepăzit cât timp celălalt robot căuta o țintă
   pierdută. Contractul nu este încălcat în tăcere, pasul cere starea sigură și raportează onest că nu
   a fost atinsă, dar reacția nu este completă: ar trebui ca alocatorul să retragă robotul care păzește
   atunci când persoana ajunge lângă el, și să nu plece amândoi de lângă obiectiv în timpul căutării.
6. **Componenta inteligentă este de nivelul 1.** Alege lacom: cel mai urgent incident acum și cel mai
   bun UGV pentru el acum. Nu rezolvă atribuirea pe toate perechile (incident, UGV) deodată, deci există
   situații în care alegerea bună pentru pasul curent strică pasul următor. Pasul următor firesc ar fi o
   atribuire de tip maximin peste toate perechile, cu aceleași estimări și același contract.
7. **Restul limitelor de modelare** sunt cele din secțiunea 2 și nu s-au schimbat: intrușii nu intră în
   costmap-urile Nav2, reacția la somație este binară (se oprește sau nu, nu ocolește), iar predarea se
   încheie la confirmarea operatorului, fără a măsura escortarea până la celulă.

## Clipul (opțional)
Clipul este în arhivă, la `dovezi/clip.mp4`, așa cum cere documentul P3: în afara arhivei nu pleacă
niciun fișier. La etapa 1 îl trimisesem separat, într-o prezentare, ca să nu umflu arhiva; am
înțeles din feedback că mărimea nu se depunctează și că tot ce ține de etapă stă în arhiva ei, așa
că l-am mutat înăuntru.

Clipul arată o misiune nominală întreagă, până la starea finală, nu doar până la predare: prima
breșă, interceptarea, militarul GIR care preia persoana, escortarea ei la clădirea de detenție și
militarul rămas în dreptul breșei până când breșa se consideră fixată. La final se vede pe tabloul
de comandă `PERIMETRU SECURIZAT`, care este chiar condiția din secțiunea 4.

Aceeași misiune se vede și rulând pașii din secțiunea 3: `./1_mediu.sh` deschide Gazebo și RViz, iar
`./4_misiune.sh 1` arată o misiune întreagă. Cu `INTERVENTIE=true ./1_mediu.sh` pornește și echipa
din afara bazei, cu sirena, duba oprită în fața porții, militarii coborâți în linie și cei doi
cercetași care caută breșele pe pista din afara gardului; aceea este o demonstrație, nu o
măsurătoare, și nu intră în comparație.
