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

**Ce rulează pentru o sarcină.** `executa_sarcina(s)` leagă sarcina de track-ul urmăritorului, apoi
rulează cei doi pași măsurați, în ordine: întâi interceptarea, apoi predarea. Sarcina este reușită
numai dacă ambii pași sunt confirmați. Dacă interceptarea nu este confirmată, predarea nu mai
pornește, iar misiunea trece la `trateaza_esec` (secțiunea 4).

**Legarea sarcinii de track.** Urmăritorul numerotează ținte (T1, T2, …), nu persoane. Misiunea leagă
o sarcină de prima țintă nouă apărută la cel mult 12 m de breșa sarcinii, dintre sarcinile a căror
alarmă a trecut deja. Se folosesc numai poziții estimate, niciodată cele adevărate.

**Când este misiunea completă.** Când toate sarcinile au fost servite: `COMPLETA`. Dacă o persoană
rămâne neservită (a ajuns la depozit sau nu a mai fost găsită), misiunea este `PARTIALA`; dacă
legătura radio cu un robot se pierde, misiunea se oprește în stare sigură (`OPRITA`).

**Pașii nemăsurați.** `pregateste_misiunea()` aduce sistemul în starea de început: închide incidentul
anterior (ținte neutralizate, piste pierdute închise de operator cu `CLOSE <id>`), golește tasking-ul
C2 și așteaptă ca ambii UGV să fie din nou în patrulare, cu fix radio și fără nicio amenințare în
perimetru. Recuperarea de după eșec (secțiunea 4) este tot nemăsurată ca pas, dar timpul ei intră în
durata misiunii.

**Ce am schimbat la pasul din P2.** Două lucruri, marcate cu „P3:" în `noduri/pas.py`:

1. ținta vine din sarcina curentă (`self.sarcina['track']`), nu mai este „prima țintă ostilă găsită",
   iar UGV-ul cerut de decizie (`self.sarcina['robot']`) este trimis alocatorului pe `/c2/tasking`,
   sub forma `ENGAGE T<track> <ugv>`;
2. în misiune, `pregateste()` nu mai închide incidentul anterior: starea de început o face misiunea.

Contractul pasului nu s-a schimbat: aceleași precondiții, același timp maxim (dublul ETA, între 15 și
60 s), aceeași condiție de succes pe pozițiile reale și aceeași stare sigură.

**Ce am adăugat în proiect.** Alocatorul (`interceptor_allocator`) a primit o intrare nouă,
`/c2/tasking`: `ENGAGE <track> [ugv]` pune o țintă prima în ordine și, când este numit un robot, îi dă
acelui robot ținta; `CLEAR` îi redă alocatorului propria ordine. Fără mesaje pe acest topic, alocatorul
se comportă exact ca la P2. Era necesar pentru că altfel decizia misiunii ar fi fost doar declarativă:
alocatorul își alegea singur cea mai urgentă țintă și ignora alegerea coordonatorului.

## 2. Ce este simulat, emulat sau exclus

| Element | Simulat (Gazebo / Nav2) | Emulat (nod, ce publică) | Exclus |
|---|---|---|---|
| UGV-urile LUP-2, LUP-3 | Gazebo Harmonic, tracțiune diferențială, lidar 2D, Nav2 + AMCL pe harta bazei | zgomotul odometriei (`odom_noise`) | al treilea UGV, robotul de transport |
| Baza FOB-3 | gardul, breșele, clădirile, depozitul (lumea și harta din `perimeter_defense_world`) | — | decorul exterior detaliat (`quality:=low`) |
| Intrușii (2–3 pe misiune) | — | `noduri/emulator.py`: trasee A* de la breșă la depozit, viteze din `date/scenarii.json`; merg toți în același timp; nu trec prin UGV-ul aflat în fața lor | actorii animați din Gazebo; intrușii ca obstacole în costmap-urile Nav2 |
| Detecția persoanelor | — | `noduri/emulator.py`: `/perimeter/detections` (`DetectionArray`, reperul `map`, 10 Hz, zgomot 0,10 m) | senzorul de gard, detectorul lidar |
| **Sursa de informație a deciziei** | — | pozițiile și vitezele estimate de `tracker` (filtru Kalman peste detecțiile cu zgomot) și pozițiile proprii ale UGV-urilor din `/fleet/transponders` (eroare circa 1 m) | — |
| Urmărirea, IFF, alocarea | nodurile reale `tracker`, `iff`, `interceptor_allocator` (contribuția mea) | — | — |
| Reacția intrusului la somație | — | se oprește la o avertizare (`/fleet/alerts`, ROBOT_WARNING) emisă la sub 3 m de el, de un UGV aflat la sub 5 m | ocolirea, ignorarea |
| Militarii GIR-1 ... GIR-5 | actori în Gazebo, ficși la posturile din `zones.yaml`, cu transponder și rapoarte radio (`soldier_controller`); pleacă doar când un UGV în contact cere personal, iar cel mai apropiat liber este trimis | poziția intrușilor pe care îi văd: `/sim/actors/<id>/pose`, de la emulator, pentru că intrușii nu sunt actori | cei trei soldați în patrulare (`soldiers:=false`) |
| Confirmarea operatorului | — | `noduri/pas_predare.py` publică `HANDOVER T<id>` pe `/c2/ack` în numele operatorului (`confirmare:=auto`); cu `confirmare:=manual` o dă un om | interfața grafică a operatorului |
| Legătura radio | canalul radio simulat (`radio_channel`), monitorul de legătură la bord | — | bruiajul |
| Escortarea la celulă | militarul care a preluat persoana pleacă spre clădirea de detenție, apoi se întoarce la postul lui | — | starea `detained` nu este măsurată: sarcina se încheie la predare |

Valorile adevărate (pozițiile reale ale intrușilor, timpii lor până la depozit) sunt publicate de
emulator pe `/sim/emulated/intrusi` și sunt citite **numai** de `evalueaza()`, la finalul fiecărei
misiuni. Testul `test_no_ground_truth.py` din pachet verifică faptul că nodurile de decizie ale
proiectului nu se abonează la aceste topicuri.

## 3. Cum se rulează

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

- **Între două rulări**, opriți ce a rămas de la rularea anterioară, altfel pornirea se blochează la
  `Waiting messages on topic [/lup2/robot_description]` sau portul 11811 rămâne ocupat:

  ```bash
  pkill -9 -f "gz sim"; pkill -9 -f parameter_bridge; pkill -9 -f fast-discovery; sleep 3
  ```

- **Uneltele din linia de comandă** (`ros2 topic echo`, `rqt_graph`, `dovezi/colecteaza.sh`) au nevoie
  de aceleași setări DDS ca simularea, pentru că `config.sh` pornește un server de descoperire:

  ```bash
  export ROS_DISCOVERY_SERVER=127.0.0.1:11811 ROS_SUPER_CLIENT=true
  ```

  Scripturile kitului fac asta singure, prin `config.sh`.

O misiune nominală cu două sarcini durează circa două minute, din care pregătirea (readucerea ambilor
UGV în patrulare) poate lua singură până la un minut.

## 4. Eșecul de la mijlocul misiunii
COMPLETAȚI. Ce eșec injectez, când (`ESEC_MISIUNE_DUPA_S`) și în ce pas cade de obicei. Ce face
misiunea (`trateaza_esec`) și de ce este reacția potrivită. Rezultatele din `rezultate/misiuni.csv`.

## 5. Decizia
COMPLETAȚI. Cele patru criterii, regula de referință și componenta inteligentă, nivelul și contractul.

## 6. Comparația
COMPLETAȚI. Tabelul din `rezultate/comparatie.md` și interpretarea lui.

## 7. Ce vine din kit și ce este al vostru; limite
COMPLETAȚI. Ce am preluat din kit și ce am scris eu; ce nu funcționează încă.

## Clipul (opțional)
COMPLETAȚI.
