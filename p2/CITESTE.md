# SAII4.0 · P2 · Interceptarea autonomă a amenințărilor fizice în perimetre militare folosind ROS 2 și Nav2

- **Nume și prenume:** Rizea Marian-Alexandru
- **Program:** ISII
- **Proiect:** individual
- **Pasul simulat (din P1):** pasul 5, „Interceptează” (cu verificarea poziției de blocare din pasul 6)
- **Modul:** gazebo (simularea proprie: lumea FOB-3, doi UGV cu Nav2, pornită prin `LANSARE`)

## 1. Pasul și contractul

Pasul 5 din P1: un UGV ajunge între intrus și depozitul de muniție, la cel mult 3 m de intrus, înaintea lui.
Decizia (cine interceptează, cine păzește, în ce punct) o ia nodul meu `interceptor_allocator`, în modul `contain`.
Execuția este făcută de Nav2: acțiunea `/lupN/navigate_to_pose`, cu obiectivul recalculat la 0,3 s.
`noduri/pas.py` măsoară pasul, iar contractul este transpus în cod astfel:

- **Precondiții (`preconditie`):**
  - ținta este OSTILĂ sau ALERTĂ, în interiorul gardului;
  - ambii UGV sunt localizați (AMCL publică `map -> lupN/odom` pe `/tf`, cel mult 3 s vechime);
  - legătura radio este activă: fixuri proaspete pe `/fleet/transponders`, iar rolul nu este SAFE;
  - alocatorul rulează (roluri proaspete pe `/fleet/roles`).
- **Cererea și parametrii (`executa`):**
  - modul de interceptare (`predictive`, sau `naive` pentru varianta de referință) este publicat pe `/c2/mode` pentru ținta curentă;
  - alocatorul atribuie apoi rolurile și trimite obiectivele Nav2.
  - Parametri: viteza de planificare 1,6 m/s, orizontul de predicție 6 s, distanța de contact 3 m, distanța minimă 1,5 m, conul de 45°.
  - Toți parametrii sunt în `perimeter_defense.yaml`, din `ws/src`.
- **Pe parcurs:** pasul urmărește la 10 Hz și se încheie la una dintre cauzele de eșec din P1:
  - ținta PIERDUTĂ (fără detecție 1,5 s);
  - intrusul la sub 2 m de intrarea depozitului;
  - legătura radio pierdută (rol SAFE);
  - lipsa datelor de la urmărire.

  Dacă alocatorul predă ținta celuilalt UGV (acela ajunge mai repede), pasul îl urmărește pe UGV-ul angajat acum și scrie „target T… handed over: lupX -> lupY”. Alocatorul păstrează o angajare nouă cel puțin 4 s (`role_min_hold`), iar după WARN/CONTACT nu mai predă ținta deloc. Fără aceste reguli, ținta trecea de la un UGV la altul când aveau ETA apropiate și niciunul nu ajungea la timp.
- **Condiția de succes (`verifica`, verificarea proprie):** rezultatul Nav2 nu ajunge. Pasul se încheie când UGV-ul e în poziție pe pozițiile reale și alocatorul a trecut la WARN/CONTACT (avertizează și păstrează distanța minimă). Se confirmă doar dacă, pe pozițiile reale, sunt îndeplinite toate condițiile de mai jos:
  - UGV-ul este la cel mult 3 m de intrus;
  - este în conul de 45° spre drumul intrusului către depozit;
  - este mai aproape de depozit decât intrusul, pe distanța reală de deplasare pe hartă;
  - este la cel puțin 1,5 m de intrus (cu toleranța Nav2 de 0,3 m);
  - oprirea este confirmată din `/lupN/odom` (sub 0,05 m/s, mesaj recent);
  - depozitul a fost păzit (un UGV în rolul GUARD) pe toată durata pasului; dacă nu, motivul arată câte secunde a lipsit paza și schimbările de rol.

  Pozițiile reale vin din Gazebo pentru UGV-uri (`/sim/ground_truth/lupN/pose`) și din scriptul intrusului.
  Le folosește doar această verificare, nu și nodurile de decizie (testul `test_no_ground_truth.py` din pachet verifică asta).
- **Timpul maxim:** dublul timpului estimat (ETA din `/fleet/roles`), între 15 s și 60 s.
  La expirare se citesc întâi pozițiile: dacă UGV-ul este deja în poziție, pasul este reușit (ca în P1).
- **Reacția la anulare (întreruperea pasului):** pasul nu trimite el obiectivele Nav2, deci nu le anulează direct. Când apare o cauză de eșec, pasul se încheie, iar alocatorul anulează obiectivul Nav2 curent (`cancel_goal_async`) și dă UGV-ului rolul următor:
  - ținta PIERDUTĂ: SEARCH, spre poziția prezisă a intrusului;
  - legătura radio pierdută: monitorul de la bord (`link_monitor`) oprește UGV-ul, îi limitează viteza și îl duce la cel mai apropiat punct al traseului de patrulare; în starea sigură nu angajează pe nimeni;
  - celălalt UGV rămâne la pază în toate cazurile.

  Anularea de către operator nu este măsurată în P2.
- **Starea sigură (`stare_sigura`), verificată, nu presupusă:** depozitul rămâne păzit de un UGV, iar niciun UGV nu este la mai puțin de 1,5 m de intrus.
- **Pregătirea (`pregateste`, nemăsurată):** se închide incidentul anterior. Predarea către personal (pasul 7) este emulată prin neutralizarea țintei, iar ținta pierdută este închisă de operator (`CLOSE <id>` pe `/c2/ack`). Apoi se așteaptă ca ambii UGV să fie din nou în patrulare, cu fix radio și fără nicio țintă. Pozițiile de start variază, deci rulările nu pornesc identic.
- **Ce s-a schimbat față de P1:**
  - trei roboți → doi (LUP-2 interceptează sau păzește, LUP-3 la fel), cum cere observația la P1;
  - senzorul de gard și detecția lidar sunt înlocuite de detecția emulată a unui intrus scriptat; urmărirea, IFF și alocarea rămân nodurile reale;
  - timpul maxim are un minim de 15 s, pentru că ETA-ul unui UGV apropiat este de câteva secunde;
  - anularea de către operator nu este măsurată în P2;
  - în CSV, marja de timp a blocării (`marja_s`), cum cere observația la P1: cât timp ar mai fi avut intrusul până la intrarea depozitului când UGV-ul era deja în poziția de blocare;
  - în alocator: angajarea se păstrează cel puțin 4 s și nu se mai predă după WARN/CONTACT (vezi mai sus);
  - în alocator: avertizarea (WARN) pornește când UGV-ul ajunge la 4,5 m de intrus (`warn_distance`), din orice direcție, iar UGV-ul continuă spre punctul de blocare. Sub 3 m, viteza UGV-ului este limitată la 0,8 m/s (`contact_speed`). Înainte, avertizarea venea abia în con, la 3 m. Între detecție și avertizare trece cam 1 s, timp în care UGV-ul și intrusul se apropie cu peste 3 m/s, așa că intrusul ajungea sub 1,5 m de UGV;
  - în Nav2: inflația hărții globale a crescut de la 0,55 m la 1,0 m. Traseul trecea prea aproape de colțurile clădirilor, controllerul tăia colțul la 2 m/s, iar UGV-ul rămânea lipit de clădire („Start occupied”, toate obiectivele abandonate).

## 2. Ce este simulat, emulat sau exclus

| Element | Simulat (Gazebo / Nav2) | Emulat (nod, ce publică) | Exclus |
|---|---|---|---|
| UGV-urile LUP-2, LUP-3 | Gazebo Harmonic, tracțiune diferențială, lidar 2D, Nav2 + AMCL pe harta bazei | zgomotul odometriei (`odom_noise`) | al treilea UGV, robotul de transport (topicurile `/lup1/...` din `dovezi/topicuri.txt` sunt doar abonările RViz, fără niciun nod `lup1`) |
| Baza FOB-3 | gardul, breșele, clădirile, depozitul (lumea și harta din `perimeter_defense_world`) | — | decorul exterior detaliat (`quality:=low`) |
| Intrusul | — | `noduri/emulator.py`: traseu scriptat breșa de nord → depozit (A*, 1,3 m/s); publică poziția reală pe `/sim/emulated/intruder_pose` (doar pentru evaluare); nu trece prin UGV-ul aflat în fața lui | actorul animat din Gazebo; intrusul ca obstacol în costmap-urile Nav2 (vezi secțiunea 6) |
| Detecția persoanei | — | `noduri/emulator.py`: `/perimeter/detections` (`DetectionArray`, reperul `map`, 10 Hz, zgomot 0,10 m) | senzorul de gard, detectorul lidar |
| Urmărirea, IFF, alocarea | nodurile reale `tracker`, `iff`, `interceptor_allocator` (contribuția mea) | — | — |
| Reacția intrusului la avertizare | — | se oprește la o avertizare (`/fleet/alerts`, ROBOT_WARNING) emisă la sub 3 m de el, de un UGV aflat la sub 5 m | ocolirea |
| Legătura radio | canalul radio simulat (`radio_channel`), monitorul de legătură la bord | — | bruiajul (nu este eșecul ales în P2) |
| Personalul de intervenție | — | predarea (pasul 7) emulată în `pregateste()`: ținta neutralizată | soldatul GIR-1, confirmarea operatorului |

## 3. Cum se rulează

Pașii standard; `1_mediu.sh` compilează singur pachetele din `ws/src` la prima pornire (aprox. 2 minute).

```bash
./0_verifica.sh        # o dată: verifică mediul
./1_mediu.sh           # T1: Gazebo (fără fereastră), doi UGV cu Nav2, nodurile de decizie, RViz
                       #     așteptați ~60-90 s, până când în RViz ambii UGV patrulează
./2_pas.sh 5           # T2: 5 rulări nominale
./3_esec.sh 3          # T2: 3 rulări cu eșecul injectat
```

- Pachete apt suplimentare (`APT_SUPLIMENTARE`): `python3-scipy`, `python3-pil`; `ros-jazzy-navigation2` și `ros-jazzy-nav2-bringup` sunt deja în specificație.
- Fereastra Gazebo: `HEADLESS=false ./1_mediu.sh`.
- Descoperirea DDS: implicit, un server de descoperire Fast DDS pe 127.0.0.1, pornit de lansare. Toate scripturile kitului îl folosesc prin `config.sh`; motivul este că în WSL2 descoperirea multicast nu găsea toate nodurile celor doi UGV.
  - Fără server: `DESCOPERIRE=multicast ./1_mediu.sh` și la fel pentru `2_pas.sh` și `3_esec.sh`.
  - Dacă o rulare anterioară a rămas agățată: `pkill -9 -f "gz sim"; pkill -9 -f fast-discovery; ros2 daemon stop`.
- Varianta naivă din P1 (referința): `PARAMETRI_PAS="-p mod:=naive"` în `config.sh`.
- Timpul de pornire pe laptopul meu (WSL2, fără placă dedicată): 54 s de la `./1_mediu.sh` până când Nav2 este activ pe ambii UGV (de două ori „Managed nodes are active”).

## 4. Ce trebuie să vedem

**Nominal:**
- RViz: intrusul emulat (cilindru roșu, „INTRUDER (emulated)”) intră prin breșa de nord.
- Ținta apare pe hartă (urmărirea), devine ostilă după aproximativ 2 s, iar unul dintre UGV primește INTERCEPT. Celălalt primește GUARD și merge în fața depozitului.
- UGV-ul interceptor taie drumul intrusului. La 4,5 m de el, rolul devine WARN (avertizare), iar intrusul se oprește; UGV-ul se așază apoi în fața lui, încetinind sub 3 m.
- În T2: `[i] OK | confirmat: da | ... | verificare <distanța UGV-intrus, m> | ok`.
- Uneori ținta trece la celălalt UGV la începutul rulării („handed over”); coloana `robot` arată UGV-ul care a terminat interceptarea.
- În CSV: `robot`, `paza`, `eta_s`, `contact_s` (de la ținta ostilă la poziția de blocare), `marja_s` (marja de timp a blocării), `dist_intrus_m`, `in_con`, `oprit`, `min_intrus_depozit_m`.

**Eșec** (scenariul de eșec din P1, „intrus pierdut din urmărire”):
- La 6,5 s de la începutul rulării, emulatorul scrie „ESEC INJECTAT”. Dacă un UGV ajunge mai devreme la 7 m de intrus (după cel puțin 3 s de mers), injectarea are loc atunci („ESEC INJECTAT (UGV approaching)”); altfel, un UGV care patrula lângă breșă l-ar fi oprit înainte de 6,5 s. Intrusul se ascunde lângă atelier (cilindru gri, „hidden”) și nu mai este detectat.
- După 1,5 s fără detecție, ținta trece în PIERDUT, iar pasul se încheie cu `PIERDUT`.
- Interceptorul primește imediat rolul SEARCH și merge spre poziția prezisă a intrusului. Celălalt UGV rămâne la pază.
- În T2: `PIERDUT | confirmat: nu | ... | target lost: LOST x s after the last detection, search y s after LOST, depot guarded: yes`, urmat de „safe state confirmed: depot guarded by …”.
- În CSV: `pierdut_s`, `cautare_s`, `paza_ok`.

## 5. Rezultatele

Rulările oficiale, pe laptopul meu, într-o singură sesiune (`rezultate/rulari.csv`):

| Scenariu | Rulări | Rezultat | Confirmate |
|---|---|---|---|
| nominal | 5 | 5 × OK | 5 din 5 |
| eșec (intrus pierdut) | 3 | 3 × PIERDUT, cu reacția corectă | reacția corectă în 3 din 3 |

**Nominal:**

| Mărime | Medie | Minim | Maxim |
|---|---|---|---|
| `contact_s` (de la ținta ostilă la poziția de blocare), s | 7,0 | 1,7 | 13,6 |
| `marja_s` (marja de timp a blocării), s | 8,0 | 5,8 | 11,7 |
| `dist_intrus_m` (UGV-intrus la final), m | 1,68 | 1,53 | 1,77 |
| `min_intrus_depozit_m` (cât s-a apropiat intrusul de depozit), m | 11,72 | 9,22 | 16,05 |
| `durata_s` (pasul întreg), s | 11,7 | 6,4 | 17,9 |
| `oprire_s` (până la oprirea confirmată din odometrie), s | 1,23 | 0,99 | 1,45 |

- În toate cele 5 rulări UGV-ul a fost în con (`in_con`), mai aproape de depozit decât intrusul, oprit, la cel puțin 1,5 m de intrus. Depozitul a fost păzit tot timpul (`paza_ok`).
- Marja de timp a fost pozitivă în toate cele 5 rulări (minimum 5,8 s): UGV-ul a fost în poziția de blocare cu cel puțin 5,8 s înainte ca intrusul să poată ajunge la intrarea depozitului.
- În rularea 1, ținta a fost predată de la LUP-2 la LUP-3 la începutul rulării. LUP-3 păzea la început, de aceea coloana `paza` arată tot LUP-3; LUP-2 a preluat paza.

**Eșec:**
- `pierdut_s` (ținta trece în PIERDUT după ultima detecție): 1,41 s, 1,4 s, 1,5 s;
- `cautare_s` (căutarea pornește după PIERDUT): 0,3 s, 0,1 s, 0,1 s;
- depozitul a fost păzit în toate cele 3 rulări, iar starea sigură a fost confirmată de fiecare dată.

**Comparația cu criteriile din P1:**

| Criteriu P1 | Măsurat | Îndeplinit |
|---|---|---|
| contact în cel mult 20 s de la ținta ostilă | maximum 13,6 s | da |
| UGV-ul în poziția de blocare înainte de sosirea intrusului | marja minimă 5,8 s | da |
| distanța minimă de 1,5 m față de intrus | minimum 1,53 m | da |
| intrusul nu ajunge la intrarea depozitului (2 m) | cel mai aproape 9,22 m | da |
| căutarea pornită în cel mult 2 s după PIERDUT | maximum 0,3 s | da |
| depozitul păzit tot timpul | 8 din 8 rulări | da |

Pe parcursul dezvoltării, rulările nu au ieșit la fel de bine: la început erau confirmate 2-3 din 5 nominale. Cauzele găsite și reparate sunt în secțiunea 1, la „Ce s-a schimbat față de P1”.

Coloanele proprii:
- `mod`: predictiv sau naiv;
- `robot`, `paza`: UGV-ul interceptor și cel de pază;
- `tinta`: id-ul țintei;
- `eta_s`, `timp_max_s`: ETA-ul alocatorului și timpul maxim calculat din el;
- `contact_s`: de la ținta ostilă la poziția de blocare;
- `marja_s`: marja de timp a blocării: în momentul în care UGV-ul este în poziția de blocare, cât i-ar mai trebui intrusului, mergând pe traseul lui cu viteza scriptată (1,3 m/s), până la zona de alertă a intrării în depozit (2 m); pozitivă înseamnă că UGV-ul a ajuns în poziție înaintea lui;
- `dist_intrus_m`, `in_con`: distanța reală UGV-intrus și dacă UGV-ul este în con;
- `intrus_depozit_m`, `min_intrus_depozit_m`: distanța intrusului până la depozit, la final și minimă;
- `oprit`, `oprire_s`: confirmarea opririi;
- `paza_ok`: depozitul a fost păzit tot timpul;
- `pierdut_s`, `cautare_s`: reacția la eșec.

## 6. Limite și ce urmează în P3

- Detecția și identificarea intrusului sunt emulate: detecția este perfectă cât timp intrusul este „vizibil”, fără ocluzii reale și fără alarme false. Detectorul lidar și senzorul de gard există în proiect (`perception:=lidar`), dar nu sunt măsurate aici.
- Căutarea merge doar spre poziția prezisă a intrusului (predicția din momentul pierderii); nu există încă o căutare sistematică a zonei (în spatele clădirilor). În P3: căutarea pe sectoare, cu ambii UGV dacă depozitul rămâne acoperit.
- Intrusul emulat nu există în Gazebo, deci lidarul și costmap-urile Nav2 nu îl văd: UGV-ul nu îl ocolește, iar distanța minimă de 1,5 m este păstrată doar de alocator (în WARN/CONTACT se retrage dacă e prea aproape). Am încercat intrusul ca sursă de obstacole în costmap-uri (nor de puncte): Nav2 abandona obiectivele de lângă el, iar alocatorul schimba rolurile între UGV-uri, așa că am renunțat. În P3: intrusul ca actor Gazebo, văzut de lidar.
- Rezultatele vin dintr-un singur traseu al intrusului (breșa de nord, spre depozit) și din doar 5 + 3 rulări. Marja de distanță depinde de întârzierea dintre detecție și avertizare, de aceea avertizarea pornește de la 4,5 m. Pe un calculator mai încărcat, intrusul se poate opri mai aproape de 1,5 m: în containerul de test cu 4 nuclee a trebuit să încetinesc Gazebo ca Nav2 să meargă la frecvența normală.
- Predarea către personal (pasul 7) și confirmarea operatorului sunt emulate între rulări; anularea de către operator nu este măsurată.
- În P3: misiunea întreagă, cu pașii 1-8, comparația predictiv-naiv pe cel puțin 10 rulări per configurație, soldatul GIR-1 și ocolirea la avertizare.

## Clipul (opțional)
`dovezi/clip.mp4`, 58 s, fără sunet: RViz și terminalul T2. Pornirea mediului, apoi o rulare nominală (`./2_pas.sh 1`: `OK`, confirmat) și una cu eșecul injectat (`./3_esec.sh 1`: `PIERDUT`, căutarea pornită, starea sigură confirmată), în final tabloul din RViz cu ținta capturată și ținta pierdută.
