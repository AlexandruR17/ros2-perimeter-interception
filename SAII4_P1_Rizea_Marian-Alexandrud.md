# SAII4.0 · P1 · Misiunea și scenariile

- **Nume și prenume:** Rizea Marian-Alexandru
- **Program:** ISII
- **Titlul proiectului:** Interceptarea autonomă a amenințărilor fizice în perimetre militare folosind ROS 2 și Nav2
- **Proiect:** individual

## 1. Ce s-a schimbat față de P0

- **Ce am păstrat și ce am modificat:** Am păstrat procesul, baza fictivă FOB-3 și nucleul recomandat: alerta de la gard, urmărirea și interceptarea predictivă comparată cu cea naivă, cu trei roboți (configurația redusă are doi). Rolul robotului devine interceptare, nu reținere: robotul se poziționează între intrus și obiectiv, blochează accesul, avertizează și păstrează contactul până sosește personalul. Decizia de reținere și orice contact fizic rămân la om. Robotul de transport și custodia sunt scoase din misiune. Dronele, vehiculele, atacurile cibernetice, SROS2, baza de date și rapoartele PDF devin extensii sau material pentru dizertație. Lumea este simplificată (varianta fără decor exterior), pentru ca simularea să ruleze în timp real.
- **Perimetrul meu:** proiectul este individual. Folosesc ca atare Nav2 (localizare, planificare, control) și Gazebo. Realizez stratul de decizie: senzorul de gard, detecția persoanelor, urmărirea, identificarea și alocarea roboților.

## 2. Misiunea

- **Misiunea, într-o propoziție:** la o pătrundere în perimetru, flota de roboți ai ofițerului de serviciu oprește intrusul înainte de depozitul de muniție, prin blocare și avertizare, și păstrează contactul până când grupa de intervenție îl preia.
- **Cine pornește misiunea și cum:** un eveniment: întreruperea fasciculului senzorului de la o breșă sau o persoană necunoscută detectată de lidarul unui robot în patrulare. Operatorul nu trebuie să pornească misiunea, dar o supraveghează și o poate anula oricând.
- **Starea de început:** trei roboți patrulează pe rutele lor de sector și sunt localizați pe hartă. Sistemul cunoaște harta bazei, pozițiile breșelor, ale depozitului și ale zonelor autorizate, plus lista transponderelor proprii. Ca misiunea să poată porni, trebuie să fie adevărate trei condiții: cel puțin doi roboți localizați, legătura radio activă cu fiecare și interfața de comandă conectată.
- **Starea de sfârșit:** misiunea reușește când intrusul a fost oprit înainte de depozit, iar un membru al grupei de intervenție a ajuns lângă el și operatorul a confirmat „preluat”. În urmă rămân jurnalul incidentului (alertă, clasificări, roluri, momente, confirmări) și roboții reveniți la patrulare. Revenirea este un pas separat: dacă eșuează, nu anulează misiunea.
- **Cine folosește rezultatul:** ofițerul de serviciu, care vede situația și confirmă deciziile; grupa de intervenție, care primește poziția actualizată a intrusului; eu, la evaluare, prin jurnal.

## 3. Pașii misiunii (scenariul normal)

| Nr. | Pasul | Percepe | Decide | Execută | Confirmă |
|---|---|---|---|---|---|
| 1 | Detectează pătrunderea | fasciculul de la breșă; scanările lidar ale roboților | alertă reală sau zgomot (fascicul întrerupt pe cel puțin 2 raze) | creează o țintă ALERTĂ la breșă, cu incertitudine de 1,5 m; anunță operatorul | ținta apare în lista de ținte și pe interfață |
| 2 | Alocă roboții | ținta, pozițiile roboților, distanțele reale pe hartă | cine interceptează, cine păzește depozitul, cine blochează breșa | publică rolurile; oprește patrularea celor aleși; trimite obiective Nav2 | fiecare obiectiv este acceptat de Nav2 |
| 3 | Urmărește ținta | detecțiile lidar fuzionate de la toți roboții | ce detecție aparține cărei ținte | filtru Kalman; predicția traiectoriei pe 6 s | ținta confirmată după 3 detecții consecutive |
| 4 | Identifică persoana | transponderele, zonele autorizate, traseul persoanei | propriu, necunoscut sau ostil | clasifică ținta; alertează operatorul | clasificare stabilă timp de 2 s; operatorul confirmă alerta |
| 5 | Interceptează | traiectoria prezisă, harta distanțelor, poziția robotului | punctul de interceptare | navighează spre punct; recalculează la 0,3 s | robotul este la cel mult 3 m de intrus, între el și depozit |
| 6 | Blochează și avertizează | pozițiile intrusului, robotului și depozitului | dacă trebuie să se repoziționeze (intrusul ocolește) | avertizare sonoră și luminoasă; păstrează între 1,5 și 3 m | intrusul stă pe loc (sub 0,3 m/s) cel puțin 2 s sau se îndepărtează de depozit |
| 7 | Păstrează contactul și cheamă personalul | urmărirea; poziția grupei (transponderele soldaților) | — | transmite poziția intrusului grupei; rămâne în blocare | un soldat ajunge la sub 2 m de intrus și operatorul confirmă „preluat” |
| 8 | Revine la patrulare | harta, rutele | — | robotul reia patrularea; incidentul se închide în jurnal | obiectivele de patrulare sunt acceptate (poate eșua fără să anuleze misiunea) |

Confirmarea deosebește cele trei niveluri:
- **mișcare:** robotul a ajuns la punct, cu Nav2 raportând succes și distanța măsurată;
- **proces:** robotul este între intrus și depozit, iar intrusul a fost oprit;
- **predare:** persoana a fost preluată de om.

Nu există manipulare.

- **Contractul pasului 5 (interceptarea), care ține de contribuția mea:**
  - **Precondiții:** ținta este ALERTĂ sau OSTILĂ, în interiorul gardului; robotul este liber, localizat și are legătura radio activă.
  - **Cererea și parametrii:** identificatorul țintei și modul (predictiv sau naiv). Parametrii sunt viteza de planificare de 1,6 m/s, o marjă de 0,3 s și orizontul de predicție de 6 s.
  - **Pe parcurs:** punctul se recalculează la fiecare 0,3 s. Obiectivul Nav2 se retrimite doar dacă punctul s-a mutat cu peste 0,7 m. Interfața afișează timpul estimat al robotului și al intrusului până la punct.
  - **Condiția de succes, observabilă:** robotul este la cel mult 3 m de intrus și mai aproape de depozit decât el, pe drumul cel mai scurt spre depozit.
  - **Cauze de eșec:** niciun punct atins înaintea intrusului, Nav2 abandonează obiectivul, ținta este pierdută, intrusul ajunge la depozit, legătura radio se pierde.
  - **Timpul maxim:** dublul timpului estimat, dar cel mult 60 s. Dacă expiră, sistemul citește întâi poziția robotului și a țintei: dacă robotul este deja în poziție, pasul e considerat reușit.
  - **La anulare de către operator:** robotul oprește controlat, observă ținta din locul în care se află, apoi revine la patrulare.

## 4. Punctele de decizie

| Punctul de decizie (la ce pas) | Variantele posibile | Informația folosită | Regula sau modelul | Capacitatea inteligentă explorată? |
|---|---|---|---|---|
| Propriu sau necunoscut (4) | propriu / necunoscut / ostil | potrivirea cu un transponder (prag 2 m), zona autorizată, punctul de intrare, direcția spre depozit | propriu după două potriviri consecutive; ostil după 2 s fără transponder dacă a intrat printr-o breșă sau merge spre depozit; altfel necunoscut și verificat de operator | nu |
| Cine interceptează și ce roluri au ceilalți (2) | fiecare robot poate primi interceptare, pază la depozit sau blocarea breșei | timpul fiecărui robot până la punctul de interceptare, timpul intrusului până la depozit | se caută atribuirea cu timpul total minim; un robot rămâne mereu la pază când sunt cel puțin doi disponibili; atribuirea se schimbă doar dacă cea nouă e mai bună cu peste max(1 s, 15%) | da |
| Unde interceptează (5) | un punct pe traiectoria prezisă / ultima poziție măsurată / poziția de pază | traiectoria prezisă pe 6 s, distanța reală pe hartă | primul punct prezis la care robotul ajunge înaintea intrusului; dacă nu există, robotul merge în poziția de blocare din fața depozitului | da |
| Repoziționare la blocare (6) | rămâne / se mută în fața intrusului | unghiul dintre intrus, robot și depozit | se mută dacă intrusul iese din conul de 45° din fața depozitului | nu |
| Doi intruși simultan (2) | ordinea în care sunt tratați | timpul fiecăruia până la depozit | cel mai urgent primește primul robot liber; paza rămâne la depozit | nu |
| Când se renunță (3, 5) | continuă / caută / revine la patrulare | timpul de la ultima detecție, poziția față de gard | căutare în punctul prezis după 1,5 s fără detecție; renunță după 20 s sau când persoana a ieșit din perimetru (robotul nu iese niciodată din bază) | nu |

- **Capacitatea inteligentă explorată:** alocarea rolurilor cu interceptare predictivă. Lanțul este următorul:
  - **Informația folosită:** traiectoria prezisă a intrusului, distanța reală de deplasare pe hartă pentru fiecare robot (pe lângă clădiri) și timpul intrusului până la depozit.
  - **Alternativele:** pentru fiecare robot, ce rol primește și în ce punct merge.
  - **Regula:** atribuirea cu timpul total minim, plus un robot mereu la pază. Un robot care nu poate ajunge înaintea intrusului este penalizat cu 30 s și ajunge, de obicei, la blocare.
  - **Comportamentul rezultat:** un robot taie drumul intrusului în loc să alerge după el, iar depozitul nu rămâne niciodată neacoperit.
- **Cum verific că ajută:** aceleași scenarii (rută, moment de pornire, poziția roboților), o dată cu varianta de referință naivă și o dată cu varianta predictivă.
  - **Varianta naivă:** fiecare robot merge la ultima poziție măsurată a celei mai apropiate ținte și nimeni nu păzește.
  - **Indicatori:** procentul de intruși opriți înainte de depozit, distanța minimă dintre intrus și depozit, timpul de la alertă la contact.

## 5. Eșecurile și scenariul de eșec

| Eșecul | La ce pas apare | Condiția de detectare | Reacția sistemului | Criteriul de reluare sau chemarea operatorului |
|---|---|---|---|---|
| Intrus pierdut din urmărire (ascuns după o clădire) | 3, 5 | nicio detecție asociată timp de 1,5 s | ținta trece în PIERDUT; robotul caută în punctul prezis la 2 s; ceilalți roboți rămân la pază și blocare | regăsit (detecție la sub 3 m de predicție) → interceptarea continuă; după 20 s fără detecție, operatorul este anunțat și roboții revin la patrulare, cu paza menținută |
| Robot fără legătură radio | oricare | nicio poziție de la robot pe canalul flotei timp de 3 s | robotul trece singur în starea sigură; alocarea îl scoate din calcul; o țintă apărută în zona lui estimată, care se mișcă la fel, nu este interceptată | legătura revine timp de 5 s → robotul reintră în alocare; altfel operatorul este anunțat |
| Navigație eșuată (drum blocat) | 5, 8 | Nav2 raportează abandon după recuperările lui | se recalculează punctul; dacă eșuează de două ori, robotul trece în blocare la depozit, iar alt robot primește interceptarea | robotul reușește un obiectiv nou; după trei eșecuri, operatorul este anunțat |
| Intrusul ajunge la depozit | 5, 6 | ținta este la sub 2 m de intrarea depozitului | alertă „obiectiv compromis” către operator; roboții blochează breșele de ieșire | operatorul decide; misiunea se încheie ca eșec |
| Personalul nu ajunge | 7 | niciun soldat la sub 2 m de intrus în 120 s | robotul păstrează blocarea; operatorul primește o nouă alertă | operatorul confirmă preluarea sau anulează misiunea |

- **Starea sigură:** robotul nu mai urmărește nicio țintă și reduce viteza la 0,5 m/s. Merge la cel mai apropiat punct de pe ruta lui de patrulare, apoi așteaptă acolo. Indiferent de stare, nu se apropie la mai puțin de 1,5 m de o persoană.
- **Scenariul de eșec, complet: intrusul pierdut din urmărire.**
  - **Cum îl provoc:** intrusul intră prin breșa de nord, iar traseul lui scriptat trece prin spatele hangarului, unde nu-l vede niciun lidar.
  - **Ce face sistemul:**
    - alerta pornește misiunea: LUP-2 primește interceptarea, LUP-3 paza la depozit, iar LUP-1 blocarea breșei;
    - după 1,5 s fără detecție, ținta devine PIERDUT, iar LUP-2 merge în punctul prezis la 2 s;
    - LUP-3 rămâne în fața depozitului, deci obiectivul rămâne acoperit;
    - când intrusul iese de după hangar, o detecție la sub 3 m de predicție readuce ținta în starea URMĂRIT, iar interceptarea continuă din pasul 5.
  - **Cum se încheie:** dacă intrusul nu reapare în 20 s, sistemul anunță operatorul și LUP-2 și LUP-1 revin la patrulare. LUP-3 rămâne la pază până când operatorul închide alerta.
- **Diagrama comportamentului** (mașina de stări a unui robot; evenimentul, apoi condiția în paranteze drepte):

```
PATRULARE --(alertă sau țintă ostilă [robot ales pentru interceptare])--> INTERCEPTARE
PATRULARE --(alertă [robot ales pentru pază/blocare])--> PAZĂ / BLOCARE BREȘĂ
INTERCEPTARE --(în poziție [≤ 3 m, între intrus și depozit])--> BLOCARE ȘI AVERTIZARE
BLOCARE ȘI AVERTIZARE --(intrus oprit [viteză < 0,3 m/s timp de 2 s])--> MENȚINERE CONTACT
MENȚINERE CONTACT --(soldat la intrus [≤ 2 m] și ACK operator)--> REVENIRE --(obiectiv acceptat)--> PATRULARE
INTERCEPTARE / BLOCARE --(fără detecție [1,5 s])--> CĂUTARE
CĂUTARE --(detecție [≤ 3 m de predicție])--> INTERCEPTARE
CĂUTARE --(timp expirat [20 s])--> REVENIRE  (operator anunțat)
INTERCEPTARE --(niciun punct atins primul)--> PAZĂ / BLOCARE BREȘĂ
oricare --(intrus în afara gardului)--> REVENIRE
oricare --(legătură pierdută [3 s])--> STARE SIGURĂ --(legătură refăcută [5 s])--> PATRULARE
oricare --(anulare operator)--> REVENIRE
```

Ramurile care doar anunță operatorul (căutare expirată, personalul nu ajunge) nu marchează pasul ca reușit: misiunea se încheie ca nereușită sau rămâne în așteptare.

## 6. De la misiune la specificație

- **Subsistemele necesare:**
  - **navigația:** Nav2 cu AMCL, reutilizat și configurat pentru trei roboți, cu spații de nume separate;
  - **percepția:** senzorul de gard, detecția persoanelor din lidar, urmărirea și identificarea, realizate de mine;
  - **coordonarea:** alocarea rolurilor și interceptarea, realizate de mine;
  - **interfața operatorului:** hartă tactică web prin rosbridge, realizată de mine pe biblioteci existente.

  Nu există manipulare sau mecanism propriu.
- **Interfețele dintre subsisteme** (toate pozițiile sunt în metri, în reperul `map`, cu marcaj de timp):

| Interfața | Informația | Răspuns sau erori |
|---|---|---|
| `/perimeter/fence_alert` | breșa și poziția ei, incertitudinea (m) | — |
| `/perimeter/detections` | poziția și lățimea persoanelor detectate (m) | o scanare cu localizare neconsistentă (sub 60% puncte explicate de hartă) este ignorată |
| `/threats/tracks`, `/threats/predicted_paths` | poziție (m), viteză (m/s), covarianță (m²), stare; traiectorie la pași de 0,2 s pe 6 s | — |
| `/perimeter/transponders`, `/fleet/transponders` | identitate și poziție (m), 1 Hz pentru personal și 5 Hz pentru roboți | lipsa mesajelor înseamnă legătură pierdută |
| `/threats/classification` | propriu / necunoscut / ostil pentru fiecare țintă | — |
| `/lupN/navigate_to_pose` (acțiune Nav2) | poziția țintă (m, rad) | feedback: distanța rămasă; rezultat: reușit, abandonat, anulat |
| `/fleet/roles` | rolul fiecărui robot, ținta și timpul estimat (s) | — |
| `/c2/operator_log` | confirmările și anulările operatorului | — |

- **Componente reutilizate și contribuția individuală:**
  - **luate ca atare:** ROS 2 Jazzy, Gazebo Harmonic, Nav2, rosbridge;
  - **configurate:** parametrii Nav2 pentru trei roboți, modelul robotului (de tipul Jackal), lumea bazei;
  - **realizate de mine:** pachetul `perimeter_defense`, cu senzorul de gard, detecția, urmărirea, identificarea, alocarea rolurilor, interceptarea predictivă, blocarea și starea sigură, plus testele unitare și scripturile de evaluare.
- **Criterii măsurabile:** fiecare configurație (predictiv și naiv, cu doi și cu trei roboți) se repetă de cel puțin 10 ori. Pentru fiecare rulare înregistrez momentele alertei, clasificării, contactului și preluării, distanța minimă dintre intrus și depozit, rolurile și clasificările false. Poziția reală a intrusului este folosită doar de scriptul de evaluare.
  - **scenariul nominal:**
    - cel puțin 80% dintre intruși opriți înainte de depozit în modul predictiv, mai mult decât în modul naiv;
    - timpul de la alertă la contact sub 20 s;
    - nicio interceptare a personalului propriu sau a unui robot propriu;
  - **scenariul de eșec:**
    - căutarea pornește în cel mult 2 s de la pierderea țintei;
    - ținta este regăsită sau operatorul este anunțat în cel mult 20 s;
    - depozitul rămâne păzit pe toată durata;
    - un robot fără legătură intră în starea sigură în cel mult 3 s și nu este interceptat de ceilalți.

## 7. Ce voi simula

| Element | Simulat (cu fizică sau geometrie) | Emulat (un nod generează valorile) | Exclus din demonstrație |
|---|---|---|---|
| Robotul și mișcările lui | trei roboți cu tracțiune diferențială în Gazebo, cu Nav2 | zgomotul odometriei | robotul de transport |
| Mediul și obstacolele | baza simplificată: gard, breșe, clădiri, depozit | — | decorul din afara gardului |
| Senzorii și valorile lor | lidar 2D pe fiecare robot; fasciculul de la breșe | transponderele (poziție cu zgomot de 1 m); avertizarea sonoră și luminoasă, ca mesaj pe interfață | camera robotului |
| Interacțiunile fizice | intrusul și soldații, ca actori animați | reacția intrusului la blocare (se oprește sau ocolește, după script); pierderea legăturii radio | orice contact fizic și reținerea |
| Personalul de intervenție | soldat ca actor animat | deplasarea lui spre intrus, la apelul sistemului | — |

- **Scena de demonstrație:**
  - **nominal:** intrusul intră prin breșa de nord; un robot îl interceptează înainte de depozit, altul păzește depozitul, al treilea blochează breșa; un soldat ajunge și preia intrusul, iar roboții revin la patrulare. Rulez aceeași scenă și în modul naiv, unde intrusul ajunge mai aproape de depozit sau chiar la el.
  - **eșec:** intrusul se ascunde după hangar; ținta este pierdută, robotul caută în punctul prezis, depozitul rămâne păzit, iar ținta este regăsită sau operatorul este anunțat.

  Pe interfață și în RViz se văd alerta, rolurile, punctul de interceptare, starea fiecărui robot și jurnalul.
- **Criteriul de succes, măsurabil:** pe cel puțin 10 rulări per configurație, modul predictiv oprește intrusul înainte de depozit mai des decât modul naiv, cu cel puțin 80% reușită. În toate rulările nu are loc nicio interceptare a personalului sau a roboților proprii. Scenariul de eșec se încheie de fiecare dată fie cu regăsirea țintei, fie cu anunțarea operatorului, fără ca depozitul să rămână neacoperit.

## 8. Întrebări pentru echipa didactică

- Este acceptabil ca reacția intrusului la blocare (se oprește sau ocolește) și sosirea personalului să fie scriptate, iar evaluarea să compare modurile pe aceleași scripturi?
