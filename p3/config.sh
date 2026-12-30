# SAII4.0 · P3 · KITUL NAV2 · SETĂRILE PROIECTULUI. Singurul fișier de configurare pe care îl modificați.
# Proiect: interceptarea autonomă a amenințărilor fizice (baza fictivă FOB-3).
# Secțiunile până la „P3 · misiunea" sunt cele din P2, cu două adăugiri: militarii GIR pornesc
# (qrf:=true), pentru pasul de predare, iar emulatorul publică mai mulți intruși.

# --- identificare ---------------------------------------------------------------
NUME="Rizea_Marian_Alexandru"

# --- modul de lucru -------------------------------------------------------------
# gazebo: simularea proprie (lumea FOB-3, doi UGV cu Nav2), pornită prin LANSARE; pachetele sunt în ws/src.
MOD="gazebo"

# --- MOD=nav2 (nefolosit) ---------------------------------------------------------
LUME="fob3"                    # lumea FOB-3 din ws/src (perimeter_defense_world), pornită de LANSARE
HARTA=""
X0=0.0; Y0=0.0; YAW0=0.0
NAV2_TOLERANTA=""

# --- descoperirea DDS -------------------------------------------------------------
# WSL2: cu multe procese (doi roboți cu Nav2, un soldat) descoperirea multicast nu găsește uneori
# toate nodurile. DESCOPERIRE=server pornește un server de descoperire Fast DDS pe 127.0.0.1 (în
# lansare) și toate procesele kitului (misiune, pași, emulator, ros2 CLI) îl folosesc.
DESCOPERIRE="${DESCOPERIRE:-server}"
PORT_DESCOPERIRE=11811
if [ "$DESCOPERIRE" = "server" ]; then
  export ROS_DISCOVERY_SERVER="127.0.0.1:$PORT_DESCOPERIRE"
  export ROS_SUPER_CLIENT=true        # ros2 node list / rqt_graph văd toate nodurile
  SERVER_DESCOPERIRE=true
else
  unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
  SERVER_DESCOPERIRE=false
fi
export GZ_IP=127.0.0.1                # transportul Gazebo pe loopback (ca în lansare)

# --- MOD=gazebo -----------------------------------------------------------------
# Doi UGV (LUP-2 pe ruta de est, LUP-3 în centru, lângă depozit), Nav2 + AMCL pentru fiecare,
# urmărirea, IFF și alocarea (modul contain), plus militarii din grupa de intervenție rapidă
# (qrf:=true): GIR-1 ... GIR-5 stau ficși la posturile lor din zones.yaml și pleacă doar când
# un UGV în contact cere personal. Militarii în patrulare (soldiers:=true) NU se pornesc aici:
# cu perception:=emulated militarii nu sunt văzuți de urmăritor, deci reperul lor (transponder,
# eroare ~1 m) nu are track propriu și stă lângă track-urile altora; cei din patrulare umblă prin
# toată baza, iar un reper care însoțește un track destul timp îl face „propriu" (IFF), adică
# misiunea rămâne fără țintă. Militarii GIR stau pe loc și pleacă doar când sunt chemați, iar
# IFF cere acum 4 potriviri consecutive (iff.min_matches), cât să nu ajungă o trecere pe lângă
# intrus să îl identifice drept propriu. perception:=emulated: fără actorii intrușilor și fără
# senzorul de gard / detectorul lidar; detecțiile vin de la noduri/emulator.py.
# handover_confirm:=operator: predarea se face numai după confirmare pe /c2/ack; în misiune,
# confirmarea o dă pasul de predare, în numele operatorului (vezi CITESTE.md, secțiunea 5).
# emulated_intruders: numele intrușilor emulați, ca militarii GIR să îi poată vedea.
# Fereastra Gazebo: HEADLESS=false ./1_mediu.sh   (implicit fără; totul se vede în RViz)
# Echipa de intervenție din afara bazei (sirenă, dubă, militari, doi roboți de cercetare):
# INTERVENTIE=true ./1_mediu.sh. Implicit stinsă, ca rulările măsurate să rămână cele măsurate.
# Centrul de comandă (tabloul misiunii, harta, alertele, în browser pe
# http://localhost:2525): PANOU=true ./1_mediu.sh. Implicit stins, pentru că nu e nevoie de el ca să
# ruleze misiunile, cere încă două noduri și rosbridge (ros-jazzy-rosbridge-server), iar pe o mașină
# încărcată orice consumator în plus se vede în timpii din rezultate.
# Fereastra RViz: RVIZ=false ./1_mediu.sh o stinge. Implicit pornită, fiindcă acolo se vede tot, și
# toate rulările din rezultate/ sunt făcute cu ea pornită, pe valorile implicite. Comutatorul există
# pentru o mașină care nu face față: pe WSL, fără accelerare grafică, RViz randează meshurile pe
# procesor și poate lua cinci-șase nuclee.
LANSARE="ros2 launch perimeter_defense_bringup m2_track.launch.py robots:=lup2,lup3 perception:=emulated \
qrf:=true handover_confirm:=operator emulated_intruders:=I1,I2,I3 quality:=low \
dashboard:=\${PANOU:-false} reinforcement:=\${INTERVENTIE:-false} \
headless:=\${HEADLESS:-true} rviz:=\${RVIZ:-true} \
discovery_server:=$SERVER_DESCOPERIRE discovery_port:=$PORT_DESCOPERIRE"

# --- nodurile voastre -----------------------------------------------------------
PAS="noduri/pas.py"                    # pasul 5, interceptarea (contractul din P1), rulat singur de 2_pas.sh
EMULATOARE="noduri/emulator.py"        # intrușii scriptați și detecția lor (emulată)
PARAMETRI_PAS="-p viteza_intrus:=0.6"  # viteza de mers folosită la marja din CSV-ul pașilor
ESEC_DUPA_S=6.5                        # 3_esec.sh: intrusul se ascunde la 6,5 s de la începutul rulării

# --- P3 · misiunea -------------------------------------------------------------
MISIUNE="noduri/misiune.py"            # misiunea: înlănțuie pașii, decizia, eșecul de la mijloc
SCENARII="date/scenarii.json"          # incidentele fiecărei misiuni (aceleași la referință și inteligent)
ESEC_MISIUNE_DUPA_S=22.0               # 5_esec_misiune.sh: intrusul urmărit se ascunde la 22 s de la
                                       # începutul misiunii, adică în timpul celei de-a doua sarcini
                                       # (prima se încheie pe la 15-20 s), nu la prima
PARAMETRI_MISIUNE=""                   # ex.: "-p orizont_s:=35.0"
# 6_compara.sh: marja minimă a misiunii, adică secundele care îi mai rămăseseră până la depozit
# celui oprit cel mai târziu (din adevărul emulatorului). Asta măsoară decizia: ordinea a două
# incidente aproape simultane nu schimbă media secundelor până la contact, dar schimbă cât de
# aproape de obiectiv a ajuns cel urgent. În CSV sunt și contact_mediu_s și contact_max_s.
METRICA="marja_min_s"
SENS_METRICA="max"                     # mai mare = mai bine (nimeni nu ajunge aproape de depozit)
# Decizia NU se setează aici: ./4_misiune.sh rulează regula de referință; DECIZIE=inteligent ./4_misiune.sh 3

# --- dependențe -----------------------------------------------------------------
APT_SUPLIMENTARE="ros-jazzy-navigation2 ros-jazzy-nav2-bringup python3-scipy python3-pil"
