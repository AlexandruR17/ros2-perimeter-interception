# SAII4.0 · P3 · KITUL NAV2 · SETĂRILE PROIECTULUI. Singurul fișier de configurare pe care îl modificați.
# Proiect: interceptarea autonomă a amenințărilor fizice (baza fictivă FOB-3).
# Secțiunile până la „P3 · misiunea" sunt cele din P2, cu două adăugiri: GIR-1 pornește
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
# urmărirea, IFF și alocarea (modul contain), canalul radio simulat, plus soldatul GIR-1
# (qrf:=true) care preia intrusul. perception:=emulated: fără actorii intrușilor și fără
# senzorul de gard / detectorul lidar; detecțiile vin de la noduri/emulator.py.
# handover_confirm:=operator: predarea se face numai după confirmare pe /c2/ack; în misiune,
# confirmarea o dă pasul de predare, în numele operatorului (vezi CITESTE.md, secțiunea 5).
# emulated_intruders: numele intrușilor emulați, ca soldatul GIR-1 să îi poată vedea.
# Fereastra Gazebo: HEADLESS=false ./1_mediu.sh   (implicit fără; totul se vede în RViz)
LANSARE="ros2 launch perimeter_defense_bringup m2_track.launch.py robots:=lup2,lup3 perception:=emulated \
qrf:=true handover_confirm:=operator emulated_intruders:=I1,I2,I3 dashboard:=false quality:=low \
headless:=\${HEADLESS:-true} discovery_server:=$SERVER_DESCOPERIRE discovery_port:=$PORT_DESCOPERIRE"

# --- nodurile voastre -----------------------------------------------------------
PAS="noduri/pas.py"                    # pasul 5, interceptarea (contractul din P1), rulat singur de 2_pas.sh
EMULATOARE="noduri/emulator.py"        # intrușii scriptați și detecția lor (emulată)
PARAMETRI_PAS="-p viteza_intrus:=0.6"  # viteza de mers folosită la marja din CSV-ul pașilor
ESEC_DUPA_S=6.5                        # 3_esec.sh: intrusul se ascunde la 6,5 s de la începutul rulării

# --- P3 · misiunea -------------------------------------------------------------
MISIUNE="noduri/misiune.py"            # misiunea: înlănțuie pașii, decizia, eșecul de la mijloc
SCENARII="date/scenarii.json"          # incidentele fiecărei misiuni (aceleași la referință și inteligent)
ESEC_MISIUNE_DUPA_S=60.0               # 5_esec_misiune.sh: intrusul urmărit se ascunde la 60 s de la
                                       # începutul misiunii, adică la a doua sarcină, nu la prima
PARAMETRI_MISIUNE=""                   # ex.: "-p orizont_s:=35.0"
METRICA="contact_mediu_s"              # 6_compara.sh: secundele medii de la alarmă la contact
SENS_METRICA="min"                     # mai mic = mai bine (criteriul din P1: contact sub 20 s)
# Decizia NU se setează aici: ./4_misiune.sh rulează regula de referință; DECIZIE=inteligent ./4_misiune.sh 3

# --- dependențe -----------------------------------------------------------------
APT_SUPLIMENTARE="ros-jazzy-navigation2 ros-jazzy-nav2-bringup python3-scipy python3-pil"
