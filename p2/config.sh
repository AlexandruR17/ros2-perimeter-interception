# SAII4.0 · P2 · KITUL NAV2 · SETĂRILE PROIECTULUI. Singurul fișier de configurare pe care îl modificați.
# Proiect: interceptarea autonomă a amenințărilor fizice (baza fictivă FOB-3), pasul 5 din P1: interceptarea.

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
# WSL2: cu multe procese (doi roboți cu Nav2) descoperirea multicast nu găsește uneori toate nodurile.
# DESCOPERIRE=server pornește un server de descoperire Fast DDS pe 127.0.0.1 (în lansare) și toate
# procesele kitului (pas, emulator, ros2 CLI) îl folosesc. DESCOPERIRE=multicast: implicitul ROS 2.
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
# urmărirea, IFF și alocarea (modul contain), canalul radio simulat. perception:=emulated: fără
# actorul intrusului și fără senzorul de gard / detectorul lidar; detecția vine de la noduri/emulator.py.
# Fereastra Gazebo: HEADLESS=false ./1_mediu.sh   (implicit fără; totul se vede în RViz)
LANSARE="ros2 launch perimeter_defense_bringup m2_track.launch.py robots:=lup2,lup3 perception:=emulated \
qrf:=false dashboard:=false quality:=low headless:=\${HEADLESS:-true} \
discovery_server:=$SERVER_DESCOPERIRE discovery_port:=$PORT_DESCOPERIRE"

# --- nodurile voastre -----------------------------------------------------------
PAS="noduri/pas.py"                    # pasul 5, interceptarea (contractul din P1)
EMULATOARE="noduri/emulator.py"        # intrusul scriptat și detecția lui (emulată)
PARAMETRI_PAS=""                       # ex.: "-p mod:=naive" (varianta de referință din P1)
ESEC_DUPA_S=6.5                        # 3_esec.sh: intrusul se ascunde (fără detecții) la 6,5 s de la începutul rulării,
                                       # după ce ținta este ostilă și un UGV a fost alocat (aprox. 5 s)

# --- dependențe -----------------------------------------------------------------
# navigation2 este în specificație; aici doar ca să fie verificat de 0_verifica.sh și în MOD=gazebo
APT_SUPLIMENTARE="ros-jazzy-navigation2 ros-jazzy-nav2-bringup python3-scipy python3-pil"
