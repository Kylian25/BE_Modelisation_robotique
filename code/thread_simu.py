# =============================================================================
# thread_simu.py : version "fonctions" de thread_simulation.py
# Rien ne s'exécute à l'import : main.py appelle les fonctions ci-dessous.
# Principe inchangé : un thread tourne en arrière-plan, applique en boucle la
# consigne articulaire courante (contrôle en position) et fait avancer PyBullet.
# =============================================================================
import os
import time
import math
import threading
import numpy as np
import pybullet as p
import pybullet_data
import ressources.affiche as affiche

# Chemin absolu de l'URDF (construit depuis l'emplacement de ce fichier) :
# on ne dépend plus du dossier depuis lequel on lance le script.
CODE_DIR = os.path.dirname(os.path.abspath(__file__))
URDF_PATH = os.path.join(CODE_DIR, "ressources", "staubli",
                         "staubli_tx60_support", "urdf", "tx60l.urdf")

DT = 0.001          # pas de PyBullet (s)
KP, KV = 1.0, 1.0   # gains du contrôle en position

# --- état partagé entre le thread et le programme principal ---
lock = _lock = threading.Lock()   # PyBullet n'est pas thread-safe : TOUT appel p.* passe par ce verrou
_running = False
_target = [0.0] * 6        # consigne articulaire envoyée au robot
_thread = None
_repere = []               # ids des 3 axes du repère outil
robot = None
control_joints = []
ee_index = None

flange_index = ee_index



def init_simulation(gui=True, gravity=-9.81):
    """Connecte PyBullet, charge sol + robot, crée le repère outil, lance le thread.
    Retourne (robot, control_joints, ee_index)."""
    global robot, control_joints, ee_index, _running, _thread, _repere

    p.connect(p.GUI if gui else p.DIRECT)
    p.setGravity(0, 0, gravity)
    p.setPhysicsEngineParameter(fixedTimeStep=DT, numSubSteps=1)
    p.resetDebugVisualizerCamera(2.0, 50, -35, (0., 0., 0.))
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)

    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.loadURDF("plane.urdf")
    robot = p.loadURDF(URDF_PATH, [0, 0, 0], [0, 0, 0, 1],
                       flags=p.URDF_USE_INERTIA_FROM_FILE, useFixedBase=True)

    nja = p.getNumJoints(robot) - 3          # les 3 derniers joints sont fixes (cf. URDF)
    control_joints = list(range(nja))        # 6 joints commandables
    ee_index = control_joints[-1] + 1        # repère de l'outil (OT), comme dans thread_simulation.py
    link_state = p.getLinkState(robot, ee_index)
    link_pos = link_state[4]
    link_ori = link_state[5]
    affiche.draw_coordinate_frame([0, 0, 0], [0, 0, 0, 1], length=1.0)  # repère monde
    _repere = _creer_repere_outil()

    _running = True
    _thread = threading.Thread(target=_boucle, daemon=True)
    _thread.start()
    return robot, control_joints, ee_index


def _creer_repere_outil(length=0.1, radius=0.003):
    """3 cylindres (rouge/vert/bleu) sans collision = axes x,y,z de l'outil."""
    axes = [([1, 0, 0, 1], [length / 2, 0, 0], p.getQuaternionFromEuler([0, math.pi / 2, 0])),
            ([0, 1, 0, 1], [0, length / 2, 0], p.getQuaternionFromEuler([-math.pi / 2, 0, 0])),
            ([0, 0, 1, 1], [0, 0, length / 2], [0, 0, 0, 1])]
    ids = []
    for rgba, frame_pos, frame_ori in axes:
        vis = p.createVisualShape(p.GEOM_CYLINDER, radius=radius, length=length, rgbaColor=rgba,
                                  visualFramePosition=frame_pos, visualFrameOrientation=frame_ori)
        ids.append(p.createMultiBody(baseMass=0, baseVisualShapeIndex=vis, baseCollisionShapeIndex=-1))
    return ids


def _boucle():
    """Corps du thread : consigne -> contrôle en position -> pas de simulation."""
    zero = [0.0] * len(control_joints)
    n = len(control_joints)
    while _running:
        with _lock:
            p.setJointMotorControlArray(robot, control_joints, p.POSITION_CONTROL,
                                        targetPositions=_target, targetVelocities=zero,
                                        positionGains=[KP] * n, velocityGains=[KV] * n)
            p.stepSimulation()
            # le repère outil suit le robot
            st = p.getLinkState(robot, ee_index, computeForwardKinematics=1)
            for i in _repere:
                p.resetBasePositionAndOrientation(i, st[4], st[5])
        time.sleep(DT)   # DT = pas de simu -> simulation ~ temps réel


# ----------------------- fonctions appelées par main.py -----------------------
def set_target(q):
    """Change la consigne articulaire (rad, convention PyBullet)."""
    global _target
    with _lock:
        _target = list(q)


def get_q():
    """Angles articulaires mesurés (rad, convention PyBullet)."""
    with _lock:
        return np.array([s[0] for s in p.getJointStates(robot, control_joints)])


def get_ee_pose():
    """Pose du repère outil dans le monde : (position 3, matrice de rotation 3x3)."""
    with _lock:
        st = p.getLinkState(robot, ee_index, computeForwardKinematics=1)
    # indices 4 et 5 = repère du link (celui du MGD), et non le centre de masse (0 et 1)
    return np.array(st[4]), np.array(p.getMatrixFromQuaternion(st[5])).reshape(3, 3)


def stop_simulation():
    """Arrêt propre : stoppe le thread puis déconnecte PyBullet."""
    global _running
    _running = False
    _thread.join()
    p.disconnect()

def calculate_jacobian():
    zero_vec = [0.0] * len(control_joints)

    jac_t, jac_r = p.calculateJacobian(
    bodyUniqueId=robot,
    linkIndex=ee_index,
    localPosition=link_state[2],
    objPositions=list(link_state),
    objVelocities=zero_vec,
    objAccelerations=zero_vec
)

    J_pybullet = np.vstack((np.array(jac_t), np.array(jac_r)))
    return J_pybullet