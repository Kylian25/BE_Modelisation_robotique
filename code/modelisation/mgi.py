# MGI numérique : repris comme il était dans main.ipynb (cellule "Fonction MGI / MDI").
# Seul ajout : un lock optionnel, car la simulation tourne dans un thread
# et apparemment PyBullet n'est pas thread-safe (cf. thread_simu.lock).
import contextlib
import pybullet as p


def mgi(robot, end_eff_index, pos, lock=None):
    """MGI numérique PyBullet pour chaque point de la trajectoire.
    - pos : trajectoire opérationnelle, pos[0], pos[1], pos[2] = x(t), y(t), z(t)
    - retourne la liste des q (un vecteur de 6 angles par instant, convention PyBullet)."""
    lock = lock if lock is not None else contextlib.nullcontext()
    q_list = []
    for i in range(len(pos[0])):
        current_pos = [pos[0][i], pos[1][i], pos[2][i]]
        with lock:
            q_list.append(p.calculateInverseKinematics(robot, end_eff_index, current_pos))
    return q_list
