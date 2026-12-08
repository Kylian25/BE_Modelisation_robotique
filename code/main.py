import os
import sys
import time
import numpy as np
import matplotlib
import matplotlib.pyplot as plt

CODE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, CODE_DIR)    

os.chdir(os.path.dirname(CODE_DIR))
import params
os.chdir(CODE_DIR)

import modelisation.trajectoire_script as trajectoire
import modelisation.mgd as mgd
import modelisation.mgi as mgi
import modelisation.jacobienne as jacobienne
import modelisation.mdi as mdi
import thread_simu as sim

A, B = params.A, params.B                 # positions de départ / d'arrivée (m)
Va, Vb = params.Va, params.Vb             # vitesses en A et en B (m/s)
Ka, Kb = params.Ka, params.Kb             # accélérations en A et en B (m/s²)
T, Te = params.T, params.Te               # durée du mouvement (s), période d'échantillonnage (s)

t = np.arange(0, T + Te / 2, Te)          # instants d'échantillonnage 0, Te, ..., T
X, Xp, Xpp = map(np.array, trajectoire.traj(A, B, Va, Vb, Ka, Kb, t, T))
# X, Xp, Xpp : tableaux (3, N), lignes = x, y, z

v_oe = np.linalg.norm(Xp, axis=0)
a_oe = np.linalg.norm(Xpp, axis=0)

print("Erreur en position  à t=0 / t=T :", np.linalg.norm(X[:, 0] - A), np.linalg.norm(X[:, -1] - B))
print("Erreur en vitesse   à t=0 / t=T :", np.linalg.norm(Xp[:, 0] - Va), np.linalg.norm(Xp[:, -1] - Vb))
print("Erreur en accélér.  à t=0 / t=T :", np.linalg.norm(Xpp[:, 0] - Ka), np.linalg.norm(Xpp[:, -1] - Kb))
print("Vitesse max de l'OE : %.3f m/s | accélération max de l'OE : %.3f m/s²" % (v_oe.max(), a_oe.max()))



def marque_commutations(ax):
    """Temps de commutation : pour une loi polynomiale unique, uniquement t=0 et t=T."""
    for tc in (0, T):
        ax.axvline(tc, color="gray", linestyle="--", linewidth=0.8)

fig, ax = plt.subplots(3, 3, sharex=True, figsize=(12, 8))
lignes = (X, Xp, Xpp)
labels = (("x(t) (m)", "y(t) (m)", "z(t) (m)"),
          ("xp(t) (m/s)", "yp(t) (m/s)", "zp(t) (m/s)"),
          ("xpp(t) (m/s²)", "ypp(t) (m/s²)", "zpp(t) (m/s²)"))
for i in range(3):
    for j in range(3):
        ax[i, j].plot(t, lignes[i][j], color="rgb"[j])
        ax[i, j].set_ylabel(labels[i][j])
        ax[i, j].grid()
        marque_commutations(ax[i, j])
for j in range(3):
    ax[-1, j].set_xlabel("Temps (s)")
fig.suptitle("Trajectoire opérationnelle : position, vitesse, accélération")
fig.tight_layout()

fig, ax = plt.subplots(2, 1, sharex=True)
ax[0].plot(t, v_oe, "k")
ax[0].set_ylabel("Vitesse de l'OE (m/s)")
ax[1].plot(t, a_oe, "k")
ax[1].set_ylabel("Accélération de l'OE (m/s²)")
ax[1].set_xlabel("Temps (s)")
for a in ax:
    a.grid()
    marque_commutations(a)

fig = plt.figure()
ax3 = fig.add_subplot(111, projection="3d")
ax3.plot(X[0], X[1], X[2], "b", label="X(t)")
ax3.scatter(*A, color="green", s=80, label="A")
ax3.scatter(*B, color="red", s=80, label="B")
ax3.set_xlabel("x (m)")
ax3.set_ylabel("y (m)")
ax3.set_zlabel("z (m)")
ax3.set_title("Trajectoire opérationnelle 3D")
ax3.legend()

sim.init_simulation()                    
time.sleep(1.0)

# MGD : comparaison de notre modèle avec PyBullet (q = 0 au départ)
pos_sim, rot_sim = sim.get_ee_pose()
T06 = mgd.mgd(sim.get_q())
print("Erreur position MGD/PyBullet :", np.linalg.norm(pos_sim - mgd.mgd_Xp(T06)))
print("Erreur rotation MGD/PyBullet :", np.linalg.norm(rot_sim - mgd.mgd_Xr(T06)))

# MGI : un vecteur q pour chaque point X(t) de la trajectoire
q_list = np.array(mgi.mgi(sim.robot, sim.ee_index, X, sim.lock))

#Calcul Jacobienne 

J_pybullet = sim.calculate_jacobian()
print("Jacobienne PyBullet :\n", np.round(J_pybullet, 4))

Tij = []
for i in range(0,6):
  Tij.append(mgd.mgd(sim.link_state,i,i+1))

J_analytique = jacobienne.Jacobienne(Tij)
print("Jacobienne Analytique :\n",np.round(J_analytique, 4))

np.linalg.norm(J_pybullet-J_analytique)

# Courbes q(t), une couleur par articulation
plt.figure()
for i in range(q_list.shape[1]):
    plt.plot(t, q_list[:, i], label=f"q{i+1}")
plt.xlabel("Temps (s)")
plt.ylabel("q (rad)")
plt.title("Configurations articulaires q(t)")
plt.grid()
plt.legend()

Jac_list = []
for i in range(len(t)):
  Tij = []
  for j in range(0,6):
    Tij.append(mgd.mgd(q_list[i],j,j+1))
  Jac_list.append(jacobienne.Jacobienne(Tij))

qpt_list=np.array(mdi.mdi(Xp,Jac_list))

for i in range(qpt_list.shape[1]):
    plt.plot(Te, qpt_list[:, i], label=f"qpt{i+1}")


plt.xlabel("Temps T")
plt.ylabel("Valeur Configurations qpt")
plt.legend()
plt.title("Valeur des configurations qpt en fonction du temps")

sim.set_target(q_list[0])
time.sleep(2.0)
pos_mesuree = []
for q in q_list:
    sim.set_target(q)
    time.sleep(Te)
    pos_mesuree.append(sim.get_ee_pose()[0])
print("Erreur max de suivi X(t) (m) :", np.linalg.norm(np.array(pos_mesuree) - X.T, axis=1).max())

plt.show()                             
sim.stop_simulation()