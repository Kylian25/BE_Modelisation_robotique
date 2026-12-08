import numpy as np

def mdi(vit, Jac_list):
    qpt_list = []
    for i in range(len(vit[0])):
        current_vit = np.array([vit[0][i], vit[1][i], vit[2][i]])
        J_lin = np.array(Jac_list[i])[:3, :]      
        qpt = np.linalg.pinv(J_lin) @ current_vit    
        qpt_list.append(qpt)
    return qpt_list