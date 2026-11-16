#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Mon Nov 16 14:49:33 2026

@author: mryoungsteer
"""
import numpy as np
def CalculMDI (Jac,x_vit):
    res=(np.linalg.inv(Jac))
    return res
