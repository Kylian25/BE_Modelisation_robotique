import pandas as pd 
import os
import numpy as np  

cwd = os.getcwd()
csv_path = os.path.join(cwd,"code/params.csv")
df = pd.read_csv(csv_path, header=None, sep=',')

df = df.set_index(0)

A = pd.to_numeric(df.loc["A"]).dropna().to_numpy()
B = pd.to_numeric(df.loc["B"]).dropna().to_numpy()
Va = pd.to_numeric(df.loc["Va"]).dropna().to_numpy()
Vb = pd.to_numeric(df.loc["Vb"]).dropna().to_numpy()
Ka = pd.to_numeric(df.loc["Ka"]).dropna().to_numpy()
Kb = pd.to_numeric(df.loc["Kb"]).dropna().to_numpy()

T = float(pd.to_numeric(df.loc["T"]).dropna().iloc[0])
Te = float(pd.to_numeric(df.loc["Te"]).dropna().iloc[0])

