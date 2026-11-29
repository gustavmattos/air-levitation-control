"""Integra o sistema independentemente do diagrama e compara as trajetorias."""
from pathlib import Path
import json
import numpy as np
from scipy.integrate import solve_ivp
from conferencia_independente import NOM,control,acceleration,scenario

ROOT=Path(__file__).resolve().parent.parent
results=[]
for case in ['regulacao','seno','perturbacao','rob_0.8_1.2','rob_1.2_0.8']:
 for ctrl in ['PID','RL']:
    data=np.genfromtxt(ROOT/'dados'/f'sim_{case}_{ctrl}.csv',delimiter=',',names=True)
    t=data['t'];p,kind,_,_=scenario(case)
    def rhs(time,x):
        rr=np.array([np.interp(time,t,data[key]) for key in ['r','dr','ddr']])
        disturbance=np.interp(time,t,data['dist'])
        u,di,_=control(time,x,kind,ctrl,rr)
        return [x[1],acceleration(x[0],x[1],u,p)+disturbance,di]
    sol=solve_ivp(rhs,[t[0],t[-1]],[data['z'][0],data['vel'][0],data['integral'][0]],
                  t_eval=t,rtol=3e-10,atol=1e-12,max_step=.0025)
    assert sol.success and len(sol.t)==len(t)
    dz=float(np.max(np.abs(sol.y[0]-data['z'])));dv=float(np.max(np.abs(sol.y[1]-data['vel'])))
    # Os CSVs contem estados reamostrados linearmente a cada 5 ms.
    # Guardamos tambem o instante do maior desvio para avaliar essa interpolacao.
    result={'caso':case,'controlador':ctrl,'max_diferenca_z_m':dz,'max_diferenca_vel_m_s':dv,'instante_max_s':float(t[np.argmax(np.abs(sol.y[0]-data['z']))])}
    print(json.dumps(result),flush=True);results.append(result)
out={'metodo':'SciPy solve_ivp, equacoes diretas e entradas amostradas iguais as do Simulink',
     'rtol':3e-10,'atol':1e-12,'max_step_s':.0025,'ensaios':results,
     'maior_diferenca_z_m':max(q['max_diferenca_z_m'] for q in results),'limiar_conferencia_m':5e-5,'aprovado':all(q['max_diferenca_z_m']<5e-5 for q in results)}
(ROOT/'dados/validacao-independente.json').write_text(json.dumps(out,indent=2),encoding='utf-8')

assert out['aprovado'],out
