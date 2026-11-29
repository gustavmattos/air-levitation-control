"""Conferencia SciPy; as figuras e resultados finais sao do MATLAB/Simulink."""
from pathlib import Path
import json
import numpy as np
from scipy.integrate import solve_ivp

ROOT=Path(__file__).resolve().parent.parent
NOM=dict(a=.025,rhoa=1.184,rhob=10.4,k=.22,g=9.81)

def coefficients(p):
    return 3*p['rhoa']/(4*p['a']*p['rhob']),p['rhoa']*p['k']**2/p['rhob']

AL,BE=coefficients(NOM)
Z0=.3
C0=AL*NOM['k']**2/Z0**2-BE/Z0**3
U0=np.sqrt(NOM['g']/C0)
AZ=U0**2*(-2*AL*NOM['k']**2/Z0**3+3*BE/Z0**4)
AV=-2*AL*NOM['k']*U0/Z0
BU=2*C0*U0
KD,KP,KI=15.,75.,125.
PD=(KD+AV)/BU;PP=(KP+AZ)/BU;PI=KI/BU
KAW=5.

def smooth(t,start,duration):
    if t<=start:return 0.,0.,0.
    if t>=start+duration:return 1.,0.,0.
    q=(t-start)/duration
    return (10*q**3-15*q**4+6*q**5,
            (30*q**2-60*q**3+30*q**4)/duration,
            (60*q-180*q**2+120*q**3)/duration**2)

def reference(t,kind):
    if kind=='regulacao':
        s,d,dd=smooth(t,5,2)
        return np.array([.25+.1*s,.1*d,.1*dd])
    if kind=='seno':
        s,d,dd=smooth(t,2,3);w=2*np.pi*.1;ph=w*(t-2)
        return np.array([.3+.05*s*np.sin(ph),.05*(d*np.sin(ph)+s*w*np.cos(ph)),
                         .05*(dd*np.sin(ph)+2*d*w*np.cos(ph)-s*w*w*np.sin(ph))])
    if kind=='limites':
        s,d,dd=smooth(t,5,.25)
        return np.array([.15+.35*s,.35*d,.35*dd])
    return np.array([.3,0.,0.])

def acceleration(z,v,u,p):
    al,be=coefficients(p)
    return al*(v-p['k']*u/z)**2-be*u*u/z**3-p['g']

def control(t,x,kind,controller,ref_override=None):
    z,v,integ=x;r,dr,ddr=reference(t,kind) if ref_override is None else ref_override;e=r-z
    if controller=='PID':
        raw=U0+PP*e+PI*integ-PD*v
        u=np.clip(raw,0,10)
        return u,e+KAW*(u-raw)/PI,abs(u-raw)>1e-9
    nu=ddr+KD*(dr-v)+KP*e+KI*integ
    c=AL*NOM['k']**2/z**2-BE/z**3;b=-2*AL*NOM['k']*v/z;d=AL*v*v-NOM['g']
    assert c>0,(z,c)
    vertex=np.clip(-b/(2*c),0,10)
    amin=c*vertex**2+b*vertex+d;amax=max(d,100*c+10*b+d)
    feasible=np.clip(nu,amin,amax)
    delta=max(b*b-4*c*(d-feasible),0)
    roots=[(-b+np.sqrt(delta))/(2*c),(-b-np.sqrt(delta))/(2*c)]
    valid=[q for q in roots if -1e-7<=q<=10+1e-7]
    assert valid,(roots,nu,feasible)
    u=np.clip(valid[0],0,10)
    achieved=acceleration(z,v,u,NOM)
    return u,e+KAW*(achieved-nu)/KI,abs(feasible-nu)>1e-8

def scenario(name):
    p=NOM.copy();kind=name;z=.3;v=0.
    if name=='regulacao':z=.25
    if name=='limites':z=.15
    if name.startswith('ci_'):
        z,v={'ci_baixa':(.15,0),'ci_alta':(.45,0),'ci_velocidade':(.3,.05)}[name];kind='constante'
    if name.startswith('rob_'):
        _,sk,sr=name.split('_');p['k']*=float(sk);p['rhob']*=float(sr);kind='seno'
    return p,kind,z,v

def run_case(name,controller,rtol=2e-9,max_step=.005):
    p,kind,z,v=scenario(name);r=reference(0,kind)[0]
    integ=0.
    if controller=='PID' and name in ['regulacao','limites']:
        ue=np.sqrt(NOM['g']/(AL*NOM['k']**2/z**2-BE/z**3))
        integ=(ue-U0-PP*(r-z)+PD*v)/PI
    def rhs(t,x):
        u,di,_=control(t,x,kind,controller)
        dist=(.05*NOM['g']*(t>=12)-.075*NOM['g']*(24<=t<26)) if name=='perturbacao' else 0
        return [x[1],acceleration(x[0],x[1],u,p)+dist,di]
    def event(_,x):return min(x[0]-.08,.6-x[0])
    event.terminal=True;event.direction=-1
    sol=solve_ivp(rhs,[0,40],[z,v,integ],rtol=rtol,atol=1e-11,max_step=max_step,
                  dense_output=True,events=event)
    tt=np.arange(0,sol.t[-1]+1e-8,.005);xx=sol.sol(tt).T
    rr=np.array([reference(t,kind)[0] for t in tt])
    uu=np.array([control(t,s,kind,controller)[0] for t,s in zip(tt,xx)])
    invalid=np.array([control(t,s,kind,controller)[2] for t,s in zip(tt,xx)])
    use=tt>=10;err=rr-xx[:,0]
    result=dict(caso=name,controlador=controller,tf=float(sol.t[-1]),rms=float(np.sqrt(np.mean(err[use]**2))),
                maxerro=float(np.max(abs(err))),zmin=float(xx[:,0].min()),zmax=float(xx[:,0].max()),
                umin=float(uu.min()),umax=float(uu.max()),inviavel=float(np.mean(invalid)))
    return result,tt,xx,uu

def main():
    print(json.dumps(dict(U0=U0,AZ=AZ,AV=AV,BU=BU,PID=[PP,PI,PD],RL=[KP,KI,KD]),indent=2))
    names=['regulacao','seno','perturbacao','ci_baixa','ci_alta','ci_velocidade','limites']
    names += [f'rob_{k}_{r}' for k in [.8,1.,1.2] for r in [.8,1.,1.2]]
    out=[]
    for name in names:
        for controller in ['PID','RL']:
            result,*_=run_case(name,controller);out.append(result)
            print(json.dumps(result),flush=True)
    (ROOT/'dados/conferencia-python.json').write_text(json.dumps(out,indent=2),encoding='utf-8')

if __name__=='__main__':main()
