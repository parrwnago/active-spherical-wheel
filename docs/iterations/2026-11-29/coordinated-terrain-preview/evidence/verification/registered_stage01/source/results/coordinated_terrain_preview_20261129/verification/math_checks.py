"""Independent I111 frame/rolling arithmetic, no feature or primary metric imports."""
import numpy as np

def rotation_vector(phi):
 p=np.asarray(phi,float);a=float(np.linalg.norm(p));K=np.array([[0.,-p[2],p[1]],[p[2],0.,-p[0]],[-p[1],p[0],0.]])
 return np.eye(3)+(1.-a*a/6.+a**4/120. if a<1e-5 else np.sin(a)/a)*K+(.5-a*a/24.+a**4/720. if a<1e-5 else (1.-np.cos(a))/(a*a))*(K@K)

def minimal_up_rate(theta,rate,eq_rotation,actual_rotation,epsilon=1e-6):
 theta,rate=np.asarray(theta,float),np.asarray(rate,float);q=np.r_[theta,0.];v=np.r_[rate,0.];R=rotation_vector(q);dR=(rotation_vector(q+epsilon*v)-rotation_vector(q-epsilon*v))/(2*epsilon);S=dR@R.T;omega=np.array([S[2,1]-S[1,2],S[0,2]-S[2,0],S[1,0]-S[0,1]])*.5;up=R[:,2];minimal=omega-up*float(omega@up);world=np.asarray(eq_rotation)@minimal;body=np.asarray(actual_rotation).T@world
 return dict(raw_equilibrium=omega,minimal_equilibrium=minimal,world=world,body=body,up_world=np.asarray(eq_rotation)@up,up_dot_world=np.asarray(eq_rotation)@dR[:,2])

def allocation_optimality(matrix,rhs,drive,scale,bounds,tolerance=2e-7):
 A=np.asarray(matrix,float)*scale;b=np.asarray(rhs,float);z=np.asarray(drive,float)/scale;caps=np.asarray(bounds,float)/scale;grad=A.T@(A@z-b);atlo=z<=-caps+1e-8;athi=z>=caps-1e-8;free=~(atlo|athi);violation=np.where(atlo,np.maximum(-grad,0),np.where(athi,np.maximum(grad,0),abs(grad)))
 return dict(gradient=grad,maximum_KKT_violation=float(np.max(violation)),bounds_ok=bool(np.all(abs(z)<=caps+1e-9)),passed=bool(np.max(violation)<=tolerance and np.all(abs(z)<=caps+1e-9)))
