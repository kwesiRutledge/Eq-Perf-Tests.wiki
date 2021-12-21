# Affine Systems

The fundamental control system used in this library is the discrete-time, affine system. In math, this is a system whose state at time t is $x_t$ updates over time according to the equation:

$x_{t+1} = Ax_t + Bu_t + f$ where there is also an input $u_t$ that the controller or user can provide to impact what the next state will be. To create a system of that form in MATLAB one would write:

```
A = [ %... your matrix here ... % ]
B = [ %... your matrix here ... % ]
f = [ %... your matrix here ... % ]
system1 = Aff_Dyn(A,B,f,zeros(n))
```
where n is the dimension of the system.

We also consider systems with output feedback: $x_{t+1} = Ax_t + Bu_t + f,$ $y_{t} = C x_t$ To create this system, one would write:

```
A = [ %... your code here ... % ]
B = [ %... your code here ... % ]
f = [ %... your code here ... % ]
C = [ %... your code here ... % ]
system2 = Aff_Dyn(A,B,f,C)
```

And in the most general case, we also consider systems where there are also disturbances that impact how the state evolves and how the measurements are created. That is there is a disturbance which impacts the next state $x_{t+1}$ and measurements $y_t$. Such a system will look like this: $x_{t+1} = Ax_t + Bu_t + B_w w_t + f,$ $y_{t} = C x_t + C_v v_t$ where the process disturbance at time t $w_t$ and the measurment disturbance at time t $v_t$. These disturbances are assumed to come from a type of set known as a polytope (i.e. $w_t \in \mathcal{W}$ and similarly $v_t \in \mathcal{V}$). We use the toolbox MPT3 to easily create these sets. To see how to create such a discrete-time affine system consider the following example:

```
g = 9.8;
dt = 0.01;
n_x = 2; %Dimension of x

A1 = [ 1 , dt ; 0 , 1 ];
B1 = [ 0 ; dt/(m1) ];
f1 = [ 0 ; -dt * g ];
C1 = eye(n_x)

eta_w = 0.1;
W1 = Polyhedron('lb',-eta_w,'ub',eta_w);
V1 = Polyhedron('lb',-0.05*ones(1,n_x),'ub',0.05*ones(1,n_x));

ad1 = Aff_Dyn(	A1 , B1 , f1 , C1, ...
				W1 , V1 , ...
				B1 , C1 );
```

# POB_Feedback
The result of the paper Belief-prefix Control for Autonomously Dodging Switching Disturbances is a special class of controller that is based on the idea of a BeliefGraph. In order to generate this controller to solve a reachability problem you can call the `solve_reachability_problem()` member function:

```
your_lcsas = LCSAS( %... Your code here ... % )
[fb_law,opt_out] = lcsas.solve_reachability_problem(P_target)
```

Note that normally at least a target region is needed (in the form of a `Polyhedron()` object from MPT3.0).