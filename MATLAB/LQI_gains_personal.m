clear;

mass_buggy = 1.2;
mass_trailer = 3;
M = mass_trailer + mass_buggy;
b = 84; %calculated back emf damping using data sheet stall torque and no load speed
Ku = 7.36; %calculated value for Ku using data sheet and stall torque for 80mm wheel diameter
tau_m = 0.02; 
Ts = 0.02; %sampling period

A = [0 , 1; -(b/(M*tau_m)) , -((1/tau_m)+(b/M)) ];
B = [0 ; (Ku/(M*tau_m))];
C = [1,0]; %only 1,0 as velocity is the tracked output
D = 0;

buggy_plant = ss(A, B, C, D); %identifying the defined matrices as a single continous-time physical system
buggy_plant_d = c2d(buggy_plant, Ts, 'zoh');% zero-order hold simulates when the motor driver holds thr PWM voltage flat

q_v = 1; 
q_a = 3;
q_z = 7000;
Q = diag([q_v, q_a, q_z]);
R = 1;

%Continuous values
[K,~,poles_cl] = lqi(buggy_plant, Q, R);
kv = K(1);
ka = K(2);
ki = -K(3);

%Discrete values
[K_d, ~, poles_d] = lqi(buggy_plant_d, Q, R);



kv_d = K_d(1);
ka_d = K_d(2);
ki_d = -K_d(3);

abs(poles_d)
abs(poles_cl)






