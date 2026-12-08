clear;

mass_buggy = 1.2;
%mass_trailer = 3;

m_min = 0.5;
m_max = 6.3;
m_sweep = linspace(m_min, m_max, 20);
kv_vec = zeros(size(m_sweep));
ka_vec = zeros(size(m_sweep));
ki_vec = zeros(size(m_sweep));
max_eig = zeros(size(m_sweep));
zeta_min = zeros(size(m_sweep));


b = 84; %calculated back emf damping using data sheet stall torque and no load speed
Ku = 7.36; %calculated value for Ku using data sheet and stall torque for 80mm wheel diameter
tau_m = 0.02; 
Ts = 0.02; %sampling period

% Q values
q_v = 1; 
q_a = 3;
q_z = 7000;
Q = diag([q_v, q_a, q_z]);
R = 1;

for i = 1:length(m_sweep)
    M = mass_buggy + m_sweep(i);
    A = [0 , 1; -(b/(M*tau_m)) , -((1/tau_m)+(b/M)) ];
    B = [0 ; (Ku/(M*tau_m))];
    C = [1,0]; %only 1,0 as velocity is the tracked output
    D = 0;

    buggy_plant = ss(A, B, C, D); %identifying the defined matrices as a single continous-time physical system
    buggy_plant_d = c2d(buggy_plant, Ts, 'zoh');% zero-order hold simulates when the motor driver holds thr PWM voltage flat

    [K_d, ~, poles_d] = lqi(buggy_plant_d, Q, R);
    kv_vec(i) = K_d(1);
    ka_vec(i) = K_d(2);
    ki_vec(i) = -K_d(3);
    max_eig(i) = max(abs(poles_d));
    s_cl = log(poles_d) / Ts;% maps discrete poles to continous s plane poles
    zeta_min(i) = min(-real(s_cl) ./ abs(s_cl));    %calculates damping ratio for each pole and saves the worst one(smallest)

end

p_kv = polyfit(m_sweep, kv_vec, 2); %finds best fit 2nd order polynomial that goes through all data points
p_ka = polyfit(m_sweep, ka_vec, 2);
p_ki = polyfit(m_sweep, ki_vec, 2);




















