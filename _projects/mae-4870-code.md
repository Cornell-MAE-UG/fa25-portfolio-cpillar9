---
layout: project
title: MAE 4870 Final Project Code
description: Electric Vehicle Final Report
technologies: [MATLAB]
image: /assets/images/electric_vehicle.png
---

%MAE 4871 Claire Pillar
%Electric powertrain design project

clear
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%2. Motor characterization%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%General Variables
f = 200; %Hz
V_nl = 460; %V
poles = 4;

%%%%%%%%%%%%%%%%%MOTOR A CALCULATIONS%%%%%%%%%%%%%
%physical
mass_a = 105; %kg

%DC winding resistance test
R1_a = 0.035; %ohms

%no-load test
I_nl_a = 36.2; %A rms
P_nl_a = 3.63 *10^3; %W
P_nl_loss_a = 1.5*10^3; %W

%locked rotor test
V_lr_a = 95; %V rms
I_lr_a = 80; %A RMS
P_lr_a = 1.13*10^3; %W


%locked rotor calculations
V_ph_lr = V_lr_a / sqrt(3);
Z_lr = V_ph_lr / I_lr_a;

R_eq = P_lr_a / (3 * I_lr_a^2);
X_l_tot = sqrt (Z_lr^2 - R_eq^2);
R_2_prime = R_eq - R1_a;

L_ls = 0.5 * X_l_tot / (2*pi*f); %assume L_ls = L_lr_prime
L_lr_prime = L_ls;
X_2_prime = 2*pi*f*L_lr_prime;

X_1 = 2*pi*f*L_ls;

%no-load test calculations
V_ph_nl = V_nl / sqrt(3);
pf = P_nl_a / (3 * V_ph_nl * I_nl_a);
theta = acos(pf);
I_0 = I_nl_a * (cos(theta) - 1i*sin(theta));

Z_s = R1_a + 1i*2*pi*f*L_ls;
E_1 = V_ph_nl - I_0*Z_s;
Y_0 = I_0 / E_1;

R_c = 1/real(Y_0);

omega_0 = 2*pi*f;
L_m = 1 / (omega_0 * -imag(Y_0));
Z_m = 1 / Y_0;

%thevenin equivalent circuit
X_m = omega_0*L_m;

V_th = V_ph_nl * (1i * X_m) / (R1_a + 1i*X_1 + 1i*X_m);

Z_th = 1i * X_m * (R1_a + 1i*X_1) / (R1_a + 1i*(X_1 + X_m));

R_th = real(Z_th);
X_th = imag(Z_th);

n_sync = 120*f/poles;
omega_sync = 2*pi*n_sync / 60;

n_rotor = 5:5:8995;

s = 1 - n_rotor/n_sync;
T_denominator = (R_th + R_2_prime ./s).^2 + (X_th + X_2_prime)^2;
T_ag_a = 3*abs(V_th)^2 * (R_2_prime ./s) ./ (omega_sync * T_denominator); %air gap torque
P_ag_a = omega_sync * T_ag_a;

P_conv = P_ag_a .* (1-s);
P_rot = P_nl_loss_a * n_rotor / 6000;
P_shaft_a = P_conv - P_rot;
T_shaft_a = P_shaft_a ./ (2*pi*n_rotor/60);


%equivalent circuit calcs for current
Z_r = R_2_prime ./ s + 1i*X_2_prime;
Z_p = (Z_m .* Z_r) ./ (Z_m + Z_r);

Z_1 = R1_a + 1i*X_1;
Z_2_prime = R_2_prime/2 + 1i*X_2_prime;

Z_in = Z_1 + Z_p;
I_1 = V_ph_nl ./ Z_in;



R2_a = R_2_prime;
L1_a = L_ls;
L2_a = L_lr_prime;
Lm_a = L_m;
Rc_a = R_c;



%%%%%%%%%%%%%%%%%%%%MOTOR B CALCULATIONS%%%%%%%%%%%%%%%%%%%%%%
%physical
mass_b = 135; %kg

%DC winding resistance test
R1_b = 0.028; %ohms

%no-load test
I_nl_b = 30.3; %A rms
P_nl_b = 3.83 *10^3; %W
P_nl_loss_b = 2*10^3; %W

%locked rotor test
V_lr_b = 95.8; %V rms
I_lr_b = 100; %A RMS
P_lr_b = 1.42*10^3; %W


%locked rotor calculations
V_ph = V_lr_b / sqrt(3);
Z_lr = V_ph / I_lr_b;

R_eq = P_lr_b / (3 * I_lr_b^2);
X_l_tot = sqrt (Z_lr^2 - R_eq^2);
R_2_prime = R_eq - R1_b;

L_ls = 0.5 * X_l_tot / (2*pi*f); %assume L_ls = L_lr_prime
L_lr_prime = L_ls;
X_2_prime = 2*pi*f*L_lr_prime;

X_1 = 2*pi*f*L_ls;

%no-load test calculations
V_ph_nl = V_nl / sqrt(3);
pf = P_nl_b / (3 * V_ph_nl * I_nl_b);
theta = acos(pf);
I_0 = I_nl_b * (cos(theta) - 1i*sin(theta));

Z_s = R1_b + 1i*2*pi*f*L_ls;
E_1 = V_ph_nl - I_0*Z_s;
Y_0 = I_0 / E_1;

R_c = 1/real(Y_0);

omega_0 = 2*pi*f;
L_m = 1 / (omega_0 * -imag(Y_0));
Z_m = 1 / Y_0;

%thevenin equivalent circuit
X_m = omega_0*L_m;

V_th = V_ph_nl * (1i * X_m) / (R1_b + 1i*X_1 + 1i*X_m);

Z_th = 1i * X_m * (R1_b + 1i*X_1) / (R1_b + 1i*(X_1 + X_m));

R_th = real(Z_th);
X_th = imag(Z_th);

n_sync = 120*f/poles;
omega_sync = 2*pi*n_sync / 60;


s = 1 - n_rotor/n_sync;
T_denominator = (R_th + R_2_prime ./s).^2 + (X_th + X_2_prime)^2;
T_ag_b = 3*abs(V_th)^2 * (R_2_prime ./s) ./ (omega_sync * T_denominator);
P_ag_b = omega_sync * T_ag_b;

P_conv = P_ag_b .* (1-s);
P_shaft_b = P_conv;
T_shaft_b = P_shaft_b ./ (2*pi*n_rotor/60);


%equivalent circuit calcs for current
Z_r = R_2_prime ./ s + 1i*X_2_prime;
Z_p = (Z_m .* Z_r) ./ (Z_m + Z_r);

Z_1 = R1_b + 1i*X_1;
Z_2_prime = R_2_prime/2 + 1i*X_2_prime;

Z_in = Z_1 + Z_p;
I_1 = V_ph ./ Z_in;
I_r_prime = E_1 ./ Z_r;

I_2_prime_b = (V_ph - I_1 .* Z_1)./(Z_2_prime);




R2_b = R_2_prime;
L1_b = L_ls;
L2_b = L_lr_prime;
Lm_b = L_m;
Rc_b = R_c;







%%%%%%%%%%%%%%%%%%%%MOTOR C CALCULATIONS%%%%%%%%%%%%%%%%%%%%%%
%physical
mass_c = 165; %kg

%DC winding resistance test
R1_c = 0.023; %ohms

%no-load test
I_nl_c = 26.0; %A rms
P_nl_c = 4.12 *10^3; %W
P_nl_loss_c = 2.5*10^3; %W

%locked rotor test
V_lr_c = 94.9; %V rms
I_lr_c = 120; %A RMS
P_lr_c = 1.67*10^3; %W

%Motor C calculations

%locked rotor calculations
V_ph = V_lr_c / sqrt(3);
Z_lr = V_ph / I_lr_c;

R_eq = P_lr_c / (3 * I_lr_c^2);
X_l_tot = sqrt (Z_lr^2 - R_eq^2);
R_2_prime = R_eq - R1_c;

L_ls = 0.5 * X_l_tot / (2*pi*f); %assume L_ls = L_lr_prime
L_lr_prime = L_ls;
X_2_prime = 2*pi*f*L_lr_prime;

X_1 = 2*pi*f*L_ls;

%no-load test calculations
V_ph_nl = V_nl / sqrt(3);
pf = P_nl_c / (3 * V_ph_nl * I_nl_c);
theta = acos(pf);
I_0 = I_nl_c * (cos(theta) - 1i*sin(theta));

Z_s = R1_c + 1i*2*pi*f*L_ls;
E_1 = V_ph_nl - I_0*Z_s;
Y_0 = I_0 / E_1;

R_c = 1/real(Y_0);

omega_0 = 2*pi*f;
L_m = 1 / (omega_0 * -imag(Y_0));
Z_m = 1 / Y_0;

%thevenin equivalent circuit
X_m = omega_0*L_m;

V_th = V_ph_nl * (1i * X_m) / (R1_c + 1i*X_1 + 1i*X_m);

Z_th = 1i * X_m * (R1_c + 1i*X_1) / (R1_c + 1i*(X_1 + X_m));

R_th = real(Z_th);
X_th = imag(Z_th);

n_sync = 120*f/poles;
omega_sync = 2*pi*n_sync / 60;


s = 1 - n_rotor/n_sync;
T_denominator = (R_th + R_2_prime ./s).^2 + (X_th + X_2_prime)^2;
T_ag_c = 3*abs(V_th)^2 * (R_2_prime ./s) ./ (omega_sync * T_denominator);

P_ag_c = omega_sync * T_ag_c;

P_conv = P_ag_c .* (1-s);
P_rot = P_nl_loss_c * n_rotor / 6000;
P_shaft_c = P_conv - P_rot;
T_shaft_c = P_shaft_c ./ (2*pi*n_rotor/60);

%equivalent circuit calcs for current
Z_r = R_2_prime ./ s + 1i*X_2_prime;
Z_p = (Z_m .* Z_r) ./ (Z_m + Z_r);

Z_1 = R1_c + 1i*X_1;
Z_2_prime = R_2_prime/2 + 1i*X_2_prime;

Z_in = Z_1 + Z_p;
I_1 = V_ph ./ Z_in;
I_r_prime = E_1 ./ Z_r;

I_2_prime_c = (V_ph - I_1 .* Z_1)./(Z_2_prime);



R2_c = R_2_prime;
L1_c = L_ls;
L2_c = L_lr_prime;
Lm_c = L_m;
Rc_c = R_c;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%3. Inverter and Electrical-System Constraints%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
f_input = 0:1:300;
V_max = 460; %V
f_test = 200; %Hz
V_input = V_max * f_input / f_test;

V_line_motor = min(V_max, V_input);
V_motor = V_line_motor / sqrt(3);

figure(4)
plot (f_input, V_motor)
xlabel ('Motor frequency')
ylabel ('Available motor voltage')
title('Available motor voltage vs frequency ')
grid on


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%4. Motor Comparison and Selection%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%torque-speed curve
figure(5)
plot (n_rotor, T_shaft_a) %motor a
hold on
plot (n_rotor, T_shaft_b) %motor b
plot (n_rotor, T_shaft_c) %motor c
hold off
xlabel ('Motor speed (rpm)')
ylabel ('Torque (Nm)')
title('Torque vs motor speed')
legend ('Motor A', 'Motor B', 'Motor C')


%power-speed curve
figure(6)
plot (n_rotor, P_shaft_a/1000) %motor a
hold on
plot (n_rotor, P_shaft_b/1000) %motor b
plot (n_rotor, P_shaft_c/1000) %motor c
hold off
xlabel ('Motor speed (rpm)')
ylabel ('Power (kW)')
title('Power vs motor speed')
legend ('Motor A', 'Motor B', 'Motor C')
grid on



%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%% 4.5. CURRENT-LIMITED TORQUE CURVES %%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% ---- Inverter constraints ----
I_limit_cont = 450;      % A RMS, continuous
I_limit_peak = 600;      % A RMS, allowed for t_peak seconds
t_peak       = 30;       % s
I_lims       = [I_limit_cont I_limit_peak];
nL           = numel(I_lims);

V_max = 460; f_base = 200; f_max = 300;
f_slip_sweep = 0.01:0.01:30;          % Hz, widen if the optimum sits at the edge

% Loss model switch
%  'given': use the given Rc, no separate rotational loss (self-consistent with the test data)
%  'core' : use core-only Rc (Rc_core_*) and subtract rotational loss P_rot = P_nl_loss*n/6000
loss_model = 'given';

% ---- Motor parameters ----
R1_all = [R1_a R1_b R1_c];  R2_all = [R2_a R2_b R2_c];
L1_all = [L1_a L1_b L1_c];  L2_all = [L2_a L2_b L2_c];
Lm_all = [Lm_a Lm_b Lm_c];
if strcmp(loss_model,'core')
    Rc_all = [Rc_core_a Rc_core_b Rc_core_c];
else
    Rc_all = [Rc_a Rc_b Rc_c];
end
P_loss_all = [P_nl_loss_a P_nl_loss_b P_nl_loss_c];

nM = 3; nN = numel(n_rotor);

% results: (motor, speed, limit)  limit 1 = continuous, 2 = peak
T_all   = NaN(nM,nN,nL);  I_op   = NaN(nM,nN,nL);
f_op    = NaN(nM,nN,nL);  slip_op = NaN(nM,nN,nL);
Pag_op  = NaN(nM,nN,nL);  Pin_op = NaN(nM,nN,nL);
Psh_op  = NaN(nM,nN,nL);  eta_all = NaN(nM,nN,nL);
resid   = 0;                                   % worst loss-balance error, W

for m = 1:nM
    R1 = R1_all(m); R2 = R2_all(m);
    L1 = L1_all(m); L2 = L2_all(m); Lm = Lm_all(m); Rc = Rc_all(m);
    if strcmp(loss_model,'core')
        T_rot = P_loss_all(m) / (2*pi*6000/60);    % Nm, constant (P_rot = T_rot*w)
    else
        T_rot = 0;
    end

    for k = 1:nN
        n    = n_rotor(k);
        f_sl = f_slip_sweep;
        f    = poles*n/120 + f_sl;                 % supply frequency, Hz
        keep = f <= f_max;
        f = f(keep);  f_sl = f_sl(keep);
        if isempty(f), continue, end

        sl     = f_sl ./ f;                        % slip
        w_sync = 4*pi*f/poles;                     % rad/s
        w_rot  = 2*pi*n/60;                        % rad/s
        V_ph   = min(V_max, V_max*f/f_base)/sqrt(3);

        w_e = 2*pi*f;
        X1 = w_e*L1;  X2 = w_e*L2;  Xm = w_e*Lm;

        Zm   = 1 ./ (1/Rc + 1./(1i*Xm));
        Zr   = R2./sl + 1i*X2;
        Z_in = R1 + 1i*X1 + (Zm.*Zr)./(Zm+Zr);

        I1   = V_ph ./ Z_in;
        I2   = I1 .* Zm ./ (Zm + Zr);
        P_ag = 3*abs(I2).^2 .* R2 ./ sl;
        T_sh = P_ag./w_sync - T_rot;               % shaft torque, Nm
        P_sh = T_sh .* w_rot;                      % shaft power, W
        P_in = 3*real(V_ph .* conj(I1));           % electrical input, W

        % loss-balance check (P_in = Pcu1 + Pcore + Pcu2 + Prot + Psh)
        E1     = V_ph - I1.*(R1 + 1i*X1);
        P_cu1  = 3*abs(I1).^2 * R1;
        P_core = 3*abs(E1).^2 / Rc;
        P_cu2  = sl .* P_ag;
        P_rotl = T_rot * w_rot;
        resid  = max(resid, max(abs(P_in - (P_cu1 + P_core + P_cu2 + P_rotl + P_sh))));

        % best point under each current limit
        for lv = 1:nL
            ok = abs(I1) <= I_lims(lv) & T_sh > 0;
            if any(ok)
                Tm = T_sh;  Tm(~ok) = -Inf;
                [T_all(m,k,lv), idx] = max(Tm);
                I_op(m,k,lv)    = abs(I1(idx));
                f_op(m,k,lv)    = f(idx);
                slip_op(m,k,lv) = sl(idx);
                Pag_op(m,k,lv)  = P_ag(idx);
                Pin_op(m,k,lv)  = P_in(idx);
                Psh_op(m,k,lv)  = P_sh(idx);
                eta_all(m,k,lv) = P_sh(idx) / P_in(idx);
            end
        end
    end
end
fprintf('Worst loss-balance residual: %.3g W (should be ~0)\n', resid);

% ---- Names used by the rest of the script ----
T_limited      = T_all(:,:,1);        % 450 A continuous
T_limited_peak = T_all(:,:,2);        % 600 A, 30 s
I_operating    = I_op(:,:,1);
slip_operating = slip_op(:,:,1);
f_operating    = f_op(:,:,1);
Pag_operating  = Pag_op(:,:,1);
Pin_operating  = Pin_op(:,:,1);
eta_motor      = eta_all(:,:,1);
eta_motor_peak = eta_all(:,:,2);
P_limited      = T_limited      .* (2*pi*n_rotor/60);
P_limited_peak = T_limited_peak .* (2*pi*n_rotor/60);

% ---- Plots ----
col = lines(3);  names = {'Motor A','Motor B','Motor C'};

figure(17); hold on
for m = 1:nM
    plot(n_rotor, T_limited(m,:),      '-',  'Color',col(m,:), 'LineWidth',1.5)
    plot(n_rotor, T_limited_peak(m,:), '--', 'Color',col(m,:), 'LineWidth',1.5)
end
hold off; grid on; xlim([0 max(n_rotor)]); ylim([0 inf])
xlabel('Motor speed (rpm)'); ylabel('Maximum shaft torque (Nm)')
title('Current-Limited Torque: 450 A continuous (solid), 600 A for 30 s (dashed)')
legend(reshape([strcat(names,' 450 A'); strcat(names,' 600 A')],1,[]), 'Location','southwest')

figure(18); hold on
for m = 1:nM
    plot(n_rotor, I_op(m,:,1), '-',  'Color',col(m,:), 'LineWidth',1.5)
    plot(n_rotor, I_op(m,:,2), '--', 'Color',col(m,:), 'LineWidth',1.5)
end
yline(I_limit_cont,'r:','450 A'); yline(I_limit_peak,'r:','600 A')
hold off; grid on
xlabel('Motor speed (rpm)'); ylabel('Stator current (A RMS)')
title('Stator Current at Maximum Torque')

figure(19); hold on
for m = 1:nM
    plot(n_rotor, P_limited(m,:)/1e3,      '-',  'Color',col(m,:), 'LineWidth',1.5)
    plot(n_rotor, P_limited_peak(m,:)/1e3, '--', 'Color',col(m,:), 'LineWidth',1.5)
end
hold off; grid on
xlabel('Motor speed (rpm)'); ylabel('Maximum shaft power (kW)')
title('Current-Limited Power: 450 A (solid), 600 A (dashed)')

figure(110); hold on
for m = 1:nM
    plot(n_rotor, 100*eta_motor(m,:),      '-',  'Color',col(m,:), 'LineWidth',1.5)
    plot(n_rotor, 100*eta_motor_peak(m,:), '--', 'Color',col(m,:), 'LineWidth',1.5)
end
hold off; grid on; ylim([0 100]); xlim([0 max(n_rotor)])
xlabel('Motor speed (rpm)'); ylabel('Motor efficiency (%)')
title('Motor Efficiency at Maximum Torque')




%Plots

figure(7)

plot(n_rotor,T_limited(1,:),'LineWidth',1.5)
hold on
plot(n_rotor,T_limited(2,:),'LineWidth',1.5)
plot(n_rotor,T_limited(3,:),'LineWidth',1.5)
hold off
xlim([0 9000])
ylim([0 inf])
xlabel('Motor speed (rpm)')
ylabel('Max Torque (Nm)')
title('Current Limited Torque vs Motor Speed')
legend('Motor A','Motor B','Motor C')
grid on



figure(8)

plot(n_rotor,I_operating(1,:),'LineWidth',1.5)
hold on
plot(n_rotor,I_operating(2,:),'LineWidth',1.5)
plot(n_rotor,I_operating(3,:),'LineWidth',1.5)
yline(450,'r--','450 A Limit')
hold off
xlabel('Motor speed (rpm)')
ylabel('Stator current (A RMS)')
title('Current at Maximum Allowable Torque')
legend('Motor A','Motor B','Motor C','Current Limit')
grid on


figure(9)

plot(n_rotor,T_limited(1,:).*2*pi.*n_rotor/60/1000,'LineWidth',1.5)
hold on
plot(n_rotor,T_limited(2,:).*2*pi.*n_rotor/60/1000,'LineWidth',1.5)
plot(n_rotor,T_limited(3,:).*2*pi.*n_rotor/60/1000,'LineWidth',1.5)
hold off
xlabel('Motor speed (rpm)')
ylabel('Maximum Power (kW)')
title('Current Limited Power vs Motor Speed')
legend('Motor A','Motor B','Motor C')
grid on



%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%5. Battery Pack Design%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%variables
V_L_L = 460; %V
v_nominal_cell = 3.6; %V
v_max_cell = 4.2; %V
v_min_cell = 2.9; %V
q_cell = 2.9; %Ah
I_cell_max = 10; %A
V_max = 800; % V
V_min = 400; %V
I_max_motor_B = 343; %A

m_cell = 0.048; %kg

%1. Number in series and parallel range
n_s_max = V_max / v_max_cell;
n_s_min = V_min / v_min_cell;

V_DC = V_L_L * sqrt(2);

n_p_approx = I_max_motor_B / I_cell_max;

%chosen values
n_p = 35;
n_s = 185;

%2. Pack voltage and capacity values
V_nominal_pack = n_s * v_nominal_cell;
V_max_pack = n_s * v_max_cell;
V_min_pack = n_s * v_min_cell;

Q_pack = q_cell * n_p;
E_pack = V_nominal_pack * Q_pack;

%3. Pack discharge and power
I_pack = n_p * I_cell_max;
P_pack = V_nominal_pack * I_pack;

%4. Estimate battery mass
m_pack = n_p * n_s * m_cell * 1.3;

%5. Estimate usable energy
SOC_max = 0.9;
SOC_min = 0.2;

SOC = SOC_max - SOC_min;

E_usable = SOC * E_pack;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%6. Boost Converter and Power Electronics%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%show why boost converter is needed
N_series = 185;                  
V_cells  = [4.2 3.6 3.0 2.5]; %V      
V_dc_all = N_series * V_cells; %V       
mod_k    = 1/sqrt(2); %V               

G_ratio = 7; 
r_dyn = 0.381;%m
I_lim = 450; %A
v_target_mph = 70; 
V_max = 460; f_base = 200; f_max = 300; poles = 4;
f_slip_sweep = 0.01:0.01:30;   
n_sw = 5:20:8000;             

R1 = R1_b;  R2 = R2_b;  L1 = L1_b;  L2 = L2_b;  Lm = Lm_b;  Rc = Rc_b;

nN = numel(n_sw);  nC = numel(V_cells);
v_sw_mph = n_sw*2*pi/60/G_ratio*r_dyn/0.44704; %vehicle speed mph
T_v = NaN(nN,nC);   


for c = 1:nC
    for k = 1:nN
        n = n_sw(k);
        f = poles*n/120 + f_slip_sweep;
        keep = f <= f_max;  f = f(keep);  f_sl = f_slip_sweep(keep);
        if isempty(f), continue, end
        sl = f_sl./f;  w_sync = 4*pi*f/poles;

        V_LL = min(min(V_max, V_max*f/f_base), mod_k*V_dc_all(c));   % V/f rule and DC-bus limit
        V_ph = V_LL/sqrt(3);

        w_e = 2*pi*f;  X1 = w_e*L1;  X2 = w_e*L2;  Xm = w_e*Lm;
        Zm = 1./(1/Rc + 1./(1i*Xm));  Zr = R2./sl + 1i*X2;
        I1 = V_ph ./ (R1 + 1i*X1 + (Zm.*Zr)./(Zm+Zr));
        I2 = I1 .* Zm ./ (Zm + Zr);
        T_sh = 3*abs(I2).^2 .* R2 ./ sl ./ w_sync;

        ok = abs(I1) <= I_lim & T_sh > 0;
        if any(ok), T_v(k,c) = max(T_sh(ok)); end
    end
end

cols = lines(nC);
leg  = arrayfun(@(c) sprintf('%.1f V',V_cells(c),V_dc_all(c)), 1:nC, 'UniformOutput',false);


f_axis = 0:1:300;
v_mph_axis = (f_axis*120/poles)*2*pi/60/G_ratio*r_dyn/0.44704;   % speed, ignoring slip
V_req = min(V_max, V_max*f_axis/f_base);
figure(20); hold on
plot(v_mph_axis, V_req, 'k-', 'LineWidth', 2.5)
for c = 1:nC
    plot(v_mph_axis, min(V_req, mod_k*V_dc_all(c)), '--', 'Color', cols(c,:), 'LineWidth', 1.5)
end
hold off; grid on; xlim([0 110]); ylim([0 500])
xlabel('Vehicle speed (mph)'); ylabel('RMS voltage (V)')
title('Voltage Required vs Voltage the Pack Can Support')
legend(['Required (V/f)', leg], 'Location','southeast')


figure(21); hold on
for c = 1:nC
    plot(v_sw_mph, T_v(:,c), 'Color', cols(c,:), 'LineWidth', 1.5)
end
hold off; grid on; xlim([0 110]); ylim([0 inf])
xlabel('Vehicle speed (mph)'); ylabel('Max shaft torque (Nm)')
title('Motor B: Current-Limited Torque at Each Pack Voltage')
legend(leg, 'Location','southwest')


v_full = NaN(1,nC);
for c = 1:nC
    lost = find(T_v(:,c) < 0.99*T_v(:,1), 1, 'first');   % first >1% torque loss vs the full pack
    if isempty(lost), v_full(c) = v_sw_mph(end); else, v_full(c) = v_sw_mph(max(lost-1,1)); end
end
figure(22); bar(V_cells, v_full); hold on
grid on; xlabel('Cell voltage (V)'); ylabel('Speed at full torque (mph)')
title('Speed Range at Full Torque for Different Voltages')

%characterize boost converter

N_series   = 185;
V_cell_min = 3.0;                 % V, chosen cutoff (use 2.5 for the absolute minimum)
V_cell_nom = 3.6;
V_cell_max = 4.2;
V_pack_min = N_series*V_cell_min;     % 555 V
V_pack_nom = N_series*V_cell_nom;     % 666 V
V_pack_max = N_series*V_cell_max;     % 777 V

V_LL_req   = 460;                 % V RMS line-to-line (inverter spec)
mod_k      = 1/sqrt(2);           % space-vector PWM (use 0.612 for sine PWM)
bus_margin = 1.05;                % headroom for regulation, sag and dead time
V_bus_req  = V_LL_req/mod_k;      % about 650 V
V_out      = bus_margin*V_bus_req;% regulated output, about 683 V
V_cell_bypass = V_out/N_series;   % cell voltage above which the converter is bypassed

eta_inv = 0.97;
if exist('Pin_op','var') && exist('Pin_operating','var')
    m_sel  = 2;                                        % 1=A, 2=B, 3=C
    P_peak = max(Pin_op(m_sel,:,2)) / eta_inv;         % W at 600 A (30 s)
    P_cont = max(Pin_operating(m_sel,:)) / eta_inv;    % W at 450 A
else
    P_peak = 200e3;  P_cont = 150e3;                   % placeholders if the sweep is not in the workspace
end
P_rated = P_peak;                 % size for the peak; use P_cont for a continuous rating

n_phase     = 4;                  % interleaved phases
f_sw        = 20e3;               % Hz
ripple_frac = 0.30;               % inductor current ripple as a fraction of the per-phase current
R_tot       = 4e-3;               % ohm, total conduction resistance
t_sw        = 80e-9;              % s, rise+fall time (SiC MOSFETs)
P_fix       = 150;                % W, gate drive, control, fans
P_core      = 0.003*P_rated;      % W, core loss
eta_bypass  = 0.998;              % efficiency in bypass
spec_power  = [2 3 5];            % kW/kg, low / typical / high -> mass
cost_per_kW = [40 25 15];         % $/kW, low-volume / typical / high-volume


boost_ratio_max = V_out/V_pack_min;                   % at the lowest pack voltage
duty_max        = 1 - V_pack_min/V_out;               % D = 1 - Vin/Vout
I_in_max        = P_rated/V_pack_min;                 % A, worst case
I_out           = P_rated/V_out;                      % A
dI              = ripple_frac*I_in_max/n_phase;       % A, ripple per phase
Vg              = linspace(V_pack_min, V_out, 200);   % input range where boosting occurs
L_ph            = max(Vg.*(1 - Vg/V_out))/(f_sw*dI);  % H, per phase (worst case)
partial_frac    = 1 - V_pack_min/V_out;               % fraction of power a series (partial-power) converter would process

fprintf('Pack voltage range:   %.0f V (%.1f V/cell) to %.0f V (%.1f V/cell)\n', V_pack_min, V_cell_min, V_pack_max, V_cell_max);
fprintf('Converter output:     %.0f V (inverter needs %.0f V DC for %d V line-to-line)\n', V_out, V_bus_req, V_LL_req);
fprintf('Boosting needed below %.2f V/cell (%.0f V); bypassed above\n', V_cell_bypass, V_out);
fprintf('Max boost ratio:      %.2f (duty %.2f)\n', boost_ratio_max, duty_max);
fprintf('Rated power:          %.0f kW peak (%.0f kW continuous)\n', P_rated/1e3, P_cont/1e3);
fprintf('Max input current:    %.0f A (%.0f A per phase); output current %.0f A\n', I_in_max, I_in_max/n_phase, I_out);
fprintf('Inductance per phase: %.0f uH at %.0f kHz, %d phases\n', L_ph*1e6, f_sw/1e3, n_phase);
fprintf('Partial-power option: converter would process only %.0f%% of the power\n', 100*partial_frac);

        % W
figure(30); hold on
for Vin = N_series*[3.0 3.3 3.6 4.2]
    Iin  = P_axis/Vin;
    loss = P_fix + Iin.^2*R_tot + 0.5*V_out*Iin*t_sw*f_sw + P_core;
    eta  = P_axis./(P_axis + loss);
    if Vin >= V_out, eta(:) = eta_bypass; end
    plot(P_axis/1e3, 100*eta, 'LineWidth', 1.5, 'DisplayName', sprintf('%.1f V/cell (%.0f V)', Vin/N_series, Vin))
end
hold off; grid on; ylim([90 100]); legend('Location','southeast')
xlabel('Power (kW)'); ylabel('Converter efficiency (%)')
title('185s Pack: Boost Converter Efficiency vs Power')

Vc  = linspace(V_cell_min, V_cell_max, 200);          % V/cell
Vp  = N_series*Vc;
Ifull = P_rated./Vp;
loss_f = P_fix + Ifull.^2*R_tot + 0.5*V_out*Ifull*t_sw*f_sw + P_core;
eta_f  = P_rated./(P_rated + loss_f);
eta_f(Vp >= V_out) = eta_bypass;
figure(31)
yyaxis left;  plot(Vc, 100*eta_f, 'LineWidth', 1.5); ylabel('Efficiency at full power (%)'); ylim([97 100])
yyaxis right; plot(Vc, Ifull, 'LineWidth', 1.5);     ylabel('Input current at full power (A)')
xline(V_cell_bypass, 'k--', sprintf('Bypass above %.2f V/cell', V_cell_bypass));
grid on; xlabel('Cell voltage (V)'); title('Efficiency and Input Current vs Cell Voltage')

figure(32)
plot(Vc, min(V_out, max(V_out, Vp)), 'b--', 'LineWidth', 1.5); hold on
plot(Vc, Vp, 'k', 'LineWidth', 1.5)
yline(V_bus_req, 'r:', sprintf('%.0f V needed for %d V line-to-line', V_bus_req, V_LL_req));
hold off; grid on; xlabel('Cell voltage (V)'); ylabel('Voltage (V)')
title('Pack Voltage and Inverter DC Bus (with converter)')
legend('DC bus with converter','Pack voltage','Location','northwest')

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%7. Reduction Gear Ratio%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%1. Calculate motor speed and vehicle speed
G_ratio = 7; %gear ratio
r_dyn = 0.381; %m

omega_w = n_rotor * 2*pi/60 / G_ratio;
v_vehicle = omega_w * r_dyn; %m/s
v_vehicle_mph = v_vehicle * 2.237; %mph

figure(11)
grid on
plot(n_rotor,v_vehicle_mph)
xlabel('Motor speed (rpm)')
ylabel('Vehicle Speed (mph)')
title('Vehicle Speed vs Motor Speed for Gear Ratio = 7')

%2. Calculate wheel torque and tractive force

eta_dt = 0.95; %taken from common class value

tau_wheel = T_limited(1,:) * G_ratio * eta_dt;
F_tractive = tau_wheel .* omega_w ./ v_vehicle;

figure(12)
grid on
plot(n_rotor, tau_wheel)
hold on
plot(n_rotor, F_tractive)
xlabel('Motor speed (rpm)')
ylabel('Wheel Torque (Nm) and Tractive Force (N)')
title('Wheel Torque and Tractive Force vs Motor Speed for Gear Ratio = 7')
legend('Wheel Torque', 'Tractive Forcs')



%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%8. Vehicle Acceleration and Performance%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%0. Find total vehicle mass
m_pre_components = 1303; %kg
m_inverter = 6; %kg

mass_tot = m_pre_components + mass_a + m_pack + m_inverter;

%1. Calculate rear-tire adhesion limit
L = 2.54; %m
h = 0.5; %m
mu = 0.85;
g = 9.81; %m/s^2
weight = mass_tot * g; %N
f_r = 0.0130;
v_max = 49.1; %m/s 
P_motor = 134000; %kW 

C_d = 0.340;
A = 1.92; %m^2
rho = 1.2; %kg/m^3


%2. Plot tractive force and tire-adhesion limit as a function of speed
%tire adhesion limit
F_adhesion = mu * weight * (0.40 - f_r*h/L) / (1 - mu*h/L) * v_vehicle;

%available tractive force
F_avail = T_limited(1,:) * G_ratio * eta_dt / r_dyn; %N

figure (13)
plot(v_vehicle_mph, F_avail)
hold on
plot(v_vehicle_mph, F_adhesion)
hold off
xlabel('Vehicle speed (mph)')
ylabel('Force (N)')
title('Tractive Force and Tire Adhesion Limit vs Speed')
legend('Available tractive force', 'Tire adhesion limit')

%3. Estimate acceleration as a function of speed

F_r = f_r * mass_tot * g; %N
F_aero = 0.5*rho*C_d*A*v_vehicle.^2; %N

F_load = F_r + F_aero; %N
F_max_torque = T_limited(1,:) * G_ratio * eta_dt / r_dyn; % N
F_max_power = eta_dt * P_motor ./ v_vehicle; % N
F_wheel = min(F_max_torque, F_max_power);

F_net = F_wheel - F_load;

acceleration = F_net ./ mass_tot;

figure(14)
plot(v_vehicle_mph, acceleration)
axis([0 100 0 5])
xlabel('Vehicle speed (mph)')
ylabel('Acceleration (m/s^2)')
title('Acceleration vs Vehicle Speed')
grid on

%4. Calculate 0-60 mph time
mu     = 0.85;  L = 2.54;  h = 0.5;      % tire/road friction, wheelbase, CG height (RWD, 60/40 static split)
m_rot  = 1.05;                           % effective-mass factor for rotating inertia (1 to ignore)
t_peak = 30;                             % s, duration the 600 A rating is allowed
dt     = 0.01;                           % s, time step
t_max  = 120;                            % s, give up after this long
v60    = 60*0.44704;                     % m/s

mass_m = m_pre_components + mass_b + m_pack + m_inverter;    % kg
W      = mass_m*g;
F_adh  = mu*W*(0.40 - f_r*h/L)/(1 - mu*h/L);                 % N, rear adhesion limit

v_grid = (n_rotor*2*pi/60)/G_ratio*r_dyn;                    % m/s at each motor speed
Fc = T_limited(2,:)      *G_ratio*eta_dt/r_dyn;              % N, 450 A
Fp = T_limited_peak(2,:) *G_ratio*eta_dt/r_dyn;              % N, 600 A
ok = ~isnan(Fc) & ~isnan(Fp);
vg = [0, v_grid(ok)];
Fc_v = [Fc(find(ok,1)), Fc(ok)];                             % hold the first value down to v = 0
Fp_v = [Fp(find(ok,1)), Fp(ok)];
if max(vg) < v60
    error('n_rotor only reaches %.1f mph, extend it above 60 mph.', max(vg)/0.44704);
end

v = 0;  x = 0;  t = 0;  n_trac = 0;  n_step = 0;
nmax = ceil(t_max/dt);  tt = zeros(1,nmax);  vv = zeros(1,nmax);  aa = zeros(1,nmax);
while v < v60 && t < t_max
    if t < t_peak, F_m = interp1(vg, Fp_v, v);               % 600 A allowed
    else,          F_m = interp1(vg, Fc_v, v);               % back to 450 A
    end
    F_w    = min(F_m, F_adh);                                % usable force: motor or tires
    n_trac = n_trac + (F_m > F_adh);
    F_load = f_r*W + 0.5*rho*C_d*A*v^2;                      % flat road
    a      = (F_w - F_load)/(m_rot*mass_m);
    if a <= 0, error('Net force is not positive at %.1f mph, so 60 mph cannot be reached.', v/0.44704); end
    v_new = v + a*dt;
    if v_new >= v60                                          % interpolate the last step to exactly 60 mph
        dt_f = (v60 - v)/a;  t = t + dt_f;  x = x + v*dt_f + 0.5*a*dt_f^2;  v = v60;
        n_step = n_step + 1;  tt(n_step) = t;  vv(n_step) = v;  aa(n_step) = a;
        break
    end
    x = x + v*dt + 0.5*a*dt^2;  v = v_new;  t = t + dt;
    n_step = n_step + 1;  tt(n_step) = t;  vv(n_step) = v;  aa(n_step) = a;
end
tt = tt(1:n_step);  vv = vv(1:n_step);  aa = aa(1:n_step);

t_0_60 = t;  d_0_60 = x;


fprintf('Motor B (%.0f kg): 0-60 mph in %.2f s\n', mass_m, t_0_60);


%5. Maximum vehicle speed
n_max_usable = 8800;
v_gear_limit = (n_max_usable*2*pi/60) * r_dyn / G_ratio;   % m/s

v_tire_limit = 130 * 0.44704; %H rating means max tire speed is 130 mph

v = (n_rotor*2*pi/60)/G_ratio * r_dyn;

F_avail = T_limited(1,:) * G_ratio * eta_dt / r_dyn;

F_res   = f_r*mass_tot*g + 0.5*rho*C_d*A*v.^2;

v_top = min([v_gear_limit, v_tire_limit]);
fprintf('Top speed: %.1f mph\n', v_top/0.44704); %convert to mph


%More traction force
W     = mass_tot*g;
mu    = 0.85;  L = 2.54;  h = 0.5;
F_adh = mu*W*(0.40 - f_r*h/L)/(1 - mu*h/L); %N     
T_adh = F_adh*r_dyn/(G_ratio*eta_dt);       

v      = (n_rotor*2*pi/60)/G_ratio*r_dyn; %m/hs
F_mot  = T_limited(2,:)*G_ratio*eta_dt/r_dyn; %N      
trac_limited = F_mot > F_adh;                    

if any(trac_limited)
    v_cross = v(find(~trac_limited,1,'first'))/0.44704;  % mph where the motor takes over
    fprintf('Traction-limited below %.1f mph\n', v_cross);
else
    fprintf('Motor-limited everywhere (peak force %.0f N vs adhesion %.0f N)\n', max(F_mot), F_adh);
end

figure(29); plot(v/0.44704, F_mot, 'b', v/0.44704, F_adh*ones(size(v)), 'r--', 'LineWidth', 1.5)
grid on; xlabel('Vehicle speed (mph)'); ylabel('Force at the wheels (N)')
legend('Motor force','Rear adhesion limit')
title('Motor Limited and Adhesion Limited Regions')

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%9. Driving Energy Use and Range%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%1. and 2. Forces, motor speed, and torque for each driving condition
eta_inv = 0.97; %assumed

M = [363 8.5 0 972;
     437 26  0 3537;
     232 43  0.01 11394;
     170 60  0.02 24924];

for x=1:size(M,1)
    speed = M(x,2); %mph
    velocity = speed * 0.447; %m/s
    alpha = M(x,3);
    time = M(x,1); %s
   
    F_grade = mass_tot * g * sin(alpha); %N
    F_r = f_r * mass_tot * g * cos(alpha); %N
    F_aero = 0.5*rho*C_d*A*velocity^2; %N
    F_sum = F_grade + F_r + F_aero;
    P_wheel = F_sum * velocity;

    omega_wheel = velocity/r_dyn; %rad/s
    omega_motor = G_ratio * omega_wheel; %rad/s
    
    n_motor_rpm = omega_motor * 60/(2*pi);
    P_ag = M(x,4);   % scalar
    P_battery   = P_ag / eta_inv;
    energy_battery(x) = P_battery * time;
    distance(x) = velocity * time;


    torque_wheel = P_wheel/omega_wheel; %Nm
    torque_motor = torque_wheel / (G_ratio * eta_dt); %Nm


    fprintf('--- Condition %d ---\n', x);
    fprintf('Grade force:     %.2f N\n', F_grade);
    fprintf('Rolling force:   %.2f N\n', F_r);
    fprintf('Aero force:      %.2f N\n', F_aero);
    fprintf('Power required:  %.2f W (%.2f kW)\n\n', P_wheel, P_wheel/1000);
    fprintf('Motor Speed:     %.2f rad/s\n', omega_motor);
    fprintf('Motor Torque:    %.2f Nm\n', torque_motor);
end


%4. Calculate energy drawn from battery, MPGe, and range
conversion = 33.705; %kWh/gal
distance_total = sum(distance); % m
energy_total = sum(energy_battery);     % J
e_trial = energy_total / distance_total / 3.6; %Wh/km

MPGe = distance_total / energy_total * 3.6e6 * conversion / 1609.34;
range_km = E_usable / e_trial; 
range_mi = range_km / 1.609;

fprintf('Total distance:   %.2f km (%.2f mi)\n', distance_total/1000, distance_total/1609.34);
fprintf('Battery energy:   %.3f kWh\n', energy_total/3.6e6);
fprintf('Battery energy:   %.2f MPGe\n', MPGe);
fprintf('Range:   %.2f km\n', range_km);
fprintf('Range:   %.2f mi\n', range_mi);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%10. Cost Estimate%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

C_motor = 5000; %$ for Motor C
c_cell = 3; %$
C_battery = c_cell*n_s*n_p; %$
C_battery_hardware = 2000; %$
C_inverter = 2500; %$
C_boost_converter = 1500; %$
C_gearbox = 750;

C_total = C_motor + C_battery + C_battery_hardware + C_inverter + C_gearbox;