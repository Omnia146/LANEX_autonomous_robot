%% robot_setup.m  - run this BEFORE simulating mct443_manual.slx  (all workspace variables)
% Values marked [REPLACE] are placeholders until you have the motor listing / real measurements.
clear; clc;
%% ---- Robot geometry (new URDF) ----
R      = 0.0445;            % wheel radius [m]
B      = 0.22;              % track (wheel separation) [m]
m_body = 1.3;  m_wh = 0.06; % body mass, wheel mass [kg]
CPR    = 1500;              % encoder counts per wheel revolution (given)
%% ---- Battery / driver ----
Vbat   = 12;                % [V] (given)
drop   = 2.0;               % L298N voltage drop [V]  [REPLACE after measuring]
%% ---- DC motor, equivalent at the OUTPUT shaft (JGA25-370, 12 V, 350 rpm) ----
w_nl   = 350*2*pi/60;       % no-load speed [rad/s]
I_nl   = 0.15;              % no-load current [A]   [REPLACE from listing]
I_st   = 2.4;               % stall current [A]     [REPLACE from listing]
Ra     = Vbat/I_st;         % armature resistance [ohm]
La     = 2e-3;              % armature inductance [H] (small, not critical)
Ke     = (Vbat - Ra*I_nl)/w_nl;   % back-emf constant [V.s/rad]
Kt     = Ke;                % torque constant [N.m/A]  (equal in SI units)
J_rotor= 5e-4;              % rotor + gearbox inertia reflected to output [kg.m^2]  [REPLACE]
B_visc = 1e-4;              % rotor damping [N.m.s/rad]
J_load = (m_body+2*m_wh)/2*R^2 + 0.5*m_wh*R^2;   % robot mass share + wheel inertia per wheel
T_coul = 0.06;              % Coulomb friction torque [N.m]   [REPLACE]
T_break= 0.08;              % breakaway (stiction) torque [N.m] [REPLACE]
%% ---- ESP32 wheel loop (100 Hz): feed-forward + PI ----
Ts_w   = 0.01;
Kn=3.05; Vdn=1.0; dropn=2.0;           % controller's nominal motor model (for feed-forward)
tau_n=0.16; tc=0.08;                   % nominal lag, wanted closed-loop time constant [s]
Kp_w   = tau_n/(Kn*Vbat*tc);           % = 0.0546  [duty per rad/s]
Ki_w   = 1/(Kn*Vbat*tc);               % = 0.342   [duty per rad]
%% ---- Camera ----
Ts_cam = 0.04;  lat = 0.10;  s_y = 0.005;  s_p = 1.5*pi/180;
%% ---- Lane law + lane change ----
task = 2;                                 % 1 = one lane, straight ; 2 = two lanes with boxes
wn=2.5; zeta=1.0; kd1=wn^2; kd2=2*zeta*wn;
D=2.2; PITCH=0.448; YR=-PITCH/2; YL=PITCH/2;
vx=[0 2.25 2.26 4.45 4.46 6.25 6.26 8.45 8.46 9.2 9.75 10 12];
vv=[.25 .25 .20 .20 .25 .25 .20 .20 .25 .25 .08 0 0];
if task==2
  lane0=YR; X1=2.25; X2=6.25;             % start in the right lane, change at sonar distance (box 1.5 m ahead)
else
  lane0=0;  X1=1e3;  X2=1e3;              % never change lane
  vv=[.25 .25 .25 .25 .25 .25 .25 .25 .25 .25 .08 0 0];
end
x0=0.15; y0=lane0; th0=0;
%% ---- quick sanity print ----
fprintf('Ra=%.2f ohm  Ke=Kt=%.4f V.s/rad  J_total=%.2e kg.m^2  stall torque=%.3f N.m\n',Ra,Ke,J_rotor+J_load,Kt*Vbat/Ra);
fprintf('Kp_w=%.4f  Ki_w=%.4f  kd1=%.2f  kd2=%.2f\n',Kp_w,Ki_w,kd1,kd2);
