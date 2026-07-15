
%  TILT-ROTOR QUADCOPTER — TRAJECTORY CONTROL WITH TILT TRANSITION  
%  Reference: Quan Quan, "Introduction to Multicopter Design and Control"
%             Chapters 11.3–11.6 (cascade P+PI position, Euler PI attitude,
%             tilt-rotor M4 allocation, open-loop motor control)
%
%  Trajectory: (0,0,0) → takeoff 2m → hover → tilt 0→20° →
%              rectangle 5m×3m at 2m altitude → final hover
%
%  Convention: ENU, z UP, ZYX Euler angles (phi=roll, theta=pitch, psi=yaw)


clear; clc; close all;

%  1. PHYSICAL PARAMETERS

g   = 9.81;
m   = 0.847;           % [kg]
d   = 0.135;           % arm: centre to motor  [m]
de  = d / sqrt(2);     % effective moment arm (X-config) [m]

% Translational drag (linear model) 
% roughly level (sin(alpha)*Ft ≈ b_d*v):  b_d = m*g*tan(20°)/1.5 ≈ 2.0 N/(m/s)

b_d = 2.0;             % [N/(m/s)] linear drag coefficient (per axis)
Jxx = 3.2e-3;  Jyy = 3.2e-3;  Jzz = 5.8e-3;
J   = diag([Jxx, Jyy, Jzz]);

% propeller (5.5" × 5", 2-blade) 
A=6; epsilon=0.9; lambda_p=0.8; zeta=0.5; K0=6.11; Bp=2;
Hp=5*0.0254; Dp=5.5*0.0254;
phi_p  = epsilon * atan(Hp/(pi*Dp));
Ct_BEM = 0.25*pi^3 * lambda_p*zeta^2 * Bp*K0*phi_p / (pi*A + K0);
rho    = 1.225;
cT     = Ct_BEM * rho * Dp^4 / 3600;   % [N/RPM^2]
cM     = cT * 0.025 * Dp;              % [N*m/RPM^2]

% ---- Motor model ---------------------------------------------------------
N_hov   = sqrt(m*g / (4*cT));   % hover RPM at alpha=0
sig_hov = 0.70;
CR      = N_hov / sig_hov;      % RPM per unit throttle
b_m     = 0;
Tm      = 0.076;                % first-order time constant [s]
N_min   = 0.10 * N_hov;
N_max   = CR;
sig_min = N_min / CR;
sig_max = 1.0;

% ---- KST MS-320 Servo ----------------------------------------------------
tau_servo_max   = 0.314;        % [N*m]
omega_servo_max = 10.47;        % [rad/s]
J_tilt          = 1.52e-4;
J_spin          = 2.44e-5;
P_servo_rated   = tau_servo_max * omega_servo_max / 2;

fprintf('=== Tilt-Rotor Trajectory Control ===\n');
fprintf('  m=%.3f kg  cT=%.3e N/RPM^2  N_hov=%d RPM  sig_hov=%.2f  CR=%d RPM\n',...
        m, cT, round(N_hov), sig_hov, round(CR));

%% =========================================================================
%  2. TRAJECTORY DEFINITION
%  -----------------------------------------------------------------------
%  Rectangle 20 m × 12 m at 4 m altitude.  
%
%  Phases:
%    [0–6]  Takeoff        climb 0→4 m
%    [6–9]  Hover          alpha=0°, yaw=0°
%    [9–21] Leg +X         20 m forward,  alpha 0°→20° at t=9–11
%    [21–23]Corner 1       hover, yaw turn 0°→90°
%    [23–32]Leg +Y         12 m,  alpha=20°
%    [32–34]Corner 2       hover, yaw turn 90°→180°
%    [34–46]Leg –X         20 m,  alpha=20°
%    [46–48]Corner 3       hover, yaw turn 180°→270°
%    [48–57]Leg –Y         12 m,  alpha=20°
%    [57–61]Final hover    alpha 20°→0° at t=57–59, yaw→0°
%% =========================================================================
alpha_max_deg = 20;
alpha_max     = alpha_max_deg * pi/180;

%  Midpoints added at the centre of each leg so the PID has shorter
%  segments to track.
%    Leg +X mid: t=15 → (10, 0, 4)
%    Leg +Y mid: t=27.5 → (20, 6, 4)
%    Leg −X mid: t=40 → (10, 12, 4)
%    Leg −Y mid: t=52.5 → ( 0, 6, 4)

wp_t  = [0,  6,  9,   15, 21, 23, 27.5, 32, 34,  40, 46, 48, 52.5, 57, 61];
wp_px = [0,  0,  0,   10, 20, 20,   20, 20, 20,  10,  0,  0,    0,  0,  0];
wp_py = [0,  0,  0,    0,  0,  0,    6, 12, 12,  12, 12, 12,    6,  0,  0];
wp_pz = [0,  4,  4,    4,  4,  4,    4,  4,  4,   4,  4,  4,    4,  4,  4];

phase_t    = [0, 6, 9, 21, 23, 32, 34, 46, 48, 57, 61];
phase_names= {'Takeoff','Hover','Leg+X','Corner1','Leg+Y',...
              'Corner2','Leg−X','Corner3','Leg−Y','Final'};

% Velocity feedforward: exact segment derivatives of piecewise-linear trajectory.
% Each element is the constant desired velocity within that trajectory segment.
wp_vx = [diff(wp_px) ./ diff(wp_t), 0];   % [m/s] per segment
wp_vy = [diff(wp_py) ./ diff(wp_t), 0];
wp_vz = [diff(wp_pz) ./ diff(wp_t), 0];


%  3. CONTROLLER PARAMETERS
%  -----------------------------------------------------------------------
%  Sign convention: all errors defined as (actual − desired).
%  Altitude: evz = v_z − v_zd  →  fz = m*(g − Kp*evz − Ki*∫evz)
%     [negative evz = too slow → increase thrust ]
%  Horizontal: evh = v_h − v_hd → acc = −Kp*evh − Ki*∫evh
%     [negative evh = too slow → positive acc ]
%  Attitude cmd: phi_d = −acc_yb/g,  theta_d = acc_xb/g  (ENU, ZYX)
%     [positive theta = nose up → forward thrust ]


% Position outer PI  (position → velocity setpoint)
% Feedforward cancels the P-lag (e_ss = v/Kph). Integral removes residual.
Kph = 1.20 * eye(2);   kpz = 2.0;
Kih = 0.10 * eye(2);   kiz = 0.10;   % outer-loop integral gains

% Velocity limits (inner loop saturation)
a1  = 3.0;    % horizontal [m/s]
a4  = 2.5;    % vertical   [m/s]

% Position inner PI  (velocity error → acceleration / thrust)
Kvhp = 2.5 * eye(2);   Kvhi = 0.12 * eye(2);
kvzp = 4.0;            kvzi = 0.80;

% Attitude command saturation
a2 = 25 * pi/180;      % max roll/pitch command [rad]
theta_opt = 0 * pi/180;   

% Attitude angle P  (angle error → rate setpoint)
% K_om bandwidth ~ 5 rad/s for roll/pitch, 1.5 rad/s for yaw
K_om = diag([5.0, 5.0, 1.5]);

% Attitude rate PI  (rate error → moment)
% Physical torque limits:
%   Roll/pitch: tau_max = 2*de*cT*(N_max^2-N_hov^2) ~ 0.41 N*m
%   Yaw:        tau_max = 2*cM*(N_max^2-N_hov^2)    ~ 0.015 N*m
% Kp_at_rp = inner_bw * Jxx = 20 rad/s * 3.2e-3 = 0.064 N*m/(rad/s)
% Kp_at_yaw = 0.005 to stay within yaw torque limit
Kp_at = diag([0.064, 0.064, 0.005]);
Ki_at = diag([0.010, 0.010, 0.001]);

% Attitude saturation — per-axis physical limits
a10    = 30*pi/180;   % angle error sat [rad]
a11_rp = 0.35;        % roll/pitch moment limit [N*m]  (below 0.41 physical max)
a11_yaw= 0.012;       % yaw moment limit [N*m]         (below 0.015 physical max)

% Integral windup limits
int_eph_max = 1.5;     % outer position integral [m*s]
int_epz_max = 1.5;
int_evh_max = 3.0;     % inner velocity integral [m]
int_evz_max = 2.5;
int_eom_max = 1.0;

%% =========================================================================
%  4. SIMULATION SETUP
%% =========================================================================
dt   = 0.002;
Tend = 61;
t_vec= (0:dt:Tend);
Ns   = length(t_vec);

p   = [0;0;0];  v = zeros(3,1);  eta = zeros(3,1);  om = zeros(3,1);
Omg = N_hov * ones(4,1);

alpha_actual = 0;
alpha_prev   = 0;
psid_hold    = 0;        

int_eph = zeros(2,1);   int_epz = 0;     % outer position integrals
int_evh = zeros(2,1);   int_evz = 0;     % inner velocity integrals
int_eom = zeros(3,1);

P_h=zeros(3,Ns); V_h=zeros(3,Ns); Eta_h=zeros(3,Ns); Om_h=zeros(3,Ns);
Omg_h=zeros(4,Ns); Sig_h=zeros(4,Ns); Pd_h=zeros(3,Ns); Etad_h=zeros(3,Ns);
Vd_h=zeros(3,Ns); Omd_h=zeros(3,Ns);
Fd_h=zeros(1,Ns);
Alpha_cmd_h=zeros(1,Ns); Alpha_act_h=zeros(1,Ns); Alpha_dot_h=zeros(1,Ns);
Tau_front_h=zeros(1,Ns); Tau_rear_h=zeros(1,Ns);

%% =========================================================================
%  5. MAIN SIMULATION LOOP
%% =========================================================================
for k = 1:Ns
    tk = t_vec(k);

    %% 5a. Desired trajectory (linear interp)
    pd = [interp1(wp_t,wp_px,tk,'linear','extrap');
          interp1(wp_t,wp_py,tk,'linear','extrap');
          interp1(wp_t,wp_pz,tk,'linear','extrap')];

    % Velocity feedforward — trajectory segment lookup
    seg_ff = find(wp_t(1:end-1) <= tk, 1, 'last');
    if isempty(seg_ff); seg_ff = 1; end
    vhd_ff = [wp_vx(seg_ff); wp_vy(seg_ff)];
    vzd_ff  = wp_vz(seg_ff);

    % Desired yaw: track the direction of travel when tilted and moving.
    % This aligns the rotor tilt (always body-X) with the flight direction so
    % the body remains parallel to the ground during forward flight.
    % During hover segments (vhd_ff≈0) or before tilt, hold last heading.
    if norm(vhd_ff) > 0.15 && alpha_actual > 0.05
        % Unwrap: accumulate the shortest angular step so the reference
        % increases monotonically (0°→90°→180°→270°) instead of jumping
        % to -90° when atan2 wraps at ±180°.
        psi_raw = atan2(vhd_ff(2), vhd_ff(1));
        dpsi    = psi_raw - psid_hold;
        dpsi    = mod(dpsi + pi, 2*pi) - pi;   % normalise step to (−π, π]
        psid_hold = psid_hold + dpsi;
    end
    psid = psid_hold;

    %% 5b. Alpha command:
    %   0→20° sigmoid at start of Leg+X  (t = 9–11 s)
    %  20→0°  sigmoid at start of Final hover (t = 57–59 s)
    if     tk <= 9;   alpha_cmd = 0;
    elseif tk <= 11;  alpha_cmd = alpha_max * 0.5*(1 + tanh(6*(tk-10)/2));
    elseif tk <= 57;  alpha_cmd = alpha_max;
    elseif tk <= 59;  alpha_cmd = alpha_max * (1 - 0.5*(1 + tanh(6*(tk-58)/2)));
    else;             alpha_cmd = 0;
    end

    %% 5c. Servo rate limiter
    alpha_rate = max(min((alpha_cmd-alpha_actual)/dt, omega_servo_max), -omega_servo_max);
    alpha_actual = max(min(alpha_actual + alpha_rate*dt, alpha_max), 0);

    %% 5d. Servo torque  
    alpha_ddot      = (alpha_actual - alpha_prev) / dt;
    Omega_front_rad = mean(Omg(1:2)) * (2*pi/60);
    Omega_rear_rad  = mean(Omg(3:4)) * (2*pi/60);
    tau_front = 2*J_tilt*alpha_ddot + 2*J_spin*Omega_front_rad*alpha_rate;
    tau_rear  = 2*J_tilt*alpha_ddot + 2*J_spin*Omega_rear_rad *alpha_rate;
    alpha_prev = alpha_actual;

    %% 5e. Recompute M4 from current alpha
    ca = cos(alpha_actual);  sa = sin(alpha_actual);
    M4 = [ ca*cT,              ca*cT,             ca*cT,             ca*cT;
           de*ca*cT,          -de*ca*cT,          -de*ca*cT,          de*ca*cT;
          -de*ca*cT,          -de*ca*cT,           de*ca*cT,          de*ca*cT;
           cM-de*sa*cT,  -cM+de*sa*cT,   cM+de*sa*cT,  -cM-de*sa*cT];
    M4inv = pinv(M4);

    %% 5f. POSITION CONTROL
    % ---- Outer PI: position error → velocity setpoint -------------------
    eph = p(1:2) - pd(1:2);
    epz = p(3)   - pd(3);
    int_eph = max(min(int_eph + eph*dt, int_eph_max), -int_eph_max);
    int_epz = max(min(int_epz + epz*dt, int_epz_max), -int_epz_max);

    % Velocity setpoint = feedforward (cancel lag) + PI feedback (remove residual)
    vhd = satgd(-Kph*eph - Kih*int_eph + vhd_ff, a1);
    vzd = max(min(-kpz*epz - kiz*int_epz + vzd_ff, a4), -a4);

    % ---- Inner PI: velocity error → acceleration / thrust ----------------
    evh   = v(1:2) - vhd;             % actual − desired (negative when too slow)
    evz   = v(3)   - vzd;

    evh_s = satgd(evh, a1);
    evz_s = max(min(evz, a4), -a4);

    % Integrators with anti-windup clipping
    int_evh = max(min(int_evh + evh_s*dt, int_evh_max), -int_evh_max);
    int_evz = max(min(int_evz + evz_s*dt, int_evz_max), -int_evz_max);

    % Horizontal: acc_cmd = −Kp*evh − Ki*∫evh
    %   (evh<0 → acc_cmd>0: accelerate ✓)
    acc_cmd = -(Kvhp*evh_s + Kvhi*int_evh);

    % Map acceleration to attitude commands (ENU, ZYX, yaw-decoupled)
    %   Decompose desired acceleration into yaw-aligned body frame:
    %     acc_xb (forward) = cos(ψ)*ax + sin(ψ)*ay
    %     acc_yb (lateral) = −sin(ψ)*ax + cos(ψ)*ay
    %   Physics (small angle): px_ddot = g*theta, py_ddot = −g*phi
    %   → theta_d = acc_xb/g,  phi_d = −acc_yb/g
    cy = cos(eta(3));  sy = sin(eta(3));
    acc_xb =  cy*acc_cmd(1) + sy*acc_cmd(2);
    acc_yb = -sy*acc_cmd(1) + cy*acc_cmd(2);
    % Optimal pitch feedforward in the direction of flight, proportional to
    % current tilt angle (zero at alpha=0, full theta_opt at alpha=alpha_max).
    alpha_frac = alpha_actual / max(alpha_max, 1e-6);
    if norm(vhd_ff) > 0.10 && alpha_frac > 0.05
        vff_dir    = vhd_ff / norm(vhd_ff);            % unit flight direction (world)
        vff_bx     =  cy*vff_dir(1) + sy*vff_dir(2);  % project onto body-X
        vff_by     = -sy*vff_dir(1) + cy*vff_dir(2);  % project onto body-Y
        theta_bias =  theta_opt * alpha_frac * vff_bx;
        phi_bias   = -theta_opt * alpha_frac * vff_by;
    else
        theta_bias = 0;  phi_bias = 0;
    end
    hd_raw = [-acc_yb/g + phi_bias; acc_xb/g + theta_bias];   % [phi_d; theta_d]
    hd     = satgd(hd_raw, a2);
    phi_d   = hd(1);
    theta_d = hd(2);

    % Altitude: fz = m*(g − Kp*evz − Ki*∫evz)
    %   (evz<0 = too slow → increases thrust ✓)
    fz_des = m * (g - kvzp*evz_s - kvzi*int_evz);
    fz_des = max(fz_des, 0.3*m*g);     % floor at 30% hover (never cuts motors)
    % Scale by 1/cos(alpha) so vertical component = fz_des
    fd     = fz_des / max(ca, 0.1);
    fd     = min(fd, 4*cT*N_max^2);

    %% 5g. ATTITUDE CONTROL  (Euler PI)
    eta_d   = [phi_d; theta_d; psid];
    e_eta   = eta - eta_d;
    e_eta(3)= mod(e_eta(3) + pi, 2*pi) - pi;   % wrap yaw error to [−π, π]
    e_eta   = satgd(e_eta, a10);
    om_d    = -K_om * e_eta;

    e_om    = om - om_d;
    int_eom = max(min(int_eom + e_om*dt, int_eom_max), -int_eom_max);
    tau_d   = -(Kp_at*e_om + Ki_at*int_eom);
    % Per-axis saturation: roll/pitch and yaw have very different physical limits
    tau_d   = max(min(tau_d, [a11_rp; a11_rp; a11_yaw]), -[a11_rp; a11_rp; a11_yaw]);

    %% 5h. CONTROL ALLOCATION
    uv     = [fd; tau_d];
    Omg2_d = M4inv * uv;
    Omg2_d = max(Omg2_d, N_min^2);
    Omg_d  = sqrt(Omg2_d);

    %% 5i. MOTOR CONTROL (open-loop)
    sig_d = min(max((Omg_d - b_m)/CR, sig_min), sig_max);

    %% 5j. Store history
    P_h(:,k)=p; V_h(:,k)=v; Eta_h(:,k)=eta; Om_h(:,k)=om;
    Omg_h(:,k)=Omg; Sig_h(:,k)=sig_d; Pd_h(:,k)=pd; Etad_h(:,k)=eta_d;
    Vd_h(:,k)=[vhd; vzd]; Omd_h(:,k)=om_d;
    Fd_h(k)=fd;
    Alpha_cmd_h(k)=alpha_cmd; Alpha_act_h(k)=alpha_actual;
    Alpha_dot_h(k)=alpha_rate;
    Tau_front_h(k)=tau_front; Tau_rear_h(k)=tau_rear;

    %% 5k. Plant dynamics (Euler integration)
    % Motor first-order dynamics
    Omg_ss  = CR*sig_d + b_m;
    Omg     = max(Omg + (Omg_ss-Omg)/Tm * dt, N_min);

    % Actual forces & moments
    Omg2    = Omg.^2;
    FM      = M4 * Omg2;            % [F; tau_roll; tau_pitch; tau_yaw]
    f_tot   = sum(cT * Omg2);       % total propeller thrust magnitude

    % Body-to-earth rotation (ZYX)
    phi_n=eta(1); th=eta(2); ps=eta(3);
    cph=cos(phi_n); sph=sin(phi_n);
    cth=cos(th);    sth=sin(th);
    cps=cos(ps);    sps=sin(ps);
    R = [cps*cth, cps*sth*sph-sps*cph, cps*sth*cph+sps*sph;
         sps*cth, sps*sth*sph+cps*cph, sps*sth*cph-cps*sph;
        -sth,     cth*sph,              cth*cph             ];

    % Thrust in body frame (tilt about body-Y by alpha)
    F_body  = [f_tot*sin(alpha_actual); 0; f_tot*cos(alpha_actual)];
    F_earth = R * F_body;
    % Linear translational drag (calibrated for level-body forward flight)
    F_drag  = -b_d * v;
    vdot    = [0;0;-g] + F_earth/m + F_drag/m;

    % Kinematics
    tth = tan(th);
    W   = [1, sph*tth, cph*tth; 0, cph, -sph; 0, sph/cth, cph/cth];
    eta_dot = W * om;

    % Angular dynamics
    om_dot = J \ (FM(2:4) - cross(om, J*om));

    % Integrate
    p   = p   + v      * dt;
    v   = v   + vdot   * dt;
    eta = eta + eta_dot* dt;
    om  = om  + om_dot * dt;

    % Ground constraint
    if p(3) < 0; p(3)=0; if v(3)<0; v(3)=0; end; end
end

fprintf('Simulation complete. Generating plots...\n');


%  6. FIGURES 

r2d = 180/pi;

%% Figure 1: 12 States
sa = [P_h; V_h; Eta_h*r2d; Om_h*r2d];
sd = [Pd_h; Vd_h; Etad_h*r2d; Omd_h*r2d];
ylbl = {'p_x [m]','p_y [m]','p_z [m]','v_x [m/s]','v_y [m/s]','v_z [m/s]',...
        '\phi [deg]','\theta [deg]','\psi [deg]','p [°/s]','q [°/s]','r [°/s]'};
fig1 = figure('Name','12 State Responses','Position',[30 30 1400 860],'Color','w');
for i=1:12
    ax=subplot(4,3,i); hold on; grid on; box on;
    plot(t_vec,sa(i,:),'b','LineWidth',1.5);
    if ~all(isnan(sd(i,:))); plot(t_vec,sd(i,:),'r--','LineWidth',1.2); end
    for pt=phase_t(2:end-1); xline(pt,'k:','LineWidth',0.8); end
    ylabel(ylbl{i},'FontSize',8); xlabel('t [s]','FontSize',7);
    set(ax,'FontSize',8,'Color','w');
    if i==1; legend('Actual','Desired','Location','best','FontSize',7); end
end
set(findall(fig1,'type','axes'),'XColor','k','YColor','k','ZColor','k');
set(findall(fig1,'type','text'),'Color','k');
sgtitle(sprintf('State Responses — m=%.3f kg, \\alpha_{max}=%d deg',m,alpha_max_deg),...
        'FontSize',13,'FontWeight','bold');

%% Figure 2: 3D Trajectory
% Corners + leg midpoints (diamond markers) for the reference rectangle
wpts_px = [0,  0, 20, 20,  0,  0];
wpts_py = [0,  0,  0, 12, 12,  0];
wpts_pz = [0,  4,  4,  4,  4,  4];
mids_px = [10, 20, 10,  0];   % leg midpoints
mids_py = [ 0,  6, 12,  6];
mids_pz = [ 4,  4,  4,  4];
fig2 = figure('Name','3D Trajectory','Position',[30 30 1200 560],'Color','w');
subplot(1,2,1);
plot3(P_h(1,:),P_h(2,:),P_h(3,:),'b','LineWidth',2); hold on; grid on; box on;
plot3(Pd_h(1,:),Pd_h(2,:),Pd_h(3,:),'r--','LineWidth',1.5);
scatter3(wpts_px,wpts_py,wpts_pz,100,'rs','filled');
scatter3(mids_px,mids_py,mids_pz,80,'r^','filled');
active = [1,2,3,5,7,9];
for i = active
    if i <= length(phase_t)-1
        tm = 0.5*(phase_t(i)+phase_t(i+1));
        xp = interp1(t_vec,P_h(1,:),tm);
        yp = interp1(t_vec,P_h(2,:),tm);
        zp = interp1(t_vec,P_h(3,:),tm);
        text(xp,yp,zp+0.25,phase_names{i},'FontSize',7,'Color',[0.2 0.2 0.5],'FontWeight','bold');
    end
end
xlabel('p_x [m]','FontSize',10); ylabel('p_y [m]','FontSize',10); zlabel('p_z [m]','FontSize',10);
title('3D Trajectory','FontSize',11); view(-40,28); axis tight;
legend('Actual','Desired','Corners','Midpoints','Location','best','FontSize',9);
subplot(1,2,2);
plot(P_h(1,:),P_h(2,:),'b','LineWidth',2); hold on; grid on; box on;
plot(Pd_h(1,:),Pd_h(2,:),'r--','LineWidth',1.5);
scatter(wpts_px,wpts_py,100,'rs','filled');
scatter(mids_px,mids_py,80,'r^','filled');
xlabel('p_x [m]','FontSize',10); ylabel('p_y [m]','FontSize',10); axis equal; grid on;
title('XY Top View','FontSize',11);
legend('Actual','Desired','Corners','Midpoints','Location','best','FontSize',9);
set(findall(fig2,'type','axes'),'Color','w','XColor','k','YColor','k','ZColor','k');
set(findall(fig2,'type','text'),'Color','k');
sgtitle('Trajectory Tracking — 20×12 m Rectangle at 4 m Altitude','FontSize',13,'FontWeight','bold');

%% Figure 3: Servo Actuator Effort
P_front_h = Tau_front_h .* Alpha_dot_h;
P_rear_h  = Tau_rear_h  .* Alpha_dot_h;
fig3 = figure('Name','Actuator Effort','Position',[30 30 1200 800],'Color','w');

ax1=subplot(4,1,1);
plot(t_vec,Alpha_cmd_h*r2d,'r--','LineWidth',1.5,'DisplayName','\alpha_{cmd}'); hold on; grid on; box on;
plot(t_vec,Alpha_act_h*r2d,'b','LineWidth',1.5,'DisplayName','\alpha_{actual}');
yline(alpha_max*r2d,'k:','LineWidth',1,'DisplayName','\alpha_{max}');
for pt=phase_t(2:end-1); xline(pt,'k:','LineWidth',0.7); end
ylabel('[deg]'); title('Tilt Angle'); legend('Location','best','FontSize',8); set(ax1,'FontSize',9,'Color','w');

ax2=subplot(4,1,2);
plot(t_vec,Alpha_dot_h,'b','LineWidth',1.5); hold on; grid on; box on;
yline( omega_servo_max,'r--','LineWidth',1.2,'DisplayName','+\omega_{max}');
yline(-omega_servo_max,'r--','LineWidth',1.2,'DisplayName','-\omega_{max}');
for pt=phase_t(2:end-1); xline(pt,'k:','LineWidth',0.7); end
ylabel('[rad/s]'); title('Tilt Rate');
legend({'Rate','+\omega_{max}','-\omega_{max}'},'Location','best','FontSize',8); set(ax2,'FontSize',9,'Color','w');

ax3=subplot(4,1,3);
plot(t_vec,Tau_front_h,'b','LineWidth',1.5,'DisplayName','Front (M1,M2)'); hold on; grid on; box on;
plot(t_vec,Tau_rear_h,'Color',[.85 .33 .1],'LineWidth',1.5,'DisplayName','Rear (M3,M4)');
yline( tau_servo_max,'r--','LineWidth',1.2,'DisplayName','+\tau_{max}');
yline(-tau_servo_max,'r--','LineWidth',1.2,'DisplayName','-\tau_{max}');
for pt=phase_t(2:end-1); xline(pt,'k:','LineWidth',0.7); end
ylabel('[N*m]'); title('Servo Torque'); legend('Location','best','FontSize',8); set(ax3,'FontSize',9,'Color','w');

ax4=subplot(4,1,4);
plot(t_vec,abs(P_front_h),'b','LineWidth',1.5,'DisplayName','Front servo'); hold on; grid on; box on;
plot(t_vec,abs(P_rear_h),'Color',[.85 .33 .1],'LineWidth',1.5,'DisplayName','Rear servo');
yline(P_servo_rated,'r--','LineWidth',1.2,'DisplayName','Rated power');
for pt=phase_t(2:end-1); xline(pt,'k:','LineWidth',0.7); end
ylabel('[W]'); xlabel('t [s]'); title('Servo Power');
legend('Location','best','FontSize',8); set(ax4,'FontSize',9,'Color','w');
set(findall(fig3,'type','axes'),'XColor','k','YColor','k','ZColor','k');
set(findall(fig3,'type','text'),'Color','k');
sgtitle(sprintf('KST MS-320 Servo Effort  (\\tau_{max}=%.3f N*m, \\omega_{max}=%.1f rad/s)',...
        tau_servo_max,omega_servo_max),'FontSize',12,'FontWeight','bold');

%% Figure 4: Throttle & Motor Speeds
motor_lbl={'M1 FL (CCW)','M2 FR (CW)','M3 RR (CCW)','M4 RL (CW)'};
clr=lines(4);
fig4 = figure('Name','Throttle & Motor Speeds','Position',[30 30 1300 740],'Color','w');
for mi=1:4
    subplot(4,2,2*mi-1);
    plot(t_vec,Sig_h(mi,:),'Color',clr(mi,:),'LineWidth',1.5); hold on; grid on; box on;
    yline(sig_hov,'k--','LineWidth',1.0);
    for pt=phase_t(2:end-1); xline(pt,'k:','LineWidth',0.7); end
    ylabel('\sigma [-]','FontSize',8); xlabel('t [s]','FontSize',7);
    title([motor_lbl{mi} '  Throttle'],'FontSize',8,'FontWeight','bold');
    ylim([0 1.05]); set(gca,'FontSize',8,'Color','w');

    subplot(4,2,2*mi);
    plot(t_vec,Omg_h(mi,:),'Color',clr(mi,:),'LineWidth',1.5); hold on; grid on; box on;
    yline(N_hov,'k--','LineWidth',1.0);
    for pt=phase_t(2:end-1); xline(pt,'k:','LineWidth',0.7); end
    ylabel('\Omega [RPM]','FontSize',8); xlabel('t [s]','FontSize',7);
    title([motor_lbl{mi} '  Speed'],'FontSize',8,'FontWeight','bold');
    set(gca,'FontSize',8,'Color','w');
end
set(findall(fig4,'type','axes'),'XColor','k','YColor','k','ZColor','k');
set(findall(fig4,'type','text'),'Color','k');
sgtitle(sprintf('Throttle & Motor Speeds  (\\alpha_{max}=%d deg)',alpha_max_deg),...
        'FontSize',13,'FontWeight','bold');


%  7. REAL-TIME 3-D ANIMATION 
%  Body: flat rectangular plate (parallelogram).
%  Red quiver on top shows forward (+X) direction.
%  Stalk quivers show tilt direction with arrowheads.
%  Thrust quivers retained.

anim_fps  = 20;
anim_skip = round(1/(anim_fps*dt));
anim_idx  = 1:anim_skip:Ns;
N_frames  = length(anim_idx);

%  Drone geometry
RS       = 4;               % render scale (4× physical → visible in scene)
arm_vis  = 0.135 * RS;      % arm length  [m, visual]
stk_vis  = 0.038 * RS;      % stalk length [m, visual]
rot_vis  = 0.034 * RS;      % rotor radius [m, visual]
bw_vis   = 0.052 * RS;      % body half-width reference
bh_vis   = 0.016 * RS;      % body half-height reference

% Arm azimuths in body X-Y plane: FL=45°, RL=135°, RR=225°, FR=315°
arm_phi_v  = [45, 135, 225, 315] * pi/180;
arm_spin_v = [ 1,  -1,   1,  -1];   % +1=CCW, -1=CW

% Rotor polygon (37 pts → closed loop)
theta_cd = linspace(0, 2*pi, 37);

% ---- Colors (tuned for white background) ---------------------------------
C_body  = [0.28 0.30 0.35];   % dark-grey plate body
C_edge  = [0.55 0.58 0.63];   % plate edge highlight
C_arm   = [0.30 0.30 0.33];   % arm
C_motor = [0.12 0.12 0.15];   % motor hub
C_thr   = [0.90 0.10 0.05];   % thrust arrow (red)
C_fwd   = [0.95 0.05 0.05];   % forward direction arrow (bright red)
C_ccw   = [0.12 0.45 0.85];   % CCW rotor (blue)
C_cw    = [0.88 0.42 0.05];   % CW  rotor (orange)

% ---- Flat rectangular plate body (parallelogram) -------------------------
% Thin box: half-lengths pl (X), pw (Y), ph (Z).
pl = bw_vis * 1.10;    % half-length fore-aft
pw = bw_vis * 0.80;    % half-width lateral
ph = bh_vis * 0.55;    % half-height (thin plate)

% 8 corners in body frame (3×8, columns = vertices)
plate_verts_b = [-pl, -pw, -ph;  pl, -pw, -ph;  pl,  pw, -ph; -pl,  pw, -ph; ...
                 -pl, -pw,  ph;  pl, -pw,  ph;  pl,  pw,  ph; -pl,  pw,  ph]';

% 6 quad faces
plate_faces = [1 2 3 4;   % bottom (-Z)
               5 6 7 8;   % top    (+Z)
               1 2 6 5;   % front  (+X side)
               4 3 7 8;   % back   (-X side)
               1 4 8 5;   % port   (-Y side)
               2 3 7 6];  % starboard (+Y side)

% ---- Forward-direction arrow (red, on top surface, pointing body +X) -----
arr_len    = arm_vis * 0.75;   % visible arrow length
fwd_orig_b = [0; 0; ph];       % top surface centre (body frame)
fwd_dir_b  = [arr_len; 0; 0];  % body +X direction, scaled to desired length

% ---- Rotation matrix helper ----------------------------------------------
R_fn = @(ev) [cos(ev(3))*cos(ev(2)), ...
    cos(ev(3))*sin(ev(2))*sin(ev(1))-sin(ev(3))*cos(ev(1)), ...
    cos(ev(3))*sin(ev(2))*cos(ev(1))+sin(ev(3))*sin(ev(1)); ...
    sin(ev(3))*cos(ev(2)), ...
    sin(ev(3))*sin(ev(2))*sin(ev(1))+cos(ev(3))*cos(ev(1)), ...
    sin(ev(3))*sin(ev(2))*cos(ev(1))-cos(ev(3))*sin(ev(1)); ...
    -sin(ev(2)), cos(ev(2))*sin(ev(1)), cos(ev(2))*cos(ev(1))];

% ---- Build figure (white) ------------------------------------------------
hf = figure('Name','3-D Animation — Tilt-Rotor Quadcopter (v3)',...
            'Position',[60 60 980 740],'Color','w');
ax5 = axes('Parent',hf,'Color','w');
hold(ax5,'on'); grid(ax5,'on'); box(ax5,'on');
ax5.GridColor  = [0.82 0.82 0.82];
ax5.GridAlpha  = 0.6;
ax5.XColor = 'k'; ax5.YColor = 'k'; ax5.ZColor = 'k';
ax5.FontSize = 10;
set(ax5,'Projection','perspective');
view(ax5,-40,26);
xlabel(ax5,'p_x [m]','Color','k');
ylabel(ax5,'p_y [m]','Color','k');
zlabel(ax5,'p_z [m]','Color','k');

buf=0.9;
xrng=[min(P_h(1,:))-buf, max(P_h(1,:))+buf];
yrng=[min(P_h(2,:))-buf, max(P_h(2,:))+buf];
zrng=[-0.05, max(P_h(3,:))+buf];
xlim(ax5,xrng); ylim(ax5,yrng); zlim(ax5,zrng);

% Ground plane (light green-grey)
[gx,gy]=meshgrid(linspace(xrng(1),xrng(2),5),linspace(yrng(1),yrng(2),5));
surf(ax5,gx,gy,zeros(size(gx)),'FaceAlpha',0.25,'FaceColor',[0.82 0.90 0.78],...
     'EdgeColor',[0.68 0.78 0.62],'EdgeAlpha',0.6,'HandleVisibility','off');

% Desired path & waypoints (static)
plot3(ax5,Pd_h(1,:),Pd_h(2,:),Pd_h(3,:),'--',...
    'Color',[0.80 0.15 0.15],'LineWidth',1.4,'DisplayName','Desired path');
scatter3(ax5,[0 20 20 0],[0 0 12 12],4*ones(1,4),90,'filled',...
    'MarkerFaceColor',[0.95 0.58 0.08],'MarkerEdgeColor','k','DisplayName','Waypoints');

% Growing actual path
h_trace = plot3(ax5,P_h(1,1),P_h(2,1),P_h(3,1),'-',...
    'Color',[0.15 0.45 0.88],'LineWidth',2.5,'DisplayName','Actual path');
% Ground shadow
h_shadow = plot3(ax5,0,0,0.005,'+','Color',[0.55 0.55 0.55],'MarkerSize',8,...
    'HandleVisibility','off');

% ---- Flat plate body (single patch, 6 faces) -----------------------------
h_body = patch(ax5, 'Vertices', plate_verts_b', 'Faces', plate_faces, ...
    'FaceColor', C_body, 'FaceAlpha', 0.90, ...
    'EdgeColor', C_edge, 'LineWidth', 1.0, 'HandleVisibility', 'off');

% ---- Forward direction arrow (red quiver, body +X, starts at top centre) -
h_fwd = quiver3(ax5, fwd_orig_b(1), fwd_orig_b(2), fwd_orig_b(3), ...
    fwd_dir_b(1), fwd_dir_b(2), fwd_dir_b(3), 0, ...
    'Color', C_fwd, 'LineWidth', 3.5, 'MaxHeadSize', 0.80, ...
    'HandleVisibility', 'off');

% ---- Per-motor: arm, stalk (quiver=tilt direction), hub, rotor, blades, thrust
h_arm  = gobjects(4,1);
h_stk  = gobjects(4,1);   % quiver3 — arrowhead shows tilt direction
h_hub  = gobjects(4,1);
h_rot  = gobjects(4,1);
h_bld  = gobjects(4,2);
h_quiv = gobjects(4,1);
for mi=1:4
    rc = C_ccw; if arm_spin_v(mi)<0; rc=C_cw; end
    re = rc * 0.60;
    h_arm(mi) = plot3(ax5,[0 0],[0 0],[0 0],'-',...
        'Color',C_arm,'LineWidth',5,'HandleVisibility','off');
    % Stalk as quiver: arrowhead at motor end indicates tilt direction
    h_stk(mi) = quiver3(ax5, 0, 0, 0, 0, 0, stk_vis, 0, ...
        'Color', rc, 'LineWidth', 3.5, 'MaxHeadSize', 0.65, ...
        'HandleVisibility', 'off');
    h_hub(mi) = plot3(ax5,0,0,0,'o','MarkerSize',11,...
        'MarkerFaceColor',C_motor,'MarkerEdgeColor',rc,'LineWidth',1.5,...
        'HandleVisibility','off');
    % Rotor disc as filled patch polygon
    h_rot(mi) = patch(ax5,'Vertices',zeros(37,3),'Faces',1:37,...
        'FaceColor',rc,'FaceAlpha',0.40,'EdgeColor',re,'LineWidth',1.6,...
        'HandleVisibility','off');
    % Two blade crosshair lines per rotor
    for bi=1:2
        h_bld(mi,bi) = plot3(ax5,[0 0],[0 0],[0 0],'-',...
            'Color',re,'LineWidth',2.5,'HandleVisibility','off');
    end
    % Thrust quiver (kept from original)
    h_quiv(mi) = quiver3(ax5,0,0,0,0,0,0.3,0,...
        'Color',C_thr,'LineWidth',2.5,'MaxHeadSize',0.65,'HandleVisibility','off');
end

h_ann = annotation(hf,'textbox',[0.01 0.80 0.22 0.14],'String','',...
    'FitBoxToText','on','BackgroundColor','w',...
    'EdgeColor',[0.60 0.60 0.60],'Color','k','FontSize',10.0,...
    'FontName','Monospaced');
h_title = title(ax5,'','FontSize',12,'Color','k','FontWeight','bold');
legend(ax5,'show','Location','northeast','FontSize',9,...
    'TextColor','k','Color','w','EdgeColor',[0.7 0.7 0.7]);

%% GIF export setup 
gif_fps    = 10;
gif_step   = round(anim_fps / gif_fps);
scr_dir    = fileparts(mfilename('fullpath'));
if isempty(scr_dir); scr_dir = pwd; end
gif_file   = fullfile(scr_dir, 'tilt_rotor_animation_v3.gif');
gif_first  = true;
gif_delay  = 1 / gif_fps;
fprintf('GIF will be saved to:\n  %s\n', gif_file);

%% Animation loop 
fprintf('Animating %d frames at %d fps  (GIF at %d fps)...\n', ...
        N_frames, anim_fps, gif_fps);
for fi = 1:N_frames
    kf    = anim_idx(fi);
    tk_f  = t_vec(kf);
    p_f   = P_h(:,kf);
    eta_f = Eta_h(:,kf);
    al_f  = Alpha_act_h(kf);
    sg_f  = mean(Sig_h(:,kf));

    Rf = R_fn(eta_f);   % body→earth rotation matrix

    % Stalk/rotor-disc basis vectors in body frame
    stk_b = [sin(al_f);  0; cos(al_f)];    % tilt axis (motor axis direction)
    v1b   = [cos(al_f);  0; -sin(al_f)];   % rotor-plane tangent (fore-aft)
    v2b   = [0; 1; 0];                      % rotor-plane tangent (lateral)

    % Path trace & shadow
    set(h_trace,'XData',P_h(1,1:kf),'YData',P_h(2,1:kf),'ZData',P_h(3,1:kf));
    set(h_shadow,'XData',p_f(1),'YData',p_f(2),'ZData',0.005);

    % ---- Flat plate body: rotate 8 corners to earth frame ----------------
    plate_e = (Rf * plate_verts_b + p_f)';   % 8×3
    set(h_body, 'Vertices', plate_e);

    % ---- Forward arrow: rotate origin and direction to earth frame -------
    fwd_orig_e = p_f + Rf * fwd_orig_b;
    fwd_dir_e  = Rf  * fwd_dir_b;
    set(h_fwd, 'XData', fwd_orig_e(1), 'YData', fwd_orig_e(2), 'ZData', fwd_orig_e(3), ...
        'UData', fwd_dir_e(1), 'VData', fwd_dir_e(2), 'WData', fwd_dir_e(3));

    for mi=1:4
        % Arm tip (body frame) and motor tip (body frame)
        ab_b = arm_vis * [cos(arm_phi_v(mi)); sin(arm_phi_v(mi)); 0];
        mt_b = ab_b + stk_vis * stk_b;
        ab_e = p_f + Rf*ab_b;
        mt_e = p_f + Rf*mt_b;

        % Arm
        set(h_arm(mi),'XData',[p_f(1) ab_e(1)],...
            'YData',[p_f(2) ab_e(2)],'ZData',[p_f(3) ab_e(3)]);

        % Stalk quiver: origin=arm tip, direction=tilt axis × stalk length
        stk_vec_e = Rf * (stk_b * stk_vis);
        set(h_stk(mi), 'XData', ab_e(1), 'YData', ab_e(2), 'ZData', ab_e(3), ...
            'UData', stk_vec_e(1), 'VData', stk_vec_e(2), 'WData', stk_vec_e(3));

        % Motor hub at tip of stalk
        set(h_hub(mi),'XData',mt_e(1),'YData',mt_e(2),'ZData',mt_e(3));

        % Rotor disc (filled polygon in disc plane)
        circ_b = mt_b + rot_vis*(v1b*cos(theta_cd) + v2b*sin(theta_cd));
        circ_e = p_f + Rf*circ_b;    % 3×37
        set(h_rot(mi),'Vertices',circ_e');

        % Blade crosshairs (two diameters at 0° and 90°)
        for bi=1:2
            bang = (bi-1)*pi/2;
            p1e = p_f + Rf*(mt_b + rot_vis*0.91*(cos(bang)*v1b + sin(bang)*v2b));
            p2e = p_f + Rf*(mt_b - rot_vis*0.91*(cos(bang)*v1b + sin(bang)*v2b));
            set(h_bld(mi,bi),'XData',[p1e(1) p2e(1)],...
                'YData',[p1e(2) p2e(2)],'ZData',[p1e(3) p2e(3)]);
        end

        % Thrust quiver along tilt axis (from motor tip)
        thr_e = Rf*stk_b * (arm_vis*0.50);
        set(h_quiv(mi),'XData',mt_e(1),'YData',mt_e(2),'ZData',mt_e(3),...
            'UData',thr_e(1),'VData',thr_e(2),'WData',thr_e(3));
    end

    ph_idx = find(phase_t<=tk_f,1,'last');
    if ph_idx>length(phase_names); ph_idx=length(phase_names); end
    set(h_title,'String',sprintf('t = %.2f s  |  %s',tk_f,phase_names{ph_idx}));
    set(h_ann,'String',sprintf(' alpha = %.1f deg\n phi   = %.1f deg\n theta = %.1f deg\n psi   = %.1f deg\n sigma = %.3f\n z     = %.2f m',...
        al_f*r2d, eta_f(1)*r2d, eta_f(2)*r2d, eta_f(3)*r2d, sg_f, p_f(3)));
    drawnow limitrate;

    % Capture GIF frame 
    if mod(fi-1, gif_step) == 0
        frame_img        = getframe(hf);
        [idx_img, cmap]  = rgb2ind(frame2im(frame_img), 256, 'nodither');
        if gif_first
            imwrite(idx_img, cmap, gif_file, 'gif', ...
                'LoopCount', Inf, 'DelayTime', gif_delay);
            gif_first = false;
        else
            imwrite(idx_img, cmap, gif_file, 'gif', ...
                'WriteMode', 'append', 'DelayTime', gif_delay);
        end
    end
end
fprintf('Animation complete.\n');
fprintf('GIF saved: %s  (%d frames, %.1f MB est.)\n\n', ...
        gif_file, ceil(N_frames/gif_step), ceil(N_frames/gif_step)*50/1024);


%  8. SUMMARY

idx_hov = t_vec>=6 & t_vec<=9;
fprintf('=== Summary ===\n');
pe = P_h(:,end)-Pd_h(:,end);
fprintf('  Final pos error [x,y,z]: [%.3f %.3f %.3f] m\n', pe(1), pe(2), pe(3));
fprintf('  Mean hover throttle Ph1: %.3f  (nominal %.2f)\n', mean(Sig_h(:,idx_hov),'all'), sig_hov);
fprintf('  Max throttle any motor : %.3f\n', max(Sig_h(:)));
fprintf('  Min throttle any motor : %.3f\n', min(Sig_h(:)));
fprintf('  Max servo torque front : %.4f N*m  (%.1f%% rated)\n', max(abs(Tau_front_h)), 100*max(abs(Tau_front_h))/tau_servo_max);
fprintf('  Max servo torque rear  : %.4f N*m  (%.1f%% rated)\n', max(abs(Tau_rear_h)),  100*max(abs(Tau_rear_h))/tau_servo_max);
fprintf('  Alpha achieved         : %.2f deg\n', max(Alpha_act_h)*r2d);


%  LOCAL FUNCTIONS

function y = satgd(x, a)
% Direction-guaranteed saturation (Quan Sect. 10.2.2): scales the whole
% vector uniformly so that max(|x_i|) <= a while preserving direction.
    nrm = max(abs(x));
    if nrm > a; y = x*(a/nrm); else; y = x; end
end
