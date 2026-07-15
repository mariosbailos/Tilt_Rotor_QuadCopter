
%  OPTIMAL PITCH — CFD MODEL + EXPERIMENTAL VALIDATION  (v2)
%  Tilt-Rotor Quadcopter
%
%  v2 additions (Sections 12-15):
%    • Differential tilt configurations:
%        20_10 : front=20°, rear=10°  (rear rotors "look up" 10° more, Δα=10°)
%        40_15 : front=40°, rear=25°  (Δα=15°)
%    • Head-to-head comparison of the two diff configs
%    • Figure 6 — all configs overlaid (power, endurance, σ, thrust, RPM, bar)
%    • Figure 7 — 3D view with per-rotor tilt angles shown
%    • Figure 8 — direct 20_10 vs 40_15 head-to-head

clear; clc; close all;

%% =========================================================================
%  0. EXPORT ULG → MAT
%% =========================================================================
cfd_dir  = fileparts(mfilename('fullpath'));
mat_file = fullfile(cfd_dir, 'flight_data.mat');
py_script = fullfile(cfd_dir, 'export_ulg_data.py');

if ~isfile(mat_file)
    fprintf('Running Python export script...\n');
    status = system(sprintf('python "%s"', py_script));
    if status ~= 0 || ~isfile(mat_file)
        error('export_ulg_data.py failed. Run it manually first.');
    end
end


%  1. LOAD EXPERIMENTAL DATA

fd = load(mat_file);

% Per-flight time-series  (cell array avoids struct-array cell-wrapping)
F  = {fd.flight1, fd.flight2};
nF = 2;

% Flight labels
flight_names = {'Flight 1','Flight 2'};

% Gather hover statistics from both flights (weighted mean)
hov_P_vec     = [F{1}.stats.hover_power_W,    F{2}.stats.hover_power_W   ];
hov_I_vec     = [F{1}.stats.hover_current_A,  F{2}.stats.hover_current_A ];
hov_V_vec     = [F{1}.stats.hover_voltage_V,  F{2}.stats.hover_voltage_V ];
hov_sig_vec   = [F{1}.stats.hover_sigma,       F{2}.stats.hover_sigma      ];
hov_pitch_vec = [F{1}.stats.hover_pitch_deg,   F{2}.stats.hover_pitch_deg  ];
hov_rho_vec   = [F{1}.stats.hover_rho,         F{2}.stats.hover_rho        ];
n_hov_vec     = double([F{1}.stats.n_hover,     F{2}.stats.n_hover          ]);

w = n_hov_vec / sum(n_hov_vec);   % sample-count weights

P_hov_exp    = dot(w, hov_P_vec);      % total hover power [W]
I_hov_exp    = dot(w, hov_I_vec);      % battery current   [A]
V_hov_exp    = dot(w, hov_V_vec);      % battery voltage   [V]
sigma_hov    = dot(w, hov_sig_vec);    % mean motor throttle (0–1)
pitch_hov    = dot(w, hov_pitch_vec);  % mean hover pitch  [deg]
rho_exp      = dot(w, hov_rho_vec);    % measured air density [kg/m³]

% Measured flight durations and energy
dur_vec = [F{1}.stats.flight_duration_s, F{2}.stats.flight_duration_s];
mah_vec = [F{1}.stats.total_mah_used,    F{2}.stats.total_mah_used   ];

fprintf('=== Experimental Summary (weighted hover mean) ===\n');
fprintf('  Air density rho  : %.4f kg/m^3\n', rho_exp);
fprintf('  Hover voltage    : %.2f V\n',  V_hov_exp);
fprintf('  Hover current    : %.2f A\n',  I_hov_exp);
fprintf('  Hover power      : %.1f W\n',  P_hov_exp);
fprintf('  Hover sigma      : %.3f\n',    sigma_hov);
fprintf('  Hover pitch      : %.1f deg\n', pitch_hov);
for k = 1:nF
    fprintf('  %s: %.0f mAh / %.0f s  (est. full endurance %.1f min)\n', ...
        flight_names{k}, mah_vec(k), dur_vec(k), ...
        dur_vec(k)/mah_vec(k) * (0.8*1300) / 60);
end
fprintf('\n');


%  2. MODEL PARAMETERS


% --- Propeller ---
A  = 6; epsilon = 0.9; lambda = 0.8; zeta = 0.5;
e  = 0.8; Cfd = 0.015; a0 = 0; K0 = 6.11; Bp = 2;
Hp = 5*0.0254;
Dp = 5.5*0.0254;

phi_p = epsilon*atan(Hp/(pi*Dp)) - a0;
Ct    = 0.25*pi^3 * lambda*zeta^2 * Bp*K0 * phi_p / (pi*A + K0);
Cd_p  = Cfd + pi*A*K0^2/e * phi_p^2 / (pi*A+K0)^2;
Cm    = (1/8)*A*pi^2 * Cd_p * zeta^2*lambda*Bp^2;

% --- Motor (MLX) ---
KV0_mlx = 1155; Im0 =  0.5; Um0 = 14.8; Rm = 0.11;
% --- ESC / Battery (MLX) ---
Re = 0.003; Cb = 1300; Ub_mlx = 14.8; Rb = 0.06; Iother = 1;
Cmin = 0.2*Cb;

% --- Quadcopter ---
m_mlx = 0.847;             % mass from MLX [kg]  (drone + all electronics = 847 g)
g     = 9.81;
nr    = 4;
Ub_exp   = V_hov_exp;                          % battery voltage at hover
Umotor_h = sigma_hov * Ub_exp;                 % motor terminal voltage
Imotor_h = (I_hov_exp/nr) / sigma_hov;         % motor current (ESC step-up)

% Hover RPM from thrust equation: T = Ct*rho*(N/60)^2*Dp^4
%   At hover: T_per_rotor = m*g/4  →  need mass.
%   Use power to close the loop:
%   P_mech_per_rotor = Cm*rho*(N/60)^3*Dp^5*2pi
%   P_elec_per_rotor = Umotor * Imotor
%   η = P_mech / P_elec  → η at hover

% Solve for N that satisfies both thrust and torque at measured Umotor, Imotor
% Torque from motor electrical model: M = 9.55*(Umotor - Im*Rm)*Im / (KV*Um0)

P_elec_per_rotor = Umotor_h * Imotor_h;               % [W]

% Actuator-disk induced power per rotor:
%   P_induced = T^(3/2) / sqrt(2*rho*A_disk)
% Total shaft power = P_induced / FM
% At hover: T = m*g/4
% → P_shaft / FM = P_elec_per_rotor * η_motor

eta_motor = 0.88;
P_shaft = P_elec_per_rotor * eta_motor;                % [W]

% Back-calculate mass via actuator-disk:
%   P_shaft = (m*g/4)^(3/2) / (FM * sqrt(2*rho*A_disk))
%   → m = [P_shaft * FM * sqrt(2*rho*pi*Dp^2/4)]^(2/3) * 4/g


FM_assumed = 0.60;
A_disk = pi/4 * Dp^2;
m_exp = ( P_shaft * FM_assumed * sqrt(2*rho_exp*A_disk) )^(2/3) * 4 / g;

% Calibrated hover RPM from thrust
T_h   = m_exp * g / nr;
N_h   = 60 * sqrt(T_h / (Ct * rho_exp * Dp^4));

% Effective KV from back-EMF model: N/KV = Umotor - Im*Rm
KV_eff = N_h / (Umotor_h - Imotor_h * Rm);

% Back-calculate Cm_eff from hover shaft power and RPM
%   Torque = P_shaft / omega   (omega = 2*pi*N/60 [rad/s])
%   Cm = Torque / (rho * (N/60)^2 * Dp^5)

omega_h  = 2*pi*N_h/60;                          % hover angular speed [rad/s]
Q_h      = P_shaft / omega_h;                     % hover torque per rotor [Nm]
Cm_eff   = Q_h / (rho_exp * (N_h/60)^2 * Dp^5);  % calibrated torque coefficient

% Figure of merit: P_ideal_actuator_disk / P_shaft
P_mech_h  = Cm_eff * rho_exp * (N_h/60)^3 * Dp^5 * 2*pi;
P_ideal_h = T_h^1.5 / sqrt(2 * rho_exp * A_disk);
FM_exp    = P_ideal_h / P_mech_h;

fprintf('=== Calibrated Parameters ===\n');
fprintf('  m_MLX          : %.3f kg  (model)\n',  m_mlx);
fprintf('  m_exp          : %.3f kg  (from hover power + actuator disk)\n', m_exp);
fprintf('  KV_MLX         : %d RPM/V  (motor nameplate)\n', KV0_mlx);
fprintf('  KV_eff         : %.0f RPM/V  (calibrated from hover log)\n', KV_eff);
fprintf('  N_hover        : %.0f RPM\n', N_h);
fprintf('  Umotor_hover   : %.2f V\n',  Umotor_h);
fprintf('  Imotor_hover   : %.2f A\n',  Imotor_h);
fprintf('  Cm_BEM_formula : %.4f  (blade-element — 24x overestimate)\n', Cm);
fprintf('  Cm_eff         : %.4f  (back-calculated from hover shaft power)\n', Cm_eff);
fprintf('  Q_hover/rotor  : %.4f Nm\n', Q_h);
fprintf('  FM_exp         : %.3f  (propeller figure of merit)\n', FM_exp);
fprintf('  rho_exp        : %.4f kg/m^3\n\n', rho_exp);

% Use calibrated values for the rest
m_total = 0.847;          % known mass: drone + all electronics [kg]
G       = m_total * g;
KV0     = KV_eff;         % calibrated KV
Ub      = Ub_exp;         % measured battery voltage

%% =========================================================================
%  3. LOAD CFD DATA
%% =========================================================================

AoA_vals  = [0, 10, 20, 30, 40];
Tilt_vals = [20, 40, 60];
nA = numel(AoA_vals);   nT = numel(Tilt_vals);

Fy_data = zeros(nA, nT);
Fz_data = zeros(nA, nT);
Vy_data = zeros(nA, nT);

for i = 1:nA
    for j = 1:nT
        f   = fullfile(cfd_dir, sprintf('TQCP_AoA_%d_Tilt_%d_deg.xlsx', ...
                                         AoA_vals(i), Tilt_vals(j)));
        raw = readcell(f, 'Sheet', 'Summary');
        Vy_data(i,j) = raw{6,5};
        Fy_data(i,j) = raw{8,5};
        Fz_data(i,j) = raw{9,5};
    end
end
V_wind = 15;

%  4. INTERPOLATED AERODYNAMIC MAPS


AoA_fine  = linspace(0, 40, 400);
Tilt_fine = linspace(20, 60, 400);
[AoA_g, Tilt_g] = meshgrid(AoA_fine, Tilt_fine);
[AoA_m, Tilt_m] = meshgrid(AoA_vals, Tilt_vals);

% 'makima' (Modified Akima) avoids the spline's tendency to overshoot
% between sparse, non-monotone data points (e.g. Fz swings at Tilt=40°).
Fy_map = interp2(AoA_m, Tilt_m, Fy_data', AoA_g, Tilt_g, 'makima');
Fz_map = interp2(AoA_m, Tilt_m, Fz_data', AoA_g, Tilt_g, 'makima');
LD_map = abs(Fz_map) ./ (abs(Fy_map) + 1e-9);

%  5. FORCE BALANCE + POWER MODEL

AoA_r  = AoA_g * pi/180;
Tilt_r = Tilt_g * pi/180;

T_req  = (G - Fz_map) ./ (nr .* cos(AoA_r + Tilt_r));

T_req(cos(AoA_r + Tilt_r) <= 0 | T_req <= 0) = NaN;

N_req  = 60 .* sqrt(T_req ./ (Ct * rho_exp * Dp^4));

M_req   = Cm_eff .* rho_exp .* (N_req/60).^2 .* Dp^5;
Im_req  = M_req .* KV0.*Um0 ./ (9.55*(Um0 - Im0*Rm)) + Im0;
Um_req  = Im_req.*Rm + ((Um0 - Im0*Rm)/(KV0*Um0)) .* N_req;
sigma   = (Um_req + Im_req.*Re) ./ Ub;

% sigma > 1 means the required motor
% voltage exceeds battery voltage — drone cannot maintain hover there.

sigma(sigma > 1) = NaN;
Ie      = sigma .* Im_req;
Ib_total    = nr .* Ie + Iother;
P_total     = Ub .* Ib_total;
T_endurance = (Cb - Cmin) ./ Ib_total .* (60/1000);


%  6. OPTIMAL PITCH


fprintf('=== Optimal Pitch (calibrated model) ===\n');
fprintf('%-7s %-18s %-18s %-18s %-12s %-10s\n', ...
    'Tilt°','AoA*(max endur)','AoA*(min power)','AoA*(max L/D)','Endur[min]','Pwr[W]');

clrs = lines(nT);
opt  = struct();

for j = 1:nT
    [~,ri] = min(abs(Tilt_fine - Tilt_vals(j)));
    end_v  = T_endurance(ri,:);
    pwr_v  = P_total(ri,:);
    ld_v   = LD_map(ri,:);

    [maxE,iE] = max(end_v);
    [minP,iP] = min(pwr_v);
    [maxL,iL] = max(ld_v);

    opt(j).tilt   = Tilt_vals(j);
    opt(j).AoA_E  = AoA_fine(iE);
    opt(j).AoA_P  = AoA_fine(iP);
    opt(j).AoA_L  = AoA_fine(iL);
    opt(j).maxEnd = maxE;
    opt(j).minPwr = minP;
    opt(j).maxLD  = maxL;
    opt(j).row    = ri;

    fprintf('%-7d %-18.1f %-18.1f %-18.1f %-12.2f %-10.1f\n', ...
        Tilt_vals(j), opt(j).AoA_E, opt(j).AoA_P, opt(j).AoA_L, ...
        opt(j).maxEnd, opt(j).minPwr);
end

[maxEnd_g,iEg] = max(T_endurance(:));  [rg,cg] = ind2sub(size(T_endurance),iEg);
[minPwr_g,iPg] = min(P_total(:));      [rp,cp] = ind2sub(size(P_total),iPg);
AoA_E_g = AoA_fine(cg); Tilt_E_g = Tilt_fine(rg);
AoA_P_g = AoA_fine(cp); Tilt_P_g = Tilt_fine(rp);

fprintf('\nGlobal opt (max endurance) : AoA=%.1f°  Tilt=%.1f°  End=%.1f min\n', ...
    AoA_E_g, Tilt_E_g, maxEnd_g);
fprintf('Global opt (min power)     : AoA=%.1f°  Tilt=%.1f°  Pwr=%.1f W\n\n', ...
    AoA_P_g, Tilt_P_g, minPwr_g);


%  7. FIGURE 1 — EXPERIMENTAL TIME-SERIES


fig_ts = figure('Name','Flight Log Time-Series','Position',[40 40 1380 780],'Color','white');
flight_clr = {[0.18 0.52 0.90], [0.95 0.50 0.08]};  % blue / orange

rows = 4; cols = 2;
sp_map = {@(k) subplot(rows,cols,k)};
vars   = {'pitch_deg','speed_h','power','current','voltage','sigma','discharged_mah','baro_alt_m'};
ylbls  = {'Pitch [deg]','Horiz. Speed [m/s]','Power [W]','Current [A]', ...
          'Voltage [V]','Throttle \sigma [-]','Discharged [mAh]','Alt [m]'};
ttls   = {'Body Pitch Angle','Horizontal Speed','Electrical Power','Battery Current', ...
          'Battery Voltage','Mean Motor Throttle','Capacity Discharged','Barometric Altitude'};

for sp = 1:8
    ax = subplot(rows, cols, sp);
    hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    set(ax,'FontSize',8,'Color','white','XColor','k','YColor','k');
    for k = 1:nF
        t   = F{k}.time_s;
        val = F{k}.(vars{sp});
        plot(ax, t, val, 'Color', flight_clr{k}, 'LineWidth', 1.4, ...
             'DisplayName', flight_names{k});
    end
    xlabel(ax,'Time [s]','FontSize',8);
    ylabel(ax, ylbls{sp},'FontSize',8);
    title(ax, ttls{sp},'FontSize',9,'FontWeight','bold');
    if sp == 1, legend(ax,'Location','best','FontSize',8); end
end
sgtitle('Manual Flight Logs — Sensor Data','FontSize',13,'FontWeight','bold','Color','k');
arrayfun(@(a) set(a.Title,'Color','k'), findall(fig_ts,'type','axes'));


%  8. FIGURE 2 — MODEL + EXPERIMENT COMPARISON  (per tilt angle)


fig_comp = figure('Name','CFD Model vs Experiment','Position',[40 40 1380 860],'Color','white');

% ---- Row 1: Power vs AoA ----
for j = 1:nT
    ri  = opt(j).row;
    lbl = sprintf('Tilt=%d° (model)',Tilt_vals(j));
    c   = clrs(j,:);

    subplot(3,3,1); hold on; grid on; box on;
    plot(AoA_fine, P_total(ri,:), 'Color',c,'LineWidth',2,'DisplayName',lbl);

    subplot(3,3,2); hold on; grid on; box on;
    plot(AoA_fine, T_endurance(ri,:), 'Color',c,'LineWidth',2,'DisplayName',lbl);
    plot(opt(j).AoA_E, opt(j).maxEnd, '^','Color',c,'MarkerSize',9,'LineWidth',2,'HandleVisibility','off');

    subplot(3,3,3); hold on; grid on; box on;
    plot(AoA_fine, sigma(ri,:), 'Color',c,'LineWidth',2,'DisplayName',lbl);
end

% Overlay experimental hover point on each subplot
ax1 = subplot(3,3,1); hold on;
errorbar(ax1, pitch_hov, P_hov_exp, std(hov_P_vec), ...
    'ko','MarkerSize',9,'LineWidth',2,'CapSize',8,'DisplayName','Exp. hover (mean±1σ)');
xlabel(ax1,'AoA [deg]'); ylabel(ax1,'Power [W]'); title(ax1,'Total Power vs AoA');
legend(ax1,'Location','best','FontSize',7);

ax2 = subplot(3,3,2); hold on;
% Estimated experimental endurance
end_exp_mean = mean(dur_vec ./ mah_vec * (Cb-Cmin)) / 60;
end_exp_std  = std( dur_vec ./ mah_vec * (Cb-Cmin)) / 60;
errorbar(ax2, pitch_hov, end_exp_mean, end_exp_std, ...
    'ko','MarkerSize',9,'LineWidth',2,'CapSize',8,'DisplayName','Exp. est. endurance');
plot(ax2, AoA_E_g, maxEnd_g,'kp','MarkerSize',14,'LineWidth',2,'DisplayName','Global Opt.');
xlabel(ax2,'AoA [deg]'); ylabel(ax2,'Endurance [min]'); title(ax2,'Endurance vs AoA');
legend(ax2,'Location','best','FontSize',7);

ax3 = subplot(3,3,3); hold on;
yline(ax3, sigma_hov,'k--','LineWidth',2,'DisplayName','Exp. hover \sigma');
yline(ax3, 1,'r-','LineWidth',1,'DisplayName','\sigma=1');
xlabel(ax3,'AoA [deg]'); ylabel(ax3,'\sigma [-]'); title(ax3,'Throttle vs AoA');
legend(ax3,'Location','best','FontSize',7);

% ---- Row 2: Pitch distribution from flight logs ----
subplot(3,3,4); hold on; grid on; box on;
for k = 1:nF
    arm_m   = F{k}.armed;
    pt_all  = F{k}.pitch_deg(arm_m);
    histogram(pt_all, 25, 'FaceColor',flight_clr{k},'EdgeColor','none', ...
              'FaceAlpha',0.65,'Normalization','probability','DisplayName',flight_names{k});
end
for j = 1:nT
    xline(opt(j).AoA_P, '--', sprintf('Opt Tilt%d°',Tilt_vals(j)), ...
          'Color',clrs(j,:),'LineWidth',1.8,'LabelOrientation','horizontal');
end
xlabel('Body Pitch [deg]'); ylabel('Probability'); title('Observed Pitch Distribution');
legend('Location','best','FontSize',7);

subplot(3,3,5); hold on; grid on; box on;
for k = 1:nF
    arm_m = F{k}.armed;
    sp_k  = F{k}.speed_h(arm_m);
    pt_k  = F{k}.pitch_deg(arm_m);
    pw_k  = F{k}.power(arm_m);
    scatter(pt_k, sp_k, 12, pw_k, 'filled','MarkerFaceAlpha',0.6, ...
            'DisplayName', flight_names{k});
end
cb_h = colorbar; cb_h.Label.String = 'Power [W]';
xlabel('Pitch [deg]'); ylabel('Speed [m/s]'); title('Pitch vs Speed (coloured by Power)');
legend('Location','best','FontSize',7);

subplot(3,3,6); hold on; grid on; box on;
for k = 1:nF
    arm_m = F{k}.armed;
    pt_k  = F{k}.pitch_deg(arm_m);
    pw_k  = F{k}.power(arm_m);
    sg_k  = F{k}.sigma(arm_m);
    scatter(pt_k, pw_k, 12, sg_k, 'filled','MarkerFaceAlpha',0.6, ...
            'DisplayName', flight_names{k});
end
cb_h2 = colorbar; cb_h2.Label.String = '\sigma [-]';
xlabel('Pitch [deg]'); ylabel('Power [W]'); title('Power vs Pitch (coloured by \sigma)');
legend('Location','best','FontSize',7);

% ---- Row 3: Endurance, Thrust, L/D ----
for j = 1:nT
    ri = opt(j).row;
    c  = clrs(j,:);
    subplot(3,3,7); hold on; grid on; box on;
    plot(AoA_fine, T_req(ri,:), 'Color',c,'LineWidth',2,'DisplayName',sprintf('Tilt=%d°',Tilt_vals(j)));
    subplot(3,3,8); hold on; grid on; box on;
    plot(AoA_fine, LD_map(ri,:),'Color',c,'LineWidth',2,'DisplayName',sprintf('Tilt=%d°',Tilt_vals(j)));
    subplot(3,3,9); hold on; grid on; box on;
    plot(AoA_fine, N_req(ri,:)/1000,'Color',c,'LineWidth',2,'DisplayName',sprintf('Tilt=%d°',Tilt_vals(j)));
end
subplot(3,3,7);
xlabel('AoA [deg]'); ylabel('T/rotor [N]'); title('Required Thrust / Rotor');
legend('Location','best','FontSize',7);
subplot(3,3,8);
xlabel('AoA [deg]'); ylabel('|Fz|/|Fy|'); title('Lift-to-Drag Ratio');
legend('Location','best','FontSize',7);
subplot(3,3,9);
xlabel('AoA [deg]'); ylabel('N [kRPM]'); title('Required RPM');
legend('Location','best','FontSize',7);

set(findall(fig_comp,'type','axes'),'Color','white','XColor','k','YColor','k','ZColor','k');
sgtitle('CFD Model vs Experimental Data — Optimal Pitch Analysis', ...
    'FontSize',13,'FontWeight','bold','Color','k');
arrayfun(@(a) set(a.Title,'Color','k'), findall(fig_comp,'type','axes'));


%  9. FIGURE 3 — SCATTER: Experimental Pitch vs Power/Speed
%     with model prediction bands overlaid


fig_scat = figure('Name','Pitch–Power Scatter with Model','Position',[40 40 1000 480],'Color','white');

subplot(1,2,1); hold on; grid on; box on;
for k = 1:nF
    arm_m = F{k}.armed;
    scatter(F{k}.pitch_deg(arm_m), F{k}.power(arm_m), 14, ...
            F{k}.speed_h(arm_m),'filled','MarkerFaceAlpha',0.5,'DisplayName',flight_names{k});
end
% Model curves
for j = 1:nT
    ri = opt(j).row;
    plot(AoA_fine, P_total(ri,:),'Color',clrs(j,:),'LineWidth',2.5, ...
         'DisplayName',sprintf('Model Tilt=%d°',Tilt_vals(j)));
    xline(opt(j).AoA_P,'--','Color',clrs(j,:),'LineWidth',1.5,'HandleVisibility','off');
end
xline(pitch_hov,'k--','LineWidth',1.5,'DisplayName','Exp. hover pitch');
colorbar('TickLabels',{}); title(colorbar,'Speed [m/s]');
xlabel('Pitch AoA [deg]'); ylabel('Power [W]');
title('Pitch vs Power  (scatter = exp, lines = model)');
legend('Location','northeast','FontSize',7);

subplot(1,2,2); hold on; grid on; box on;
for k = 1:nF
    arm_m = F{k}.armed;
    scatter(F{k}.pitch_deg(arm_m), F{k}.sigma(arm_m), 14, ...
            F{k}.power(arm_m),'filled','MarkerFaceAlpha',0.5,'DisplayName',flight_names{k});
end
for j = 1:nT
    ri = opt(j).row;
    plot(AoA_fine, sigma(ri,:),'Color',clrs(j,:),'LineWidth',2.5, ...
         'DisplayName',sprintf('Model Tilt=%d°',Tilt_vals(j)));
end
yline(sigma_hov,'k--','LineWidth',1.5,'DisplayName','Exp. hover \sigma');
colorbar('TickLabels',{}); title(colorbar,'Power [W]');
xlabel('Pitch AoA [deg]'); ylabel('Throttle \sigma [-]');
title('Pitch vs Throttle  (scatter = exp, lines = model)');
legend('Location','northeast','FontSize',7);

set(findall(fig_scat,'type','axes'),'Color','white','XColor','k','YColor','k');
sgtitle('Experimental Data vs CFD-Model Predictions','FontSize',12,'FontWeight','bold','Color','k');
arrayfun(@(a) set(a.Title,'Color','k'), findall(fig_scat,'type','axes'));


%  10. FIGURE 4 — 3D QUADCOPTER VISUALISATION

arm_len = 0.135; stalk_l = 0.038; rot_r = 0.034;
bw = 0.052; bh = 0.016;
arm_phi = [45, 135, 225, 315] * pi/180;
theta_c = linspace(0, 2*pi, 80);
Ry = @(a) [cos(a) 0 -sin(a); 0 1 0; sin(a) 0 cos(a)];

C_body  = [0.14 0.14 0.16]; C_arm = [0.22 0.22 0.25];
C_motor = [0.35 0.35 0.38]; C_thrust = [0.95 0.20 0.05];
C_wind  = [0.08 0.44 0.84]; C_ground = [0.82 0.86 0.90];
C_rotor = [0.20 0.55 0.92; 0.22 0.78 0.38; 0.95 0.52 0.08];

fig3D = figure('Name','3D Quadcopter — Calibrated Optimal Pitch', ...
               'Position',[40 40 1500 560],'Color','white');

for j = 1:nT
    ax = subplot(1,3,j);
    hold(ax,'on'); axis(ax,'equal');
    set(ax,'Projection','perspective','Color','white', ...
           'GridColor',[0.65 0.68 0.72],'GridAlpha',0.6,'Box','off','FontSize',8, ...
           'XColor','k','YColor','k','ZColor','k');
    grid(ax,'on'); view(ax,-28,24);
    set(ax,'XLim',[-0.30 0.36],'YLim',[-0.30 0.30],'ZLim',[-0.14 0.34]);
    xlabel(ax,'X (forward)','FontSize',8);
    ylabel(ax,'Y (lateral)','FontSize',8);
    zlabel(ax,'Z (up)','FontSize',8);

    tilt_deg = Tilt_vals(j);  aoa_deg = opt(j).AoA_P;
    tilt_rad = tilt_deg*pi/180; aoa_rad = aoa_deg*pi/180;
    R = Ry(-aoa_rad);
    rc = C_rotor(j,:); re = rc*0.55;

    stalk_dir = [sin(tilt_rad);  0;  cos(tilt_rad)];
    v1 = [cos(tilt_rad); 0; -sin(tilt_rad)];
    v2 = [0; 1; 0];

    % Ground
    [gxg,gyg] = meshgrid(linspace(-0.28,0.34,5),linspace(-0.28,0.28,5));
    surf(ax,gxg,gyg,-0.13*ones(size(gxg)),'FaceColor',C_ground,'FaceAlpha',0.55, ...
         'EdgeColor',[0.65 0.70 0.75],'EdgeAlpha',0.5,'LineWidth',0.6);

    % Body box (per-face shading)
    bverts_b = [bw*[-1 1 1 -1 -1 1 1 -1]; bw*[-1 -1 1 1 -1 -1 1 1]; bh*[-1 -1 -1 -1 1 1 1 1]];
    bfaces    = [1 2 3 4; 5 6 7 8; 1 2 6 5; 3 4 8 7; 2 3 7 6; 1 4 8 5];
    bfc = [C_body*0.70; C_body*1.25; C_body*1.10; C_body*0.85; C_body*0.95; C_body*0.95];
    bverts_w = (R*bverts_b)';
    for f = 1:6
        patch(ax,'Vertices',bverts_w,'Faces',bfaces(f,:), ...
              'FaceColor',min(bfc(f,:),1),'FaceAlpha',0.97, ...
              'EdgeColor',[0.40 0.42 0.45],'LineWidth',0.9);
    end
    nose_b = R*[bw*0.6; 0; bh*1.05];
    plot3(ax,nose_b(1),nose_b(2),nose_b(3),'o','MarkerSize',5, ...
          'MarkerFaceColor',[0.98 0.35 0.10],'MarkerEdgeColor','none');

    % Arms + motors + rotors
    for k = 1:4
        ab   = arm_len*[cos(arm_phi(k)); sin(arm_phi(k)); 0];
        mt_b = ab + stalk_l*stalk_dir;
        ab_w = R*ab; mt_w = R*mt_b;

        plot3(ax,[0 ab_w(1)],[0 ab_w(2)],[0 ab_w(3)],'Color',C_arm,'LineWidth',5);
        plot3(ax,[ab_w(1) mt_w(1)],[ab_w(2) mt_w(2)],[ab_w(3) mt_w(3)],'Color',rc,'LineWidth',5);
        plot3(ax,ab_w(1),ab_w(2),ab_w(3),'o','MarkerSize',9, ...
              'MarkerFaceColor',C_motor,'MarkerEdgeColor','none');

        circ_b = mt_b + rot_r*(v1*cos(theta_c) + v2*sin(theta_c));
        circ_w = R*circ_b;
        fill3(ax,circ_w(1,:),circ_w(2,:),circ_w(3,:),rc,'FaceAlpha',0.48,'EdgeColor',re,'LineWidth',1.8);

        for bang = [0, pi/2]
            p1b = mt_b+rot_r*0.92*(cos(bang)*v1+sin(bang)*v2);
            p2b = mt_b-rot_r*0.92*(cos(bang)*v1+sin(bang)*v2);
            pw1=R*p1b; pw2=R*p2b;
            plot3(ax,[pw1(1) pw2(1)],[pw1(2) pw2(2)],[pw1(3) pw2(3)],'Color',re,'LineWidth',2.5);
        end
        hub_b = mt_b+(rot_r*0.16)*(v1*cos(theta_c)+v2*sin(theta_c));
        hub_w = R*hub_b;
        fill3(ax,hub_w(1,:),hub_w(2,:),hub_w(3,:),C_motor,'FaceAlpha',1,'EdgeColor','none');

        thr_w = R*stalk_dir;
        quiver3(ax,mt_w(1),mt_w(2),mt_w(3),thr_w(1)*0.085,thr_w(2)*0.085,thr_w(3)*0.085, ...
                0,'Color',C_thrust,'LineWidth',2.8,'MaxHeadSize',0.75,'AutoScale','off');
    end

    % Wind arrow (from right, blowing left = -X)
    quiver3(ax,0.30,0,0.06,-0.16,0,0,0,'Color',C_wind,'LineWidth',3.2, ...
            'MaxHeadSize',0.55,'AutoScale','off');
    text(ax,0.32,0,0.09,sprintf('V_{wind}\n%.0f m/s',V_wind), ...
         'FontSize',8.5,'Color',C_wind,'FontWeight','bold', ...
         'HorizontalAlignment','center','VerticalAlignment','bottom');

    % AoA arc (nose pitches down = -Z from horizontal)
    arc_r2 = 0.21;
    if aoa_deg > 0.5
        plot3(ax,[0 arc_r2*1.08],[0 0],[0 0],'Color',[0.62 0.62 0.65],'LineStyle','--','LineWidth',1.1);
        arc_t2 = linspace(0,-aoa_rad,40);
        plot3(ax,arc_r2*cos(arc_t2),zeros(1,40),arc_r2*sin(arc_t2), ...
              'Color',[0.75 0.18 0.80],'LineWidth',2.2);
        at = [-aoa_rad+0.001, -aoa_rad];
        quiver3(ax,arc_r2*cos(at(1)),0,arc_r2*sin(at(1)), ...
                arc_r2*(cos(at(2))-cos(at(1))),0,arc_r2*(sin(at(2))-sin(at(1))),0, ...
                'Color',[0.75 0.18 0.80],'LineWidth',2.2,'MaxHeadSize',2,'AutoScale','off');
        mid2 = round(numel(arc_t2)*0.55);
        text(ax,arc_r2*cos(arc_t2(mid2))-0.005,0.04,arc_r2*sin(arc_t2(mid2)), ...
             sprintf('\\theta*=%.0f°',aoa_deg),'FontSize',9,'Color',[0.75 0.18 0.80], ...
             'FontWeight','bold','HorizontalAlignment','right');
    end

    % Tilt arc
    ab0b = arm_len*[cos(arm_phi(1)); sin(arm_phi(1)); 0];
    arcT = linspace(0,tilt_rad,35);  ar_r = stalk_l*0.85;
    tilt_arc_b = ab0b + ar_r*[sin(arcT); zeros(1,35); cos(arcT)];
    tilt_arc_w = R*tilt_arc_b;
    plot3(ax,tilt_arc_w(1,:),tilt_arc_w(2,:),tilt_arc_w(3,:),'Color',[0.50 0.50 0.53],'LineWidth',1.8);
    vert_b = ab0b + ar_r*[zeros(1,20); zeros(1,20); linspace(0,1,20)];
    vert_w = R*vert_b;
    plot3(ax,vert_w(1,:),vert_w(2,:),vert_w(3,:),'Color',[0.65 0.65 0.68],'LineStyle',':','LineWidth',1.2);
    mid_t = round(numel(arcT)*0.6);
    tlbl_b = ab0b+(ar_r+0.022)*[sin(arcT(mid_t)); 0.03; cos(arcT(mid_t))];
    tlbl_w = R*tlbl_b;
    text(ax,tlbl_w(1),tlbl_w(2),tlbl_w(3),sprintf('\\alpha=%d°',tilt_deg), ...
         'FontSize',8,'Color','k','FontWeight','bold');

    % Experimental hover pitch indicator
    aoa_hov_r = pitch_hov*pi/180;
    hov_arc_t = linspace(0,-aoa_hov_r,30);
    plot3(ax,arc_r2*cos(hov_arc_t),zeros(1,30)*0,arc_r2*sin(hov_arc_t), ...
          'Color',[0.20 0.65 0.30],'LineWidth',1.8,'LineStyle','--');
    title(ax,{sprintf('\\bfRotor Tilt \\alpha = %d°',tilt_deg), ...
              sprintf('Opt AoA \\theta* = %.1f°   (exp hover = %.1f°)', aoa_deg, pitch_hov), ...
              sprintf('P_{min}=%.0f W   T_{end}=%.1f min', ...
                      opt(j).minPwr, opt(j).maxEnd)}, ...
         'FontSize',9,'Interpreter','tex');

    camlight(ax,'headlight'); material(ax,'dull'); lighting(ax,'gouraud');
end

annotation('textbox',[0.17 0.01 0.66 0.04], ...
    'String',['{\bf Red} = rotor thrust   |   {\bf Blue} = headwind   |   ' ...
              '{\bfPurple arc} = optimal pitch \theta*   |   ' ...
              '{\bf Green dashed} = exp. hover pitch'], ...
    'EdgeColor','none','HorizontalAlignment','center', ...
    'FontSize',9,'Interpreter','tex','BackgroundColor','white');

sgtitle('Tilt-Rotor Quadcopter — Optimal Pitch','FontSize',12,'FontWeight','bold','Color','k');
arrayfun(@(a) set(a.Title,'Color','k'), findall(fig3D,'type','axes'));


%  11. FIGURE 5 — 3D OPTIMISATION SURFACES


fig_surf = figure('Name','Optimisation Surfaces','Position',[40 40 1380 420],'Color','white');

subplot(1,3,1);
surf(AoA_g,Tilt_g,LD_map,'EdgeColor','none'); colorbar; view(45,30);
title('L/D Ratio'); xlabel('AoA [°]'); ylabel('Tilt [°]'); zlabel('L/D');

subplot(1,3,2);
surf(AoA_g,Tilt_g,P_total,'EdgeColor','none'); colorbar; view(45,30);
hold on;
plot3(AoA_P_g,Tilt_P_g,minPwr_g,'r*','MarkerSize',14,'LineWidth',2,'DisplayName','Min Power');
legend('Location','northeast');
title('Total Power [W]'); xlabel('AoA [°]'); ylabel('Tilt [°]'); zlabel('Power [W]');

subplot(1,3,3);
surf(AoA_g,Tilt_g,T_endurance,'EdgeColor','none'); colorbar; view(45,30);
hold on;
plot3(AoA_E_g,Tilt_E_g,maxEnd_g,'r*','MarkerSize',14,'LineWidth',2,'DisplayName','Max Endurance');
legend('Location','northeast');
title('Endurance [min]'); xlabel('AoA [°]'); ylabel('Tilt [°]'); zlabel('Endurance [min]');

set(findall(fig_surf,'type','axes'),'Color','white','XColor','k','YColor','k','ZColor','k');
sgtitle('Optimisation Surfaces (AoA × Tilt)','FontSize',12,'FontWeight','bold','Color','k');
arrayfun(@(a) set(a.Title,'Color','k'), findall(fig_surf,'type','axes'));

fprintf('\nDone — 5 base figures generated.\n');

%% =========================================================================
%  12. DIFFERENTIAL TILT CONFIGURATIONS — FORCE MODEL
%
%  Physical setup (side-view geometry, tilt measured from vertical / Z-up):
%    • Front rotors (arms at ±45°): tilt = α_front
%    • Rear  rotors (arms at ±135°): tilt = α_rear  <  α_front
%      ("looking up" → smaller tilt from vertical → thrust more vertical)
%
%  Config 20_10 : α_front=20°, α_rear=10°, Δα=10°  [best battery endurance base]
%  Config 40_15 : α_front=40°, α_rear=25°, Δα=15°
%
%  With equal thrust per rotor (T_f = T_r = T), the sum-to-product identity gives:
%    cos(AoA+α_f) + cos(AoA+α_r) = 2·cos(AoA+α_avg)·cos(Δα/2)
%  → T_req_diff = (G − Fz) / [nr · cos(AoA+α_avg) · cos(Δα/2)]
%    i.e. the same structure as uniform tilt at α_avg with penalty 1/cos(Δα/2).
%  Aerodynamic body forces (Fy, Fz) are interpolated at tilt = α_avg.
%  Note: α_avg=15° for 20_10 is slightly below the CFD data range (20–60°);
%        makima extrapolation is used — treat results as indicative.
%% =========================================================================

fprintf('\n=== Differential Tilt Configurations ===\n');

diff_cfg(1).short  = '20_10';
diff_cfg(1).tilt_f = 20;   % front rotor tilt [deg]
diff_cfg(1).tilt_r = 10;   % rear  rotor tilt [deg]  (looking up 10° more)

diff_cfg(2).short  = '40_15';
diff_cfg(2).tilt_f = 40;
diff_cfg(2).tilt_r = 15;   % rear rotor tilt [deg]  (αR=15°, "looking up" 25° more than front)

nD = numel(diff_cfg);

for d = 1:nD
    tilt_f_d   = diff_cfg(d).tilt_f;
    tilt_r_d   = diff_cfg(d).tilt_r;
    tilt_avg_d = (tilt_f_d + tilt_r_d) / 2;       % [deg]
    Dalpha_d   = abs(tilt_f_d - tilt_r_d);         % [deg] total differential magnitude

    diff_cfg(d).tilt_avg = tilt_avg_d;
    diff_cfg(d).Dalpha   = Dalpha_d;

    tilt_avg_r_d = tilt_avg_d * pi/180;
    Dalpha_half_r = (Dalpha_d/2) * pi/180;        % half-angle for cos penalty

    % Aerodynamic forces at α_avg across the AoA sweep
    % interp2 with 'makima' extrapolates below Tilt=20° for the 20_10 config
    Fy_d = interp2(AoA_m, Tilt_m, Fy_data', ...
                   AoA_fine, tilt_avg_d*ones(size(AoA_fine)), 'makima');
    Fz_d = interp2(AoA_m, Tilt_m, Fz_data', ...
                   AoA_fine, tilt_avg_d*ones(size(AoA_fine)), 'makima');

    AoA_r_v = AoA_fine * pi/180;

    % Required thrust per rotor — differential penalty factor 1/cos(Δα/2)
    T_req_d = (G - Fz_d) ./ (nr .* cos(AoA_r_v + tilt_avg_r_d) .* cos(Dalpha_half_r));
    T_req_d(cos(AoA_r_v + tilt_avg_r_d) <= 0 | T_req_d <= 0) = NaN;

    % Motor / ESC / battery model (identical to uniform case)
    N_req_d  = 60 .* sqrt(T_req_d ./ (Ct * rho_exp * Dp^4));
    M_req_d  = Cm_eff .* rho_exp .* (N_req_d/60).^2 .* Dp^5;
    Im_req_d = M_req_d .* KV0.*Um0 ./ (9.55*(Um0 - Im0*Rm)) + Im0;
    Um_req_d = Im_req_d.*Rm + ((Um0 - Im0*Rm)/(KV0*Um0)) .* N_req_d;
    sigma_d  = (Um_req_d + Im_req_d.*Re) ./ Ub;
    sigma_d(sigma_d > 1) = NaN;

    Ie_d       = sigma_d .* Im_req_d;
    Ib_tot_d   = nr .* Ie_d + Iother;
    P_tot_d    = Ub .* Ib_tot_d;
    T_end_d    = (Cb - Cmin) ./ Ib_tot_d .* (60/1000);

    [maxE_d, iE_d] = max(T_end_d);
    [minP_d, iP_d] = min(P_tot_d);

    % Store results
    diff_cfg(d).T_req   = T_req_d;
    diff_cfg(d).N_req   = N_req_d;
    diff_cfg(d).sigma   = sigma_d;
    diff_cfg(d).P_total = P_tot_d;
    diff_cfg(d).T_end   = T_end_d;
    diff_cfg(d).maxEnd  = maxE_d;
    diff_cfg(d).minPwr  = minP_d;
    diff_cfg(d).AoA_E   = AoA_fine(iE_d);
    diff_cfg(d).AoA_P   = AoA_fine(iP_d);
    diff_cfg(d).penalty = 1/cos(Dalpha_half_r);

    fprintf('Config %s  (front=%d°, rear=%d°, avg=%.1f°, Δα=%d°)\n', ...
            diff_cfg(d).short, tilt_f_d, tilt_r_d, tilt_avg_d, Dalpha_d);
    fprintf('  Thrust penalty 1/cos(Δα/2) = 1/cos(%.1f°) = %.4f\n', ...
            Dalpha_d/2, diff_cfg(d).penalty);
    fprintf('  Opt AoA (max endurance) : %.1f°   → Endurance : %.2f min\n', ...
            diff_cfg(d).AoA_E, maxE_d);
    fprintf('  Opt AoA (min power)     : %.1f°   → Power     : %.1f W\n\n', ...
            diff_cfg(d).AoA_P, minP_d);
end

% Full comparison table
fprintf('%-22s %-12s %-13s %-12s %-12s\n', ...
    'Configuration','α_avg [°]','AoA*(endur)°','End [min]','Pwr_min [W]');
fprintf('%s\n', repmat('-',1,71));
for j = 1:nT
    fprintf('%-22s %-12d %-13.1f %-12.2f %-12.1f\n', ...
        sprintf('Uniform %d°', Tilt_vals(j)), Tilt_vals(j), ...
        opt(j).AoA_E, opt(j).maxEnd, opt(j).minPwr);
end
for d = 1:nD
    fprintf('%-22s %-12.1f %-13.1f %-12.2f %-12.1f\n', ...
        diff_cfg(d).short, diff_cfg(d).tilt_avg, ...
        diff_cfg(d).AoA_E, diff_cfg(d).maxEnd, diff_cfg(d).minPwr);
end
fprintf('\n');

%% =========================================================================
%  13. FIGURE 6 — DIFFERENTIAL vs UNIFORM TILT  (all configs overlaid)
%% =========================================================================

% Color scheme: uniform tilts keep 'lines' colors; diff configs in warm/deep tones
clr_diff = {[0.85 0.18 0.10], [0.55 0.08 0.72]};   % red for 20_10, purple for 40_15

fig_diff = figure('Name','Diff vs Uniform Tilt — All Configs', ...
                  'Position',[40 40 1380 720],'Color','white');

% --- (1) Power vs AoA ---
ax_p = subplot(2,3,1); hold on; grid on; box on;
for j = 1:nT
    ri = opt(j).row;
    plot(AoA_fine, P_total(ri,:), '-','Color',clrs(j,:),'LineWidth',2, ...
         'DisplayName',sprintf('Uniform %d°',Tilt_vals(j)));
end
for d = 1:nD
    plot(AoA_fine, diff_cfg(d).P_total, '--','Color',clr_diff{d},'LineWidth',2.5, ...
         'DisplayName',diff_cfg(d).short);
end
xline(pitch_hov,'k:','LineWidth',1.5,'HandleVisibility','off');
errorbar(pitch_hov, P_hov_exp, std(hov_P_vec),'ko','MarkerSize',7,'LineWidth',1.8, ...
         'CapSize',6,'DisplayName','Exp hover');
xlabel('AoA [deg]'); ylabel('Power [W]');
title('Total Power vs AoA');
legend('Location','best','FontSize',7);

% --- (2) Endurance vs AoA ---
ax_e = subplot(2,3,2); hold on; grid on; box on;
for j = 1:nT
    ri = opt(j).row;
    plot(AoA_fine, T_endurance(ri,:), '-','Color',clrs(j,:),'LineWidth',2, ...
         'DisplayName',sprintf('Uniform %d°',Tilt_vals(j)));
    plot(opt(j).AoA_E, opt(j).maxEnd, '^','Color',clrs(j,:), ...
         'MarkerSize',9,'LineWidth',2,'HandleVisibility','off');
end
for d = 1:nD
    plot(AoA_fine, diff_cfg(d).T_end, '--','Color',clr_diff{d},'LineWidth',2.5, ...
         'DisplayName',diff_cfg(d).short);
    plot(diff_cfg(d).AoA_E, diff_cfg(d).maxEnd, '^','Color',clr_diff{d}, ...
         'MarkerSize',11,'LineWidth',2,'HandleVisibility','off');
end
xlabel('AoA [deg]'); ylabel('Endurance [min]');
title('Endurance vs AoA  (▲ = optimum)');
legend('Location','best','FontSize',7);

% --- (3) Throttle σ vs AoA ---
ax_s = subplot(2,3,3); hold on; grid on; box on;
for j = 1:nT
    ri = opt(j).row;
    plot(AoA_fine, sigma(ri,:), '-','Color',clrs(j,:),'LineWidth',2, ...
         'DisplayName',sprintf('Uniform %d°',Tilt_vals(j)));
end
for d = 1:nD
    plot(AoA_fine, diff_cfg(d).sigma, '--','Color',clr_diff{d},'LineWidth',2.5, ...
         'DisplayName',diff_cfg(d).short);
end
yline(sigma_hov,'k--','LineWidth',1.5,'DisplayName','Exp hover \sigma');
yline(1,'r-','LineWidth',1,'DisplayName','\sigma = 1 limit');
xlabel('AoA [deg]'); ylabel('\sigma [-]');
title('Throttle \sigma vs AoA');
legend('Location','best','FontSize',7);

% --- (4) Required thrust per rotor ---
ax_t = subplot(2,3,4); hold on; grid on; box on;
for j = 1:nT
    ri = opt(j).row;
    plot(AoA_fine, T_req(ri,:), '-','Color',clrs(j,:),'LineWidth',2, ...
         'DisplayName',sprintf('Uniform %d°',Tilt_vals(j)));
end
for d = 1:nD
    plot(AoA_fine, diff_cfg(d).T_req, '--','Color',clr_diff{d},'LineWidth',2.5, ...
         'DisplayName',diff_cfg(d).short);
end
xlabel('AoA [deg]'); ylabel('T/rotor [N]');
title('Required Thrust / Rotor');
legend('Location','best','FontSize',7);

% --- (5) Required RPM ---
ax_n = subplot(2,3,5); hold on; grid on; box on;
for j = 1:nT
    ri = opt(j).row;
    plot(AoA_fine, N_req(ri,:)/1000, '-','Color',clrs(j,:),'LineWidth',2, ...
         'DisplayName',sprintf('Uniform %d°',Tilt_vals(j)));
end
for d = 1:nD
    plot(AoA_fine, diff_cfg(d).N_req/1000, '--','Color',clr_diff{d},'LineWidth',2.5, ...
         'DisplayName',diff_cfg(d).short);
end
xlabel('AoA [deg]'); ylabel('N [kRPM]');
title('Required RPM');
legend('Location','best','FontSize',7);

% --- (6) Summary bar: max endurance for all configs ---
ax_b = subplot(2,3,6); hold on; grid on; box on;
bar_labels = {};
bar_end    = [];
bar_clr    = zeros(0,3);
for j = 1:nT
    bar_labels{end+1} = sprintf('Unif %d°', Tilt_vals(j));
    bar_end(end+1)    = opt(j).maxEnd;
    bar_clr(end+1,:)  = clrs(j,:);
end
for d = 1:nD
    bar_labels{end+1} = diff_cfg(d).short;
    bar_end(end+1)    = diff_cfg(d).maxEnd;
    bar_clr(end+1,:)  = clr_diff{d};
end
n_bar = numel(bar_end);
for ib = 1:n_bar
    b_h = bar(ax_b, ib, bar_end(ib), 0.6, 'FaceColor', bar_clr(ib,:), 'EdgeColor','none');
    text(ax_b, ib, bar_end(ib)+0.05, sprintf('%.2f', bar_end(ib)), ...
         'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
end
set(ax_b,'XTick',1:n_bar,'XTickLabel',bar_labels,'XTickLabelRotation',20);
ylabel('Max Endurance [min]');
title('Endurance Summary — All Configs');

set(findall(fig_diff,'type','axes'),'Color','white','XColor','k','YColor','k','ZColor','k');
sgtitle('Differential Tilt vs Uniform Tilt — Performance Overview', ...
    'FontSize',12,'FontWeight','bold','Color','k');
arrayfun(@(a) set(a.Title,'Color','k'), findall(fig_diff,'type','axes'));

%% =========================================================================
%  14. FIGURE 7 — 3D VISUALISATION OF DIFFERENTIAL TILT CONFIGS
%  Front rotors (arms k=1,4 at ±45°): ORANGE, higher tilt angle
%  Rear  rotors (arms k=2,3 at ±135°): BLUE,   lower tilt ("looking up")
%% =========================================================================

fig_diff3D = figure('Name','3D Differential Tilt','Position',[40 40 1400 620],'Color','white');

% Front: k=1 (45°), k=4 (315°)  →  cos(phi)>0, so +X arm → forward
% Rear : k=2 (135°), k=3 (225°) →  cos(phi)<0, so −X arm → backward
is_front_rotor = logical([1 0 0 1]);   % index into arm_phi(1:4)

clr_front3D = [0.95 0.52 0.10];   % orange — front
clr_rear3D  = [0.10 0.50 0.92];   % blue   — rear

for d = 1:nD
    ax = subplot(1,2,d);
    hold(ax,'on'); axis(ax,'equal');
    set(ax,'Projection','perspective','Color','white', ...
           'GridColor',[0.65 0.68 0.72],'GridAlpha',0.6,'Box','off','FontSize',8, ...
           'XColor','k','YColor','k','ZColor','k');
    grid(ax,'on'); view(ax,-28,24);
    set(ax,'XLim',[-0.30 0.36],'YLim',[-0.30 0.30],'ZLim',[-0.14 0.38]);
    xlabel(ax,'X (forward)','FontSize',8);
    ylabel(ax,'Y (lateral)','FontSize',8);
    zlabel(ax,'Z (up)','FontSize',8);

    tilt_f_r = diff_cfg(d).tilt_f * pi/180;
    tilt_r_r = diff_cfg(d).tilt_r * pi/180;
    aoa_deg  = diff_cfg(d).AoA_P;
    aoa_rad  = aoa_deg * pi/180;
    R = Ry(-aoa_rad);

    % Ground
    [gxg,gyg] = meshgrid(linspace(-0.28,0.34,5),linspace(-0.28,0.28,5));
    surf(ax,gxg,gyg,-0.13*ones(size(gxg)),'FaceColor',C_ground,'FaceAlpha',0.55, ...
         'EdgeColor',[0.65 0.70 0.75],'EdgeAlpha',0.5,'LineWidth',0.6);

    % Body box
    bverts_b = [bw*[-1 1 1 -1 -1 1 1 -1]; bw*[-1 -1 1 1 -1 -1 1 1]; bh*[-1 -1 -1 -1 1 1 1 1]];
    bfaces    = [1 2 3 4; 5 6 7 8; 1 2 6 5; 3 4 8 7; 2 3 7 6; 1 4 8 5];
    bfc = [C_body*0.70; C_body*1.25; C_body*1.10; C_body*0.85; C_body*0.95; C_body*0.95];
    bverts_w = (R*bverts_b)';
    for f = 1:6
        patch(ax,'Vertices',bverts_w,'Faces',bfaces(f,:), ...
              'FaceColor',min(bfc(f,:),1),'FaceAlpha',0.97, ...
              'EdgeColor',[0.40 0.42 0.45],'LineWidth',0.9);
    end
    nose_b = R*[bw*0.6; 0; bh*1.05];
    plot3(ax,nose_b(1),nose_b(2),nose_b(3),'o','MarkerSize',5, ...
          'MarkerFaceColor',[0.98 0.35 0.10],'MarkerEdgeColor','none');

    % Arms, motors, rotors — per-rotor tilt
    for k = 1:4
        if is_front_rotor(k)
            tilt_k = tilt_f_r;
            rc_k   = clr_front3D;
        else
            tilt_k = tilt_r_r;
            rc_k   = clr_rear3D;
        end
        re_k = rc_k * 0.55;

        stalk_k = [sin(tilt_k); 0; cos(tilt_k)];
        v1_k    = [cos(tilt_k); 0; -sin(tilt_k)];
        v2_k    = [0; 1; 0];

        ab   = arm_len*[cos(arm_phi(k)); sin(arm_phi(k)); 0];
        mt_b = ab + stalk_l*stalk_k;
        ab_w = R*ab;  mt_w = R*mt_b;

        plot3(ax,[0 ab_w(1)],[0 ab_w(2)],[0 ab_w(3)],'Color',C_arm,'LineWidth',5);
        plot3(ax,[ab_w(1) mt_w(1)],[ab_w(2) mt_w(2)],[ab_w(3) mt_w(3)],'Color',rc_k,'LineWidth',5);
        plot3(ax,ab_w(1),ab_w(2),ab_w(3),'o','MarkerSize',9, ...
              'MarkerFaceColor',C_motor,'MarkerEdgeColor','none');

        circ_b = mt_b + rot_r*(v1_k*cos(theta_c) + v2_k*sin(theta_c));
        circ_w = R*circ_b;
        fill3(ax,circ_w(1,:),circ_w(2,:),circ_w(3,:),rc_k,'FaceAlpha',0.48,'EdgeColor',re_k,'LineWidth',1.8);

        for bang = [0, pi/2]
            p1b = mt_b+rot_r*0.92*(cos(bang)*v1_k+sin(bang)*v2_k);
            p2b = mt_b-rot_r*0.92*(cos(bang)*v1_k+sin(bang)*v2_k);
            pw1=R*p1b; pw2=R*p2b;
            plot3(ax,[pw1(1) pw2(1)],[pw1(2) pw2(2)],[pw1(3) pw2(3)],'Color',re_k,'LineWidth',2.5);
        end
        hub_b = mt_b+(rot_r*0.16)*(v1_k*cos(theta_c)+v2_k*sin(theta_c));
        hub_w = R*hub_b;
        fill3(ax,hub_w(1,:),hub_w(2,:),hub_w(3,:),C_motor,'FaceAlpha',1,'EdgeColor','none');

        thr_dir_w = R*stalk_k;
        quiver3(ax,mt_w(1),mt_w(2),mt_w(3), ...
                thr_dir_w(1)*0.085,thr_dir_w(2)*0.085,thr_dir_w(3)*0.085, ...
                0,'Color',C_thrust,'LineWidth',2.8,'MaxHeadSize',0.75,'AutoScale','off');
    end

    % Label front/rear tilt angles on an arm each
    ab_f = arm_len*[cos(arm_phi(1)); sin(arm_phi(1)); 0];  % front-right arm
    ab_r = arm_len*[cos(arm_phi(2)); sin(arm_phi(2)); 0];  % rear-right arm
    mt_f_b = ab_f + stalk_l*[sin(tilt_f_r);0;cos(tilt_f_r)];
    mt_r_b = ab_r + stalk_l*[sin(tilt_r_r);0;cos(tilt_r_r)];

    % Tilt arc for front rotor
    ar_r2 = stalk_l*0.80;
    arcF = linspace(0, tilt_f_r, 30);
    arcF_b = ab_f + ar_r2*[sin(arcF); zeros(1,30); cos(arcF)];
    arcF_w = R*arcF_b;
    plot3(ax,arcF_w(1,:),arcF_w(2,:),arcF_w(3,:),'Color',clr_front3D,'LineWidth',1.8);
    mF = round(numel(arcF)*0.55);
    lbl_f = R*(ab_f + (ar_r2+0.024)*[sin(arcF(mF));0.03;cos(arcF(mF))]);
    text(ax,lbl_f(1),lbl_f(2),lbl_f(3), sprintf('\\alpha_F=%d°',diff_cfg(d).tilt_f), ...
         'FontSize',8,'Color',clr_front3D,'FontWeight','bold');

    % Tilt arc for rear rotor
    arcR = linspace(0, tilt_r_r, 30);
    arcR_b = ab_r + ar_r2*[sin(arcR); zeros(1,30); cos(arcR)];
    arcR_w = R*arcR_b;
    plot3(ax,arcR_w(1,:),arcR_w(2,:),arcR_w(3,:),'Color',clr_rear3D,'LineWidth',1.8);
    mR = round(numel(arcR)*0.55);
    lbl_r = R*(ab_r + (ar_r2+0.024)*[sin(arcR(mR));-0.04;cos(arcR(mR))]);
    text(ax,lbl_r(1),lbl_r(2),lbl_r(3), sprintf('\\alpha_R=%d°',diff_cfg(d).tilt_r), ...
         'FontSize',8,'Color',clr_rear3D,'FontWeight','bold');

    % Wind arrow
    quiver3(ax,0.30,0,0.06,-0.16,0,0,0,'Color',C_wind,'LineWidth',3.2, ...
            'MaxHeadSize',0.55,'AutoScale','off');
    text(ax,0.32,0,0.09,sprintf('V_{wind}\n%.0f m/s',V_wind), ...
         'FontSize',8,'Color',C_wind,'FontWeight','bold', ...
         'HorizontalAlignment','center','VerticalAlignment','bottom');

    % AoA arc
    arc_r2 = 0.21;
    if aoa_deg > 0.5
        plot3(ax,[0 arc_r2*1.08],[0 0],[0 0],'Color',[0.62 0.62 0.65],'LineStyle','--','LineWidth',1.1);
        arc_t2 = linspace(0,-aoa_rad,40);
        plot3(ax,arc_r2*cos(arc_t2),zeros(1,40),arc_r2*sin(arc_t2), ...
              'Color',[0.75 0.18 0.80],'LineWidth',2.2);
        at = [-aoa_rad+0.001,-aoa_rad];
        quiver3(ax,arc_r2*cos(at(1)),0,arc_r2*sin(at(1)), ...
                arc_r2*(cos(at(2))-cos(at(1))),0,arc_r2*(sin(at(2))-sin(at(1))),0, ...
                'Color',[0.75 0.18 0.80],'LineWidth',2.2,'MaxHeadSize',2,'AutoScale','off');
        mid2 = round(numel(arc_t2)*0.55);
        text(ax,arc_r2*cos(arc_t2(mid2))-0.005,0.04,arc_r2*sin(arc_t2(mid2)), ...
             sprintf('\\theta*=%.0f°',aoa_deg),'FontSize',9,'Color',[0.75 0.18 0.80], ...
             'FontWeight','bold','HorizontalAlignment','right');
    end

    title(ax, {sprintf('\\bf Config %s   (front=%d°, rear=%d°)', ...
                       diff_cfg(d).short, diff_cfg(d).tilt_f, diff_cfg(d).tilt_r), ...
               sprintf('\\alpha_{avg}=%.1f°   Opt AoA=%.1f°', ...
                       diff_cfg(d).tilt_avg, aoa_deg), ...
               sprintf('P_{min}=%.0f W   T_{end}=%.2f min   penalty=%.4f', ...
                       diff_cfg(d).minPwr, diff_cfg(d).maxEnd, diff_cfg(d).penalty)}, ...
         'FontSize',9,'Interpreter','tex');

    camlight(ax,'headlight'); material(ax,'dull'); lighting(ax,'gouraud');
end

annotation('textbox',[0.10 0.01 0.80 0.04], ...
    'String',['{\bf Orange rotors} = front (α_F, larger tilt)   |   ' ...
              '{\bf Blue rotors} = rear (α_R, smaller tilt — "looking up")   |   ' ...
              '{\bf Red arrows} = rotor thrust   |   {\bf Purple arc} = optimal body pitch θ*'], ...
    'EdgeColor','none','HorizontalAlignment','center', ...
    'FontSize',9,'Interpreter','tex','BackgroundColor','white');

sgtitle('Differential Tilt Configurations — 3D Visualisation', ...
    'FontSize',12,'FontWeight','bold','Color','k');
arrayfun(@(a) set(a.Title,'Color','k'), findall(fig_diff3D,'type','axes'));

%% =========================================================================
%  15. FIGURE 8 — HEAD-TO-HEAD: 20_10 vs 40_15
%% =========================================================================

fig_h2h = figure('Name','20_10 vs 40_15 — Head to Head', ...
                 'Position',[40 40 1050 500],'Color','white');

% --- Endurance ---
subplot(1,2,1); hold on; grid on; box on;
for d = 1:nD
    plot(AoA_fine, diff_cfg(d).T_end, '-','Color',clr_diff{d},'LineWidth',2.8, ...
         'DisplayName',diff_cfg(d).short);
    plot(diff_cfg(d).AoA_E, diff_cfg(d).maxEnd, '^', ...
         'Color',clr_diff{d},'MarkerSize',12,'LineWidth',2,'HandleVisibility','off');
    text(diff_cfg(d).AoA_E + 0.4, diff_cfg(d).maxEnd + 0.02, ...
         sprintf('%.2f min', diff_cfg(d).maxEnd), ...
         'Color',clr_diff{d},'FontSize',9,'FontWeight','bold');
end
xlabel('AoA [deg]'); ylabel('Endurance [min]');
title('Endurance Comparison  (▲ = optimum)');
legend('Location','best','FontSize',9);

% --- Power ---
subplot(1,2,2); hold on; grid on; box on;
for d = 1:nD
    plot(AoA_fine, diff_cfg(d).P_total, '-','Color',clr_diff{d},'LineWidth',2.8, ...
         'DisplayName',diff_cfg(d).short);
    [~,iP_d] = min(diff_cfg(d).P_total);
    plot(AoA_fine(iP_d), diff_cfg(d).minPwr, 'v', ...
         'Color',clr_diff{d},'MarkerSize',12,'LineWidth',2,'HandleVisibility','off');
    text(AoA_fine(iP_d) + 0.4, diff_cfg(d).minPwr + 0.2, ...
         sprintf('%.1f W', diff_cfg(d).minPwr), ...
         'Color',clr_diff{d},'FontSize',9,'FontWeight','bold');
end
errorbar(pitch_hov, P_hov_exp, std(hov_P_vec),'ko','MarkerSize',8,'LineWidth',2, ...
         'CapSize',7,'DisplayName','Exp hover');
xlabel('AoA [deg]'); ylabel('Power [W]');
title('Power Comparison  (▼ = minimum)');
legend('Location','best','FontSize',9);

set(findall(fig_h2h,'type','axes'),'Color','white','XColor','k','YColor','k','ZColor','k');

% Determine winner and margin
if diff_cfg(1).maxEnd >= diff_cfg(2).maxEnd
    win_end = diff_cfg(1).short;  margin_end = diff_cfg(1).maxEnd - diff_cfg(2).maxEnd;
else
    win_end = diff_cfg(2).short;  margin_end = diff_cfg(2).maxEnd - diff_cfg(1).maxEnd;
end
if diff_cfg(1).minPwr <= diff_cfg(2).minPwr
    win_pwr = diff_cfg(1).short;  margin_pwr = diff_cfg(2).minPwr - diff_cfg(1).minPwr;
else
    win_pwr = diff_cfg(2).short;  margin_pwr = diff_cfg(1).minPwr - diff_cfg(2).minPwr;
end

sgtitle(sprintf(['Differential Tilt Head-to-Head\\newline' ...
    'Best endurance: %s  (+%.2f min)     Min power: %s  (−%.1f W)'], ...
    win_end, margin_end, win_pwr, margin_pwr), ...
    'FontSize',11,'FontWeight','bold','Color','k');
arrayfun(@(a) set(a.Title,'Color','k'), findall(fig_h2h,'type','axes'));

% Console winner
fprintf('=== Head-to-Head Winner ===\n');
fprintf('  Endurance winner : %s  (%.2f min  vs  %.2f min,  Δ = +%.2f min)\n', ...
    win_end, max(diff_cfg(1).maxEnd, diff_cfg(2).maxEnd), ...
             min(diff_cfg(1).maxEnd, diff_cfg(2).maxEnd), margin_end);
fprintf('  Power winner     : %s  (%.1f W  vs  %.1f W,  Δ = −%.1f W)\n', ...
    win_pwr, min(diff_cfg(1).minPwr, diff_cfg(2).minPwr), ...
             max(diff_cfg(1).minPwr, diff_cfg(2).minPwr), margin_pwr);
fprintf('\nDone — 8 figures generated (5 base + 3 differential tilt).\n');
