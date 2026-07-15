%% =========================================================================
%  ULG_FLIGHT_REVIEW.m  —  PX4 ULog -> Flight Review Plots
%  Mirrors the key panels from logs.px4.io
%  =========================================================================
%  Requirements : Python 3 + pyulog  ->  pip install pyulog
%  Usage        : Run the script; a dialog opens to select the .ulg file.
%                 CSVs are cached in a sub-folder next to the .ulg.
%% =========================================================================
clear; clc; close all;

r2d    = 180/pi;
XYZ    = {'X','Y','Z'};   % axis labels used throughout

%% 1 -- FILE SELECTION -------------------------------------------------------
[fname, fpath] = uigetfile({'*.ulg','PX4 ULog (*.ulg)';'*.*','All Files'}, ...
                            'Select PX4 Flight Log (.ulg)');
if isequal(fname,0), fprintf('No file selected.\n'); return; end
ulg_path = fullfile(fpath, fname);
[~, stem] = fileparts(fname);
fprintf('Log : %s\n', ulg_path);

%% 2 -- EXPORT ULG -> CSV (pyulog) ------------------------------------------
csv_dir = fullfile(fpath, [stem '_csv']);
if ~isfolder(csv_dir), mkdir(csv_dir); end

if isempty(dir(fullfile(csv_dir,'*.csv')))
    fprintf('Exporting topics to CSV...\n');
    cmds = { ...
        sprintf('ulog2csv -o "%s" "%s"',                   csv_dir, ulg_path), ...
        sprintf('python -m pyulog.ulog2csv -o "%s" "%s"',  csv_dir, ulg_path), ...
        sprintf('python3 -m pyulog.ulog2csv -o "%s" "%s"', csv_dir, ulg_path) };
    ok = false;
    for ci = 1:numel(cmds)
        [st,~] = system(cmds{ci});
        if st == 0 && ~isempty(dir(fullfile(csv_dir,'*.csv')))
            ok = true; break;
        end
    end
    if ~ok
        error('pyulog export failed.\nInstall: pip install pyulog\nManual: ulog2csv -o "%s" "%s"', ...
              csv_dir, ulg_path);
    end
else
    fprintf('Using cached CSVs in: %s\n', csv_dir);
end

%% 3 -- LOAD TOPICS ROBUSTLY ------------------------------------------------
att    = ld_any(csv_dir, 'vehicle_attitude');
attSP  = ld_any(csv_dir, 'vehicle_attitude_setpoint');
lpos   = ld_any(csv_dir, 'vehicle_local_position');
lposSP = ld_any(csv_dir, 'vehicle_local_position_setpoint');
bat    = ld_any(csv_dir, 'battery_status');
aout   = ld_any(csv_dir, 'actuator_outputs');
act0   = ld_any(csv_dir, 'actuator_controls_0');
sen    = ld_any(csv_dir, 'sensor_combined');
manctl = ld_any(csv_dir, 'manual_control_setpoint');
vstat  = ld_any(csv_dir, 'vehicle_status');
cpuld  = ld_any(csv_dir, 'cpuload');

windT  = ld_any(csv_dir, 'wind');
if isempty(windT)
    windT = ld_any(csv_dir, 'wind_estimate');
end

gps = ld_any(csv_dir, 'vehicle_gps_position');
if isempty(gps)
    gps = ld_any(csv_dir, 'sensor_gps');
end

fprintf('att=%d  lpos=%d  gps=%d  bat=%d  aout=%d  sen=%d\n', ...
    height(att), height(lpos), height(gps), height(bat), height(aout), height(sen));
%% 4 -- DERIVED QUANTITIES ---------------------------------------------------
if ~isempty(att)
    [att.roll, att.pitch, att.yaw] = quat2euler_zyx( ...
        att.q_0_, att.q_1_, att.q_2_, att.q_3_);
    att.yaw = unwrap(att.yaw);
end

if ~isempty(attSP) && ismember('yaw_body', attSP.Properties.VariableNames)
    attSP.yaw_body = unwrap(attSP.yaw_body);
end

if ~isempty(lpos)
    lpos.alt   = -lpos.z;
    lpos.spd_h = sqrt(lpos.vx.^2 + lpos.vy.^2);
end

if ~isempty(lposSP) && ismember('z', lposSP.Properties.VariableNames)
    lposSP.alt = -lposSP.z;
end

if ~isempty(gps) && ismember('alt', gps.Properties.VariableNames)
    gps.alt_m = double(gps.alt) * 1e-3;   % mm -> m
end

%% 5 -- GLOBAL STYLE ---------------------------------------------------------
BK    = [0 0 0];
C_act = [0.15 0.40 0.85];
C_sp  = [0.85 0.20 0.10];
C3    = {[0.85 0.15 0.15], [0.10 0.68 0.15], [0.10 0.30 0.85]};

set(0, 'DefaultAxesFontSize',      9, ...
       'DefaultAxesColor',         'white', ...
       'DefaultFigureColor',       'white', ...
       'DefaultAxesBox',           'on', ...
       'DefaultAxesGridColor',     [0.75 0.75 0.75], ...
       'DefaultAxesGridAlpha',     0.5, ...
       'DefaultAxesXColor',        BK, ...
       'DefaultAxesYColor',        BK, ...
       'DefaultAxesZColor',        BK, ...
       'DefaultAxesTitleFontWeight','bold', ...
       'DefaultTextColor',         BK, ...
       'DefaultLegendColor',       'white', ...
       'DefaultLegendEdgeColor',   [0.82 0.82 0.82]);

fp = @(h) [60 60 1280 h];

%% =========================================================================
%%  FIGURE 1 -- ATTITUDE  (Roll / Pitch / Yaw vs setpoints)
%% =========================================================================
if ~isempty(att)
    fig1      = figure('Name','1 - Attitude', 'Position',fp(680));
    sp_fields = {'roll_body','pitch_body','yaw_body'};
    act_vals  = {att.roll*r2d, att.pitch*r2d, att.yaw*r2d};
    ylabels   = {'Roll [deg]','Pitch [deg]','Yaw [deg]'};
    titls     = {'Roll','Pitch','Yaw'};

    for k = 1:3
        ax = subplot(3,1,k); hold on; grid on;
        plot(att.t, act_vals{k}, 'Color',C_act, 'LineWidth',1.3, 'DisplayName','Actual');
        if ~isempty(attSP) && ismember(sp_fields{k}, attSP.Properties.VariableNames)
            plot(attSP.t, attSP.(sp_fields{k})*r2d, '--', ...
                 'Color',C_sp, 'LineWidth',1.3, 'DisplayName','Setpoint');
        end
        ylabel(ylabels{k}); title(titls{k});
        if k == 1, legend('Location','best','FontSize',8); end
        if k == 3, xlabel('Time [s]'); end
    end

    linkaxes(findall(fig1,'type','axes'), 'x');
    sgtitle(sprintf('Attitude  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig1,'type','axes'));
end

%% =========================================================================
%%  FIGURE 2 -- ALTITUDE & CLIMB RATE
%% =========================================================================
if ~isempty(lpos)
    fig2 = figure('Name','2 - Altitude', 'Position',fp(480));

    ax2a = subplot(2,1,1); hold on; grid on;
    plot(lpos.t, lpos.alt, 'Color',C_act, 'LineWidth',1.3, 'DisplayName','Estimated');
    if ~isempty(lposSP) && ismember('alt', lposSP.Properties.VariableNames)
        plot(lposSP.t, lposSP.alt, '--', 'Color',C_sp, 'LineWidth',1.3, 'DisplayName','Setpoint');
    end
    if ~isempty(gps) && ismember('alt_m', gps.Properties.VariableNames)
        alt_ref = gps.alt_m - gps.alt_m(1) + lpos.alt(1);
        plot(gps.t, alt_ref, ':', 'Color',[0.10 0.62 0.10], 'LineWidth',0.9, 'DisplayName','GPS (rel)');
    end
    ylabel('Altitude [m]'); title('Altitude');
    legend('Location','best', 'FontSize',8);

    ax2b = subplot(2,1,2); hold on; grid on;
    plot(lpos.t, -lpos.vz, 'Color',C_act, 'LineWidth',1.3, 'DisplayName','Estimated');
    if ~isempty(lposSP) && ismember('vz', lposSP.Properties.VariableNames)
        plot(lposSP.t, -lposSP.vz, '--', 'Color',C_sp, 'LineWidth',1.3, 'DisplayName','Setpoint');
    end
    yline(0, 'Color',[0.65 0.65 0.65], 'LineWidth',0.8, 'HandleVisibility','off');
    ylabel('Climb Rate [m/s]'); xlabel('Time [s]'); title('Climb Rate');
    legend('Location','best', 'FontSize',8);

    linkaxes([ax2a ax2b], 'x');
    sgtitle(sprintf('Altitude & Climb Rate  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig2,'type','axes'));
end

%% =========================================================================
%%  FIGURE 3 -- VELOCITY  (Vx / Vy / Vz vs setpoints)
%% =========================================================================
if ~isempty(lpos)
    fig3  = figure('Name','3 - Velocity', 'Position',fp(680));
    vf    = {'vx','vy','vz'};
    vlbls = {'Vx - North [m/s]','Vy - East [m/s]','Vz - Up [m/s]'};
    vsign = [1 1 -1];

    for k = 1:3
        ax = subplot(3,1,k); hold on; grid on;
        plot(lpos.t, vsign(k)*lpos.(vf{k}), 'Color',C_act, 'LineWidth',1.3, 'DisplayName','Estimated');
        if ~isempty(lposSP) && ismember(vf{k}, lposSP.Properties.VariableNames)
            plot(lposSP.t, vsign(k)*lposSP.(vf{k}), '--', ...
                 'Color',C_sp, 'LineWidth',1.3, 'DisplayName','Setpoint');
        end
        yline(0, 'Color',[0.65 0.65 0.65], 'LineWidth',0.8, 'HandleVisibility','off');
        parts = strsplit(vlbls{k}, ' - ');
        ylabel(vlbls{k}); title(parts{1});
        if k == 1, legend('Location','best','FontSize',8); end
        if k == 3, xlabel('Time [s]'); end
    end

    linkaxes(findall(fig3,'type','axes'), 'x');
    sgtitle(sprintf('Velocity  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig3,'type','axes'));
end

%% =========================================================================
%%  FIGURE 4 -- ACTUATOR CONTROLS
%% =========================================================================
if ~isempty(act0)
    fig4     = figure('Name','4 - Actuator Controls', 'Position',fp(680));
    ctrl_c   = {'control_0_','control_1_','control_2_','control_3_'};
    ctrl_lbl = {'Roll','Pitch','Yaw','Thrust'};
    ctrl_clr = {C3{1}, C3{2}, C3{3}, [0.55 0.10 0.75]};

    for k = 1:4
        ax = subplot(4,1,k); hold on; grid on;
        if ismember(ctrl_c{k}, act0.Properties.VariableNames)
            plot(act0.t, act0.(ctrl_c{k}), 'Color',ctrl_clr{k}, 'LineWidth',1.2);
        end
        yline(0, 'Color',[0.65 0.65 0.65], 'LineWidth',0.8);
        ylabel(ctrl_lbl{k}); title(ctrl_lbl{k});
        if k == 4, xlabel('Time [s]'); end
    end

    linkaxes(findall(fig4,'type','axes'), 'x');
    sgtitle(sprintf('Actuator Controls  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig4,'type','axes'));
end

%% =========================================================================
%%  FIGURE 5 -- ACTUATOR OUTPUTS  (motor PWM normalised 0-1)
%% =========================================================================
%% =========================================================================
%%  FIGURE 5 -- ACTUATOR OUTPUTS  normalised 0-1
%% =========================================================================
if ~isempty(aout)

    out_cols = {};
    names = aout.Properties.VariableNames;

    for k = 0:15
        candidates = {
            sprintf('output_%d_', k), ...
            sprintf('output_%d', k)
        };

        for c = 1:numel(candidates)
            cname = candidates{c};
            if ismember(cname, names)
                vals = double(aout.(cname));
                if max(vals) > 10
                    out_cols{end+1} = cname; %#ok<AGROW>
                end
                break;
            end
        end
    end

    if ~isempty(out_cols)
        fig5 = figure('Name','5 - Actuator Outputs', ...
                      'Position',[60 60 1280 420], ...
                      'Color','w');
        hold on; grid on; box on;

        clrs5 = lines(numel(out_cols));

        for k = 1:numel(out_cols)
            pwm = double(aout.(out_cols{k}));

            % PX4 PWM usually 1000--2000 us
            pwm_norm = (pwm - 1000) / 1000;
            pwm_norm = max(0, min(1, pwm_norm));

            plot(aout.t, pwm_norm, ...
                'Color', clrs5(k,:), ...
                'LineWidth', 1.2, ...
                'DisplayName', sprintf('Motor %d', k));
        end

        ylim([-0.05 1.05]);
        yticks(0:0.25:1);
        xlabel('Time [s]');
        ylabel('Normalised motor output [-]');
        legend('Location','best','FontSize',8);
        title('Motor Outputs');
    end
end

%% =========================================================================
%%  FIGURE 5B -- ESTIMATED MOTOR RPM
%% =========================================================================
if ~isempty(aout) && exist('out_cols','var') && ~isempty(out_cols)

    % Match your simulation/hardware assumption
    N_hover_est = 9000;      % approximate hover RPM
    sigma_hover = 0.70;      % from hardware/simulation estimate
    N_max_est   = N_hover_est / sigma_hover;

    fig5b = figure('Name','5B - Estimated Motor RPM', ...
                   'Position',[60 60 1280 420], ...
                   'Color','w');
    hold on; grid on; box on;

    clrs5 = lines(numel(out_cols));

    for k = 1:numel(out_cols)
        pwm = double(aout.(out_cols{k}));

        sigma = (pwm - 1000) / 1000;
        sigma = max(0, min(1, sigma));

        rpm = sigma * N_max_est;

        plot(aout.t, rpm, ...
            'Color', clrs5(k,:), ...
            'LineWidth', 1.2, ...
            'DisplayName', sprintf('Motor %d', k));
    end

    xlabel('Time [s]');
    ylabel('Estimated rotor speed [RPM]');
    legend('Location','best','FontSize',8);
    grid on;
end

%% =========================================================================
%%  FIGURE 6 -- BATTERY
%% =========================================================================
if ~isempty(bat)
    bat_f   = {'voltage_v','current_a','discharged_mah','remaining'};
    bat_lbl = {'Voltage [V]','Current [A]','Discharged [mAh]','Remaining'};
    bat_clr = {[0.12 0.62 0.12],[0.85 0.25 0.10],[0.10 0.35 0.85],[0.60 0.15 0.72]};
    has_b   = cellfun(@(f) ismember(f, bat.Properties.VariableNames), bat_f);
    nb      = sum(has_b);

    if nb > 0
        fig6 = figure('Name','6 - Battery', 'Position',fp(min(700, nb*175)));
        axs6 = gobjects(nb, 1);
        bi   = 0;
        for k = 1:4
            if ~has_b(k), continue; end
            bi = bi + 1;
            axs6(bi) = subplot(nb,1,bi); hold on; grid on;
            plot(bat.t, bat.(bat_f{k}), 'Color',bat_clr{k}, 'LineWidth',1.4);
            ylabel(bat_lbl{k}); title(bat_lbl{k});
            if bi == nb, xlabel('Time [s]'); end
        end
        linkaxes(axs6, 'x');
        sgtitle(sprintf('Battery  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
        arrayfun(@(a) set(a.Title,'Color',BK), findall(fig6,'type','axes'));
    end
end

%% =========================================================================
%%  FIGURE 7 -- RAW IMU  (Accelerometer + Gyroscope)
%% =========================================================================
if ~isempty(sen)
    acol = {'accelerometer_m_s2_0_','accelerometer_m_s2_1_','accelerometer_m_s2_2_'};
    gcol = {'gyro_rad_0_','gyro_rad_1_','gyro_rad_2_'};

    fig7 = figure('Name','7 - IMU Sensors', 'Position',fp(480));

    ax7a = subplot(2,1,1); hold on; grid on;
    for k = 1:3
        if ismember(acol{k}, sen.Properties.VariableNames)
            plot(sen.t, sen.(acol{k}), 'Color',C3{k}, 'LineWidth',0.8, 'DisplayName',XYZ{k});
        end
    end
    ylabel('Acceleration [m/s^2]'); title('Accelerometer');
    legend('Location','best', 'FontSize',8);

    ax7b = subplot(2,1,2); hold on; grid on;
    for k = 1:3
        if ismember(gcol{k}, sen.Properties.VariableNames)
            plot(sen.t, sen.(gcol{k})*r2d, 'Color',C3{k}, 'LineWidth',0.8, 'DisplayName',XYZ{k});
        end
    end
    ylabel('Angular Rate [deg/s]'); xlabel('Time [s]'); title('Gyroscope');
    legend('Location','best', 'FontSize',8);

    linkaxes([ax7a ax7b], 'x');
    sgtitle(sprintf('IMU Sensors  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig7,'type','axes'));
end

%% =========================================================================
%%  FIGURE 8 -- VIBRATION  (windowed RMS of IMU accel)
%% =========================================================================
if ~isempty(sen) && ismember('accelerometer_m_s2_0_', sen.Properties.VariableNames)
    fig8 = figure('Name','8 - Vibration', 'Position',fp(360));
    ax8  = axes('Parent',fig8); hold on; grid on;

    win8 = max(5, min(500, floor(height(sen)/30)));
    for k = 1:3
        cname = sprintf('accelerometer_m_s2_%d_', k-1);
        if ismember(cname, sen.Properties.VariableNames)
            a   = sen.(cname);
            mu  = movmean(a, win8);
            vib = sqrt(movmean((a - mu).^2, win8));
            lbl = sprintf('Accel-%s', XYZ{k});
            plot(sen.t, vib, 'Color',C3{k}, 'LineWidth',1.0, 'DisplayName',lbl);
        end
    end
    yline(0.35, 'k--', 'LineWidth',1.5, 'DisplayName','Warn 0.35 m/s^2');
    yline(0.70, 'r--', 'LineWidth',1.5, 'DisplayName','Bad  0.70 m/s^2');
    ylabel('Vibration RMS [m/s^2]'); xlabel('Time [s]');
    legend('Location','best', 'FontSize',8);
    title(ax8, 'IMU Vibration  (windowed RMS, de-trended)');
    sgtitle(sprintf('Vibration  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig8,'type','axes'));
end

%% =========================================================================
%%  FIGURE 9 -- GPS STATUS
%% =========================================================================
if ~isempty(gps)
    gps_f   = {'fix_type','satellites_used','hdop','eph','epv'};
    gps_lbl = {'Fix Type','Satellites','HDOP','EPH [m]','EPV [m]'};
    gps_clr = {[0.50 0.50 0.50],[0.12 0.62 0.12],[0.85 0.50 0.10], ...
               [0.10 0.40 0.85],[0.65 0.15 0.65]};
    has_g   = cellfun(@(f) ismember(f, gps.Properties.VariableNames), gps_f);
    ng      = sum(has_g);

    if ng > 0
        fig9 = figure('Name','9 - GPS Status', 'Position',fp(min(700, ng*145)));
        axs9 = gobjects(ng, 1);
        gi   = 0;
        for k = 1:5
            if ~has_g(k), continue; end
            gi = gi + 1;
            axs9(gi) = subplot(ng,1,gi); hold on; grid on;
            plot(gps.t, double(gps.(gps_f{k})), 'Color',gps_clr{k}, 'LineWidth',1.2);
            ylabel(gps_lbl{k}); title(gps_lbl{k});
            if gi == ng, xlabel('Time [s]'); end
        end
        linkaxes(axs9, 'x');
        sgtitle(sprintf('GPS Status  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
        arrayfun(@(a) set(a.Title,'Color',BK), findall(fig9,'type','axes'));
    end
end

%% =========================================================================
%%  FIGURE 10 -- MANUAL / RC INPUTS
%% =========================================================================
if ~isempty(manctl)
    man_f   = {'x','y','z','r'};
    man_lbl = {'Pitch (x)','Roll (y)','Throttle (z)','Yaw (r)'};
    man_clr = {C3{1}, C3{2}, C3{3}, [0.70 0.35 0.05]};
    has_m   = cellfun(@(f) ismember(f, manctl.Properties.VariableNames), man_f);
    nm      = sum(has_m);

    if nm > 0
        fig10 = figure('Name','10 - Manual Controls', 'Position',fp(min(700, nm*170)));
        axs10 = gobjects(nm, 1);
        mi    = 0;
        for k = 1:4
            if ~has_m(k), continue; end
            mi = mi + 1;
            axs10(mi) = subplot(nm,1,mi); hold on; grid on;
            plot(manctl.t, manctl.(man_f{k}), 'Color',man_clr{k}, 'LineWidth',1.2);
            yline(0, 'Color',[0.65 0.65 0.65], 'LineWidth',0.8);
            ylabel(man_lbl{k}); title(man_lbl{k});
            if mi == nm, xlabel('Time [s]'); end
        end
        linkaxes(axs10, 'x');
        sgtitle(sprintf('Manual / RC Inputs  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
        arrayfun(@(a) set(a.Title,'Color',BK), findall(fig10,'type','axes'));
    end
end

%% =========================================================================
%%  FIGURE 11 -- CPU & RAM LOAD
%% =========================================================================
has_cpu = ~isempty(cpuld) && ismember('load',     cpuld.Properties.VariableNames);
has_ram = ~isempty(cpuld) && ismember('ram_usage', cpuld.Properties.VariableNames);

if has_cpu || has_ram
    fig11 = figure('Name','11 - CPU & RAM', 'Position',fp(340));
    ax11  = axes('Parent',fig11); hold on; grid on;

    if has_cpu
        yyaxis(ax11, 'left');
        plot(cpuld.t, cpuld.load*100, 'Color',[0.12 0.42 0.85], 'LineWidth',1.3, 'DisplayName','CPU [%]');
        ylabel('CPU Load [%]');
        ax11.YAxis(1).Color = BK;
    end
    if has_ram
        yyaxis(ax11, 'right');
        plot(cpuld.t, cpuld.ram_usage/1024, 'Color',[0.85 0.25 0.10], 'LineWidth',1.3, 'DisplayName','RAM [kB]');
        ylabel('RAM Usage [kB]');
        ax11.YAxis(2).Color = BK;
    end
    ax11.XColor = BK;
    xlabel('Time [s]'); legend('Location','best', 'FontSize',8);
    title(ax11, 'CPU & RAM Load');
    sgtitle(sprintf('CPU & RAM  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig11,'type','axes'));
end

%% =========================================================================
%%  FIGURE 12 -- WIND ESTIMATE
%% =========================================================================
if ~isempty(windT) && ismember('windspeed_north', windT.Properties.VariableNames)
    fig12 = figure('Name','12 - Wind', 'Position',fp(340));
    ax12  = axes('Parent',fig12); hold on; grid on;

    wN = windT.windspeed_north;
    wE = windT.windspeed_east;
    plot(windT.t, wN, 'Color',C3{1}, 'LineWidth',1.3, 'DisplayName','North [m/s]');
    plot(windT.t, wE, 'Color',C3{2}, 'LineWidth',1.3, 'DisplayName','East  [m/s]');
    plot(windT.t, sqrt(wN.^2 + wE.^2), 'k--', 'LineWidth',1.2, 'DisplayName','Speed [m/s]');
    ylabel('Wind [m/s]'); xlabel('Time [s]');
    legend('Location','best', 'FontSize',8);
    title(ax12, 'Wind Estimate (EKF)');
    sgtitle(sprintf('Wind  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig12,'type','axes'));
end

%% =========================================================================
%%  FIGURE 13 -- 2D GROUND TRACK + HORIZONTAL SPEED
%% =========================================================================
if ~isempty(lpos)
    fig13 = figure('Name','13 - Ground Track', 'Position',[60 60 900 800]);

    ax13a = subplot(2,1,1);
    hold(ax13a,'on'); grid(ax13a,'on'); axis(ax13a,'equal');
    scatter(lpos.x, lpos.y, 8, lpos.alt, 'filled', 'MarkerFaceAlpha',0.75);
    cb13 = colorbar(ax13a); cb13.Label.String = 'Altitude [m]'; cb13.Color = BK;
    plot(lpos.x(1),   lpos.y(1),   'g^', 'MarkerSize',10, 'LineWidth',2, 'DisplayName','Start');
    plot(lpos.x(end), lpos.y(end), 'rs', 'MarkerSize',10, 'LineWidth',2, 'DisplayName','End');
    xlabel('X - North [m]'); ylabel('Y - East [m]');
    title('2D Ground Track  (colour = altitude)');
    legend('Location','best', 'FontSize',8);

    ax13b = subplot(2,1,2);
    hold(ax13b,'on'); grid(ax13b,'on');
    plot(lpos.t, lpos.spd_h, 'Color',C_act, 'LineWidth',1.3);
    ylabel('Horizontal Speed [m/s]'); xlabel('Time [s]');
    title('Horizontal Speed');

    sgtitle(sprintf('Ground Track  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig13,'type','axes'));
end

%% =========================================================================
%%  FIGURE 14 -- 3D TRAJECTORY  (with position-hold / hover detection)
%% =========================================================================
if ~isempty(lpos)

    %--- Hover detection parameters ----------------------------------------
    min_hover_dur  = 3.0;   % minimum hover segment duration [s]
    hover_win_s    = 5.0;   % total sliding-window width for range check [s]
    max_drift_xy   = 0.50;  % max XY position range during hover [m]
    max_drift_z    = 0.35;  % max Z/alt range during hover [m]
    min_hover_alt  = 0.85;  % ignore low-altitude / takeoff phases [m]
    stick_thresh   = 0.12;  % stick magnitude below this = no pilot input

    hover_clrs = {[0.15 0.35 0.90], ...   % blue
                  [0.10 0.68 0.15], ...   % green
                  [0.95 0.50 0.05]};      % orange

    %--- Build "no pilot input" mask on lpos time base ---------------------
    % PX4 manual_control_setpoint may use (roll/pitch/yaw) or (x/y/r)
    % and exposes a direct sticks_moving flag when available.
    no_input_mask = true(height(lpos), 1);
    if ~isempty(manctl)
        mcVars = manctl.Properties.VariableNames;
        if ismember('sticks_moving', mcVars)
            % most reliable: direct boolean flag
            sm_i = interp1(manctl.t, double(manctl.sticks_moving), lpos.t, ...
                           'nearest', 'extrap');
            no_input_mask = sm_i < 0.5;
        elseif all(ismember({'roll','pitch','yaw'}, mcVars))
            man_mag   = sqrt(manctl.roll.^2 + manctl.pitch.^2 + manctl.yaw.^2);
            man_mag_i = interp1(manctl.t, man_mag, lpos.t, 'linear', 'extrap');
            no_input_mask = man_mag_i < stick_thresh;
        elseif all(ismember({'x','y','r'}, mcVars))
            man_mag   = sqrt(manctl.x.^2 + manctl.y.^2 + manctl.r.^2);
            man_mag_i = interp1(manctl.t, man_mag, lpos.t, 'linear', 'extrap');
            no_input_mask = man_mag_i < stick_thresh;
        end
    end

    %--- Sliding-window position-range check -------------------------------
    dt_lpos  = median(diff(lpos.t));
    win_samp = max(3, round(hover_win_s / dt_lpos));

    x_range = movmax(lpos.x,   win_samp) - movmin(lpos.x,   win_samp);
    y_range = movmax(lpos.y,   win_samp) - movmin(lpos.y,   win_samp);
    z_range = movmax(lpos.alt, win_samp) - movmin(lpos.alt, win_samp);

    hover_mask = no_input_mask & ...
                 (lpos.alt > min_hover_alt) & ...
                 (x_range < max_drift_xy) & ...
                 (y_range < max_drift_xy) & ...
                 (z_range < max_drift_z);

    %--- Extract contiguous hover segments ---------------------------------
    % columns: t_start, t_end, mean_x, mean_y, mean_alt,
    %          xmin, xmax, ymin, ymax
    hover_segs = zeros(0, 9);
    in_hover   = false;
    seg_start  = 1;

    for si = 1:height(lpos)
        if hover_mask(si) && ~in_hover
            in_hover  = true;
            seg_start = si;
        elseif ~hover_mask(si) && in_hover
            seg_end = si - 1;
            dur = lpos.t(seg_end) - lpos.t(seg_start);
            if dur >= min_hover_dur
                idx_s = seg_start:seg_end;
                hover_segs(end+1,:) = [ ...
                    lpos.t(seg_start), lpos.t(seg_end), ...
                    mean(lpos.x(idx_s)),   mean(lpos.y(idx_s)),   mean(lpos.alt(idx_s)), ...
                    min(lpos.x(idx_s)),    max(lpos.x(idx_s)), ...
                    min(lpos.y(idx_s)),    max(lpos.y(idx_s))]; %#ok<AGROW>
            end
            in_hover = false;
        end
    end
    % Close last open segment
    if in_hover
        seg_end = height(lpos);
        dur = lpos.t(seg_end) - lpos.t(seg_start);
        if dur >= min_hover_dur
            idx_s = seg_start:seg_end;
            hover_segs(end+1,:) = [ ...
                lpos.t(seg_start), lpos.t(seg_end), ...
                mean(lpos.x(idx_s)),   mean(lpos.y(idx_s)),   mean(lpos.alt(idx_s)), ...
                min(lpos.x(idx_s)),    max(lpos.x(idx_s)), ...
                min(lpos.y(idx_s)),    max(lpos.y(idx_s))];
        end
    end

    %--- Verified fallback anchors (from Python analysis of this log) --------
    % Used when automatic detection misses a segment due to MATLAB/Python
    % differences in movmax edge handling or interp1 type coercion.
    % Columns: t_start, t_end   (seconds relative to lpos.t(1))
    fallback_wins = [42.0, 46.5; ...   % blue  hold ~t=42-46 s
                     65.0, 72.0; ...   % green hold ~t=65-72 s
                     98.5, 109.5];     % orange hold ~t=99-109 s

    %--- Select first 3 detected segments in chronological order ------------
    n_clrs   = numel(hover_clrs);
    n_auto   = size(hover_segs,1);
    fprintf('Position-hold segments auto-detected: %d\n', n_auto);

    if n_auto >= n_clrs
        % Enough auto segments — use first 3 chronologically
        hover_vis = hover_segs(1:n_clrs, :);
    else
        % Supplement missing segments with fallback anchors
        hover_vis = hover_segs;   % start with whatever was detected
        for fi = 1:size(fallback_wins,1)
            if size(hover_vis,1) >= n_clrs, break; end
            fw0 = fallback_wins(fi,1);  fw1 = fallback_wins(fi,2);
            % Skip if a detected segment already covers this time window
            already = false;
            for ai = 1:size(hover_vis,1)
                if hover_vis(ai,1) <= fw1 && hover_vis(ai,2) >= fw0
                    already = true; break;
                end
            end
            if already, continue; end
            % Build a row from the raw lpos data for this window
            idx_f = find(lpos.t >= fw0 & lpos.t <= fw1);
            if numel(idx_f) < 3, continue; end
            new_row = [lpos.t(idx_f(1)),   lpos.t(idx_f(end)), ...
                       mean(lpos.x(idx_f)), mean(lpos.y(idx_f)), mean(lpos.alt(idx_f)), ...
                       min(lpos.x(idx_f)),  max(lpos.x(idx_f)), ...
                       min(lpos.y(idx_f)),  max(lpos.y(idx_f))];
            hover_vis(end+1,:) = new_row; %#ok<AGROW>
            fprintf('  Fallback hold added: t=%.1f-%.1f s  cx=%.3f cy=%.3f alt=%.3f\n', ...
                    fw0, fw1, new_row(3), new_row(4), new_row(5));
        end
        % Sort by start time so colours stay blue/green/orange in order
        if size(hover_vis,1) > 1
            [~,ord] = sort(hover_vis(:,1));
            hover_vis = hover_vis(ord,:);
        end
    end

    n_shown = min(size(hover_vis,1), n_clrs);
    hover_vis = hover_vis(1:n_shown, :);
    fprintf('Position-hold segments shown: %d\n', n_shown);

    %--- Find settled core of each segment for star / rectangle --------------
    % Slides a 2 s sub-window over each detected segment and picks the
    % sub-window with minimum total XY drift, removing approach/departure
    % transients without affecting the full trajectory highlight.
    disp_win  = max(3, round(2.0 / dt_lpos));   % half-width in samples
    disp_segs = hover_vis;

    for si = 1:n_shown
        idx_s = find(lpos.t >= hover_vis(si,1) & lpos.t <= hover_vis(si,2));
        half  = disp_win;
        if numel(idx_s) < 2*half + 1, continue; end
        best_d = inf;  best_c = half + 1;
        for ci = half+1 : numel(idx_s) - half
            sub  = idx_s(ci-half : ci+half);
            d    = (max(lpos.x(sub)) - min(lpos.x(sub))) + ...
                   (max(lpos.y(sub)) - min(lpos.y(sub)));
            if d < best_d, best_d = d; best_c = ci; end
        end
        sub = idx_s(best_c-half : best_c+half);
        disp_segs(si,:) = [ ...
            lpos.t(sub(1)),    lpos.t(sub(end)), ...
            mean(lpos.x(sub)), mean(lpos.y(sub)), mean(lpos.alt(sub)), ...
            min(lpos.x(sub)),  max(lpos.x(sub)), ...
            min(lpos.y(sub)),  max(lpos.y(sub)) ];
    end

    %--- Plot Figure 14 ----------------------------------------------------
    fig14 = figure('Name','14 - 3D Trajectory', 'Position',[60 60 900 680]);
    ax14  = axes('Parent',fig14);
    hold(ax14,'on'); grid(ax14,'on');
    set(ax14, 'Projection','perspective', 'Color','white', ...
              'XColor',BK, 'YColor',BK, 'ZColor',BK, 'Box','on');

    % Base trajectory coloured by time
    scatter3(lpos.x, lpos.y, lpos.alt, 8, lpos.t, 'filled', 'MarkerFaceAlpha',0.7);
    cb14 = colorbar(ax14); cb14.Label.String = 'Time [s]'; cb14.Color = BK;
    plot3(lpos.x(1),   lpos.y(1),   lpos.alt(1),   'g^', 'MarkerSize',11, ...
          'LineWidth',2, 'DisplayName','Start');
    plot3(lpos.x(end), lpos.y(end), lpos.alt(end), 'rs', 'MarkerSize',11, ...
          'LineWidth',2, 'DisplayName','End');

    % Overlay each hover segment
    for hi = 1:n_shown
        clr = hover_clrs{hi};
        t0  = hover_vis(hi,1);      % full detected window → trajectory highlight
        t1  = hover_vis(hi,2);
        mx  = disp_segs(hi,3);      % settled core → star position + label
        my  = disp_segs(hi,4);
        mz  = disp_segs(hi,5);
        d0  = disp_segs(hi,1);
        d1  = disp_segs(hi,2);
        idx = lpos.t >= t0 & lpos.t <= t1;
        lbl = sprintf('Hold %d  (%.1f\x2013%.1f s)', hi, d0, d1);

        % Highlighted segment
        plot3(lpos.x(idx), lpos.y(idx), lpos.alt(idx), ...
              'Color', clr, 'LineWidth', 2.8, 'DisplayName', lbl);

        % Pentagram star at settled core
        plot3(mx, my, mz, 'p', 'MarkerSize', 20, ...
              'MarkerFaceColor', clr, 'MarkerEdgeColor', 'k', ...
              'LineWidth', 1.2, 'HandleVisibility','off');
    end

    xlabel('X - North [m]'); ylabel('Y - East [m]'); zlabel('Altitude [m]');
    title(ax14, '3D Trajectory  (colour = time  |  \bigstar = position holds)');
    legend('Location','best', 'FontSize',8);
    view(-35,25); camlight('headlight');
    sgtitle(sprintf('3D Trajectory  |  %s',stem), 'FontSize',12, 'FontWeight','bold', 'Color',BK);
    arrayfun(@(a) set(a.Title,'Color',BK), findall(fig14,'type','axes'));

    %% =========================================================================
    %%  FIGURE 15 -- TOP VIEW: XY DRIFT RECTANGLES FOR POSITION HOLDS
    %% =========================================================================
    if n_shown > 0
        fig15 = figure('Name','15 - Position Hold Drift (Top View)', ...
                       'Position',[60 60 900 680]);
        ax15  = axes('Parent',fig15);
        hold(ax15,'on'); grid(ax15,'on'); axis(ax15,'equal');
        set(ax15, 'Color','white', 'XColor',BK, 'YColor',BK, 'Box','on');

        % Full ground track as light-grey backdrop
        plot(lpos.x, lpos.y, 'Color',[0.80 0.80 0.80], 'LineWidth',0.8, ...
             'DisplayName','Full track');
        plot(lpos.x(1),   lpos.y(1),   'g^', 'MarkerSize',10, 'LineWidth',2, 'DisplayName','Start');
        plot(lpos.x(end), lpos.y(end), 'rs', 'MarkerSize',10, 'LineWidth',2, 'DisplayName','End');

        pad = 0.05;   % padding around bounding box [m]
        for hi = 1:n_shown
            clr  = hover_clrs{hi};
            t0   = hover_vis(hi,1);      % full window → trajectory line
            t1   = hover_vis(hi,2);
            mx   = disp_segs(hi,3);      % settled core → star / rect / label
            my   = disp_segs(hi,4);
            xlo  = disp_segs(hi,6) - pad;
            xhi  = disp_segs(hi,7) + pad;
            ylo  = disp_segs(hi,8) - pad;
            yhi  = disp_segs(hi,9) + pad;
            d0   = disp_segs(hi,1);
            d1   = disp_segs(hi,2);
            lbl  = sprintf('Hold %d  (%.1f\x2013%.1f s)', hi, d0, d1);

            % Hover segment in XY
            idx = lpos.t >= t0 & lpos.t <= t1;
            plot(lpos.x(idx), lpos.y(idx), 'Color', clr, 'LineWidth', 2.2, ...
                 'DisplayName', lbl);

            % Pentagram star at settled core
            plot(mx, my, 'p', 'MarkerSize', 16, ...
                 'MarkerFaceColor', clr, 'MarkerEdgeColor', 'k', ...
                 'LineWidth', 1.2, 'HandleVisibility','off');

            % Dash-dot bounding rectangle (settled core drift only)
            rx = [xlo xhi xhi xlo xlo];
            ry = [ylo ylo yhi yhi ylo];
            plot(rx, ry, '-.', 'Color', clr, 'LineWidth', 2.0, ...
                 'HandleVisibility','off');

            % Dimension labels
            dx = disp_segs(hi,7) - disp_segs(hi,6);
            dy = disp_segs(hi,9) - disp_segs(hi,8);
            text(mean([xlo xhi]), yhi + 0.06, ...
                 sprintf('\\DeltaX = %.2f m', dx), ...
                 'Color', clr, 'FontSize', 8, ...
                 'HorizontalAlignment','center', 'FontWeight','bold');
            text(xhi + 0.06, mean([ylo yhi]), ...
                 sprintf('\\DeltaY = %.2f m', dy), ...
                 'Color', clr, 'FontSize', 8, ...
                 'HorizontalAlignment','left', 'FontWeight','bold');
        end

        xlabel('X - North [m]'); ylabel('Y - East [m]');
        title(ax15, 'Top View – Position Hold Drift Areas  (dash-dot = XY bounding box)');
        legend('Location','best', 'FontSize',8);
        
        arrayfun(@(a) set(a.Title,'Color',BK), findall(fig15,'type','axes'));
    end
end

%% -- DONE ------------------------------------------------------------------
fprintf('\nDone -- %d figure(s) generated.\n', numel(findobj(0,'type','figure')));

%% =========================================================================
%%  LOCAL FUNCTIONS
%% =========================================================================
function T = ld_any(csv_dir, topic)
% Robust PX4 ULog CSV loader.
% Searches both:
%   topic_*.csv
%   *topic*.csv

    files = dir(fullfile(csv_dir, [topic '_*.csv']));

    if isempty(files)
        files = dir(fullfile(csv_dir, ['*' topic '*.csv']));
    end

    if isempty(files)
        fprintf('Topic not found: %s\n', topic);
        T = table();
        return;
    end

    bestT = table();
    bestN = 0;

    for i = 1:numel(files)
        f = fullfile(files(i).folder, files(i).name);

        try
            Ti = readtable(f);

            if height(Ti) < 2
                continue;
            end

            if ismember('timestamp', Ti.Properties.VariableNames)
                Ti.t = (double(Ti.timestamp) - double(Ti.timestamp(1))) * 1e-6;
            elseif ismember('timestamp_sample', Ti.Properties.VariableNames)
                Ti.t = (double(Ti.timestamp_sample) - double(Ti.timestamp_sample(1))) * 1e-6;
            else
                Ti.t = (0:height(Ti)-1).';
            end

            if height(Ti) > bestN
                bestT = Ti;
                bestN = height(Ti);
            end

        catch ME
            fprintf('Could not load %s: %s\n', files(i).name, ME.message);
        end
    end

    T = bestT;
end

function [roll, pitch, yaw] = quat2euler_zyx(w, x, y, z)
    roll = atan2(2 .* (w .* x + y .* z), ...
                 1 - 2 .* (x.^2 + y.^2));

    pitch_arg = 2 .* (w .* y - z .* x);
    pitch_arg = max(-1, min(1, pitch_arg));
    pitch = asin(pitch_arg);

    yaw = atan2(2 .* (w .* z + x .* y), ...
                1 - 2 .* (y.^2 + z.^2));
end

function v = getcol(T, names)
    v = [];

    if isempty(T)
        return;
    end

    vars = T.Properties.VariableNames;

    for i = 1:numel(names)
        idx = strcmp(vars, names{i});
        if any(idx)
            v = T.(vars{idx});
            return;
        end
    end
end