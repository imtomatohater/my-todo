%% HV Bus Voltage Selection Simulation
% Compares candidate HV battery configurations (30S4P, 38S3P, 39S3P)
% for a solar car to determine if higher HV bus voltage improves efficiency.
%
% Reference: hv_bus_voltage_selection_requirements.md

%% ========================================================================
%  SECTION 1: Clear workspace and define constants
%% ========================================================================
clear; clc; close all;

g = 9.81;           % gravitational acceleration [m/s^2]
Wh_per_MJ = 1e6 / 3600;   % 1 MJ = 277.78 Wh

%% ========================================================================
%  SECTION 2: Define vehicle parameters
%% ========================================================================
m      = 300;   % vehicle mass including driver [kg]
rho    = 1.20;  % air density [kg/m^3]
CdA    = 0.12;  % drag area [m^2]
Crr    = 0.005; % rolling resistance coefficient [-]
eta_mech      = 0.95;  % mechanical drivetrain efficiency [-]
eta_inv_motor = 0.96;  % motor-inverter efficiency [-]
eta_drivetrain = eta_mech * eta_inv_motor;  % combined drivetrain efficiency
P_aux  = 50;    % LV auxiliary average power [W]

%% ========================================================================
%  SECTION 3: Define cell parameters (Molicel M65A)
%% ========================================================================
V_cell_nom    = 3.6;   % nominal cell voltage [V]
V_cell_max    = 4.2;   % maximum charge voltage per cell [V]
V_cell_min    = 2.5;   % absolute minimum cell voltage [V]
Ah_cell       = 6.5;   % cell capacity [Ah]
R_cell        = 0.009; % cell DC internal resistance [Ohm] (9 mOhm typical for M65A)
I_cell_cont   = 15.0;  % maximum continuous cell discharge current [A] (datasheet)
LV_energy_Wh  = 0;     % LV battery energy [Wh] (set to 0 if not counted in 11 MJ)

% SOC case voltages
V_soc_high = V_cell_max;  % High SOC cell voltage [V]
V_soc_mid  = 3.6;         % Mid SOC cell voltage [V]
V_soc_low  = 3.2;         % Low SOC cell voltage [V] (above cut-off for race use)

%% ========================================================================
%  SECTION 4: Define component limits (WaveSculptor 22)
%% ========================================================================
V_bus_cont_limit  = 165;  % WS22 continuous DC bus voltage limit [V]
V_bus_inst_limit  = 175;  % WS22 instantaneous DC bus voltage limit [V]
I_bus_limit       = 122;  % WS22 instantaneous DC bus current limit [A]

V_margin_good       = 5;  % [V] margin threshold for "Good"
V_margin_acceptable = 3;  % [V] margin threshold for "Acceptable"

R_bus_total = 0.005;  % total HV bus resistance [Ohm]
                       % (cables + fuse + contactors + connectors + shunt)
% To split later:
% R_cable = 0.002; R_fuse = 0.001; R_contactor = 0.001;
% R_connector = 0.0005; R_current_sensor = 0.0005;

eta_inverter = eta_inv_motor;  % inverter efficiency (same as inv_motor for now)

energy_limit_MJ = 11;  % regulatory energy limit [MJ]

%% ========================================================================
%  SECTION 5: Define battery candidates
%% ========================================================================
% Each candidate: name, Ns, Np, V_cell_charge_limit, V_cell_nom, V_cell_low_race,
%                 Ah_cell, R_cell, I_cell_cont, LV_energy_Wh

candidates(1).name               = '30S4P';
candidates(1).Ns                 = 30;
candidates(1).Np                 = 4;
candidates(1).V_cell_charge_limit = 4.20;
candidates(1).V_cell_nom         = V_cell_nom;
candidates(1).V_cell_low_race    = V_soc_low;
candidates(1).Ah_cell            = Ah_cell;
candidates(1).R_cell             = R_cell;
candidates(1).I_cell_cont        = I_cell_cont;
candidates(1).LV_energy_Wh       = LV_energy_Wh;

candidates(2).name               = '38S3P';
candidates(2).Ns                 = 38;
candidates(2).Np                 = 3;
candidates(2).V_cell_charge_limit = 4.20;
candidates(2).V_cell_nom         = V_cell_nom;
candidates(2).V_cell_low_race    = V_soc_low;
candidates(2).Ah_cell            = Ah_cell;
candidates(2).R_cell             = R_cell;
candidates(2).I_cell_cont        = I_cell_cont;
candidates(2).LV_energy_Wh       = LV_energy_Wh;

candidates(3).name               = '39S3P';
candidates(3).Ns                 = 39;
candidates(3).Np                 = 3;
candidates(3).V_cell_charge_limit = 4.15;  % reduced to manage overvoltage risk
candidates(3).V_cell_nom         = V_cell_nom;
candidates(3).V_cell_low_race    = V_soc_low;
candidates(3).Ah_cell            = Ah_cell;
candidates(3).R_cell             = R_cell;
candidates(3).I_cell_cont        = I_cell_cont;
candidates(3).LV_energy_Wh       = LV_energy_Wh;

num_candidates = length(candidates);

%% ========================================================================
%  SECTION 6: Define speed, grade, and SOC grid
%% ========================================================================
speeds_kph = 60:5:100;           % [km/h]
grades     = [0, 0.01, 0.03, 0.05];  % road grade as decimal
soc_labels = {'High', 'Mid', 'Low'};
soc_voltages = [V_soc_high, V_soc_mid, V_soc_low];  % [V] per cell

num_speeds  = length(speeds_kph);
num_grades  = length(grades);
num_soc     = length(soc_labels);

%% ========================================================================
%  SECTION 7-9: Loop over candidates and operating conditions
%% ========================================================================

% Pre-allocate result arrays
% Dimensions: [candidate, speed, grade, soc]
results.Wh_km         = zeros(num_candidates, num_speeds, num_grades, num_soc);
results.I_pack        = zeros(num_candidates, num_speeds, num_grades, num_soc);
results.I_cell        = zeros(num_candidates, num_speeds, num_grades, num_soc);
results.P_cell_loss   = zeros(num_candidates, num_speeds, num_grades, num_soc);
results.P_bus_loss    = zeros(num_candidates, num_speeds, num_grades, num_soc);
results.P_inv_loss    = zeros(num_candidates, num_speeds, num_grades, num_soc);
results.P_total_loss  = zeros(num_candidates, num_speeds, num_grades, num_soc);
results.P_dc          = zeros(num_candidates, num_speeds, num_grades, num_soc);
results.pack_cur_ratio = zeros(num_candidates, num_speeds, num_grades, num_soc);
results.cell_cur_ratio = zeros(num_candidates, num_speeds, num_grades, num_soc);

% Per-candidate static metrics
cand_V_pack_high  = zeros(1, num_candidates);
cand_V_pack_mid   = zeros(1, num_candidates);
cand_V_pack_low   = zeros(1, num_candidates);
cand_V_max        = zeros(1, num_candidates);
cand_V_margin     = zeros(1, num_candidates);
cand_HV_energy_Wh = zeros(1, num_candidates);
cand_total_Wh     = zeros(1, num_candidates);
cand_total_MJ     = zeros(1, num_candidates);
cand_margin_class = cell(1, num_candidates);
cand_fail_energy  = false(1, num_candidates);
cand_fail_voltage = false(1, num_candidates);

fprintf('=============================================================\n');
fprintf('  HV Bus Voltage Selection Simulation\n');
fprintf('=============================================================\n\n');

for c = 1:num_candidates
    cand = candidates(c);
    Ns = cand.Ns;
    Np = cand.Np;

    % ---- Static pack metrics ----
    cand_V_pack_high(c) = Ns * soc_voltages(1);
    cand_V_pack_mid(c)  = Ns * soc_voltages(2);
    cand_V_pack_low(c)  = Ns * soc_voltages(3);
    cand_V_max(c)       = Ns * cand.V_cell_charge_limit;
    cand_V_margin(c)    = V_bus_cont_limit - cand_V_max(c);

    % Voltage margin classification
    vm = cand_V_margin(c);
    if vm >= V_margin_good
        cand_margin_class{c} = 'Good';
    elseif vm >= V_margin_acceptable
        cand_margin_class{c} = 'Acceptable - requires review';
    elseif vm >= 0
        cand_margin_class{c} = 'RISKY';
    else
        cand_margin_class{c} = 'NOT ACCEPTABLE';
    end

    % Energy calculation
    cand_HV_energy_Wh(c) = Ns * Np * cand.V_cell_nom * cand.Ah_cell;
    cand_total_Wh(c)     = cand_HV_energy_Wh(c) + cand.LV_energy_Wh;
    cand_total_MJ(c)     = cand_total_Wh(c) * 3600 / 1e6;

    cand_fail_energy(c)  = cand_total_MJ(c) > energy_limit_MJ;
    cand_fail_voltage(c) = cand_V_max(c) > V_bus_cont_limit;

    % ---- Operating point loop ----
    for s = 1:num_speeds
        v_kph = speeds_kph(s);
        v_mps = v_kph / 3.6;

        for gr = 1:num_grades
            grade = grades(gr);

            % Road load forces
            F_aero  = 0.5 * rho * CdA * v_mps^2;
            F_roll  = Crr * m * g;
            F_grade = m * g * grade;
            F_total = F_aero + F_roll + F_grade;

            % Power at wheel and at DC bus
            P_wheel = F_total * v_mps;
            P_dc    = P_wheel / eta_drivetrain + P_aux;

            for soc = 1:num_soc
                V_cell = soc_voltages(soc);
                V_pack = Ns * V_cell;

                % Current calculations
                I_pack = P_dc / V_pack;
                I_cell = I_pack / Np;

                % Loss model
                P_cell_loss  = Ns * Np * I_cell^2 * cand.R_cell;
                P_bus_loss   = I_pack^2 * R_bus_total;
                P_inv_loss   = P_dc * (1 / eta_inverter - 1);
                P_total_loss = P_cell_loss + P_bus_loss + P_inv_loss;

                P_total_from_pack = P_dc + P_cell_loss + P_bus_loss;

                % Wh/km (energy drawn from pack per km)
                Wh_km = P_total_from_pack / v_mps * (1/3600);

                % Current utilization ratios
                pack_cur_ratio = I_pack / I_bus_limit;
                cell_cur_ratio = I_cell / cand.I_cell_cont;

                % Store results
                results.Wh_km(c,s,gr,soc)          = Wh_km;
                results.I_pack(c,s,gr,soc)          = I_pack;
                results.I_cell(c,s,gr,soc)          = I_cell;
                results.P_cell_loss(c,s,gr,soc)     = P_cell_loss;
                results.P_bus_loss(c,s,gr,soc)      = P_bus_loss;
                results.P_inv_loss(c,s,gr,soc)      = P_inv_loss;
                results.P_total_loss(c,s,gr,soc)    = P_total_loss;
                results.P_dc(c,s,gr,soc)            = P_dc;
                results.pack_cur_ratio(c,s,gr,soc)  = pack_cur_ratio;
                results.cell_cur_ratio(c,s,gr,soc)  = cell_cur_ratio;
            end
        end
    end
end

%% ========================================================================
%  SECTION 10: Generate summary table
%% ========================================================================

% Baseline is candidate 1 (30S4P)
baseline_idx = 1;

fprintf('--- Pack Static Properties ---\n');
fprintf('%-12s %6s %4s %8s %8s %8s %8s %8s %10s %10s %10s %8s %10s\n', ...
    'Candidate','Ns','Np','Vmax[V]','Vmid[V]','Vlow[V]', ...
    'Vchg[V]','Vmargin','Energy[Wh]','Energy[MJ]','MarginClass', ...
    'E_fail','V_fail');
fprintf('%s\n', repmat('-',1,120));

for c = 1:num_candidates
    fprintf('%-12s %6d %4d %8.1f %8.1f %8.1f %8.2f %8.2f %10.1f %10.3f  %-30s %6s %6s\n', ...
        candidates(c).name, candidates(c).Ns, candidates(c).Np, ...
        cand_V_pack_high(c), cand_V_pack_mid(c), cand_V_pack_low(c), ...
        cand_V_max(c), cand_V_margin(c), ...
        cand_HV_energy_Wh(c), cand_total_MJ(c), ...
        cand_margin_class{c}, ...
        bool2str(cand_fail_energy(c)), bool2str(cand_fail_voltage(c)));
end

fprintf('\n--- Energy Relative to Baseline (%s) ---\n', candidates(baseline_idx).name);
for c = 1:num_candidates
    dE = cand_HV_energy_Wh(c) - cand_HV_energy_Wh(baseline_idx);
    if dE < 0
        fprintf('  %s: Storage PENALTY = %.1f Wh (%.1f%% less than baseline)\n', ...
            candidates(c).name, -dE, -dE/cand_HV_energy_Wh(baseline_idx)*100);
    elseif dE > 0
        fprintf('  %s: Storage GAIN   = %.1f Wh (%.1f%% more than baseline)\n', ...
            candidates(c).name, dE, dE/cand_HV_energy_Wh(baseline_idx)*100);
    else
        fprintf('  %s: Same as baseline\n', candidates(c).name);
    end
end

% Operating point summary: 85 km/h, mid SOC, flat road
fprintf('\n--- Operating Point Summary: 85 km/h, Mid SOC, Flat Road ---\n');
s_idx  = find(speeds_kph == 85);
gr_idx = find(grades == 0);
soc_idx = 2;  % Mid SOC

if isempty(s_idx), s_idx = 6; end  % fallback to closest

fprintf('%-12s %10s %10s %10s %10s %12s %12s %12s %12s %8s %8s\n', ...
    'Candidate','V_pack[V]','I_pack[A]','I_cell[A]', ...
    'Wh/km','P_cell[W]','P_bus[W]','P_inv[W]','P_tot_loss[W]', ...
    'Ipk_ratio','Icell_ratio');
fprintf('%s\n', repmat('-',1,120));

for c = 1:num_candidates
    V_pk = candidates(c).Ns * soc_voltages(soc_idx);
    fprintf('%-12s %10.1f %10.2f %10.2f %10.3f %12.1f %12.1f %12.1f %12.1f %8.3f %8.3f\n', ...
        candidates(c).name, V_pk, ...
        results.I_pack(c, s_idx, gr_idx, soc_idx), ...
        results.I_cell(c, s_idx, gr_idx, soc_idx), ...
        results.Wh_km(c, s_idx, gr_idx, soc_idx), ...
        results.P_cell_loss(c, s_idx, gr_idx, soc_idx), ...
        results.P_bus_loss(c, s_idx, gr_idx, soc_idx), ...
        results.P_inv_loss(c, s_idx, gr_idx, soc_idx), ...
        results.P_total_loss(c, s_idx, gr_idx, soc_idx), ...
        results.pack_cur_ratio(c, s_idx, gr_idx, soc_idx), ...
        results.cell_cur_ratio(c, s_idx, gr_idx, soc_idx));
end

% Wh/km improvement relative to baseline at target cruise (80-95 km/h, mid SOC, flat)
fprintf('\n--- Wh/km at 80-95 km/h, Mid SOC, Flat Road (vs baseline %s) ---\n', ...
    candidates(baseline_idx).name);
target_speeds_kph = 80:5:95;
fprintf('%-12s', 'Candidate');
for spd = target_speeds_kph
    fprintf('  %5d km/h', spd);
end
fprintf('\n');
fprintf('%s\n', repmat('-',1,12 + length(target_speeds_kph)*12));

for c = 1:num_candidates
    fprintf('%-12s', candidates(c).name);
    for spd = target_speeds_kph
        s_i = find(speeds_kph == spd);
        Wh_c  = results.Wh_km(c, s_i, gr_idx, soc_idx);
        Wh_b  = results.Wh_km(baseline_idx, s_i, gr_idx, soc_idx);
        pct   = (Wh_c - Wh_b) / Wh_b * 100;
        if c == baseline_idx
            fprintf('  %5.3f Wh/km', Wh_c);
        else
            fprintf('  %+.2f%%     ', pct);
        end
    end
    fprintf('\n');
end

% Hard fail and risk review summary
fprintf('\n--- Constraint Check Summary ---\n');
fprintf('%-12s %12s %15s %15s %15s %15s\n', ...
    'Candidate','V_margin_ok','I_pack_ok@85kph','I_cell_ok@85kph','Energy_ok','OVERALL');
fprintf('%s\n', repmat('-',1,90));

for c = 1:num_candidates
    vm  = cand_V_margin(c);
    ip  = results.I_pack(c, s_idx, gr_idx, soc_idx);
    ic  = results.I_cell(c, s_idx, gr_idx, soc_idx);
    ok_v  = vm >= 0 && cand_V_max(c) <= V_bus_cont_limit;
    ok_ip = ip <= I_bus_limit;
    ok_ic = ic <= candidates(c).I_cell_cont;
    ok_e  = ~cand_fail_energy(c);
    overall_pass = ok_v && ok_ip && ok_ic && ok_e;
    fprintf('%-12s %12s %15s %15s %15s %15s\n', ...
        candidates(c).name, ...
        pass_str(ok_v), pass_str(ok_ip), pass_str(ok_ic), pass_str(ok_e), ...
        pass_str(overall_pass));
end

%% ========================================================================
%  SECTION 11: Generate plots
%% ========================================================================

colors = lines(num_candidates);
cand_names = {candidates.name};

% ---- Plot 1: Wh/km vs speed at flat road, Mid SOC ----
figure('Name','Plot1: Wh/km vs Speed (Flat, Mid SOC)', 'Position',[50 600 700 420]);
hold on; grid on;
for c = 1:num_candidates
    plot(speeds_kph, results.Wh_km(c,:,1,2), '-o', ...
        'Color', colors(c,:), 'LineWidth', 1.8, 'DisplayName', cand_names{c});
end
xlabel('Speed [km/h]'); ylabel('Energy consumption [Wh/km]');
title('Wh/km vs Speed — Flat Road, Mid SOC');
legend('Location','northwest'); xlim([min(speeds_kph) max(speeds_kph)]);
hold off;

% ---- Plot 2: Wh/km vs speed at 3% grade, Mid SOC ----
gr3_idx = find(grades == 0.03);
figure('Name','Plot2: Wh/km vs Speed (3% Grade, Mid SOC)', 'Position',[770 600 700 420]);
hold on; grid on;
for c = 1:num_candidates
    plot(speeds_kph, results.Wh_km(c,:,gr3_idx,2), '-o', ...
        'Color', colors(c,:), 'LineWidth', 1.8, 'DisplayName', cand_names{c});
end
xlabel('Speed [km/h]'); ylabel('Energy consumption [Wh/km]');
title('Wh/km vs Speed — 3% Grade, Mid SOC');
legend('Location','northwest'); xlim([min(speeds_kph) max(speeds_kph)]);
hold off;

% ---- Plot 3: Pack current vs speed (Flat, Mid SOC) ----
figure('Name','Plot3: Pack Current vs Speed', 'Position',[50 100 700 420]);
hold on; grid on;
for c = 1:num_candidates
    plot(speeds_kph, results.I_pack(c,:,1,2), '-s', ...
        'Color', colors(c,:), 'LineWidth', 1.8, 'DisplayName', cand_names{c});
end
yline(I_bus_limit, 'r--', 'LineWidth', 1.5, 'DisplayName', sprintf('WS22 limit (%d A)', I_bus_limit));
xlabel('Speed [km/h]'); ylabel('Pack current [A]');
title('Pack Current vs Speed — Flat Road, Mid SOC');
legend('Location','northwest'); xlim([min(speeds_kph) max(speeds_kph)]);
hold off;

% ---- Plot 4: Voltage margin bar chart ----
figure('Name','Plot4: Voltage Margin', 'Position',[770 100 700 420]);
bar_colors = zeros(num_candidates, 3);
for c = 1:num_candidates
    vm = cand_V_margin(c);
    if vm >= V_margin_good
        bar_colors(c,:) = [0.18 0.63 0.18];    % green
    elseif vm >= V_margin_acceptable
        bar_colors(c,:) = [1.0 0.75 0.0];       % amber
    elseif vm >= 0
        bar_colors(c,:) = [0.9 0.3 0.0];        % orange-red
    else
        bar_colors(c,:) = [0.8 0.0 0.0];        % red
    end
end
bh = bar(cand_V_margin, 'FaceColor', 'flat');
bh.CData = bar_colors;
set(gca, 'XTickLabel', cand_names);
yline(V_margin_good,       'g--', '5 V (Good)', 'LineWidth', 1.5);
yline(V_margin_acceptable, 'y--', '3 V (Min acceptable)', 'LineWidth', 1.5);
yline(0, 'r--', '0 V (Hard fail)', 'LineWidth', 1.5);
xlabel('Battery Candidate'); ylabel('Voltage margin to 165 V [V]');
title('Voltage Margin to WS22 Continuous Limit (165 V)');
grid on; hold off;

% ---- Plot 5 (summary pass/fail) is text-based — already printed above ----

% ---- Plot 6: Cell current vs speed (Flat, Mid SOC) ----
figure('Name','Plot6: Cell Current vs Speed', 'Position',[1490 600 700 420]);
hold on; grid on;
for c = 1:num_candidates
    plot(speeds_kph, results.I_cell(c,:,1,2), '-^', ...
        'Color', colors(c,:), 'LineWidth', 1.8, 'DisplayName', cand_names{c});
end
yline(I_cell_cont, 'r--', 'LineWidth', 1.5, 'DisplayName', sprintf('Cell limit (%.0f A)', I_cell_cont));
xlabel('Speed [km/h]'); ylabel('Cell current [A]');
title('Cell Current vs Speed — Flat Road, Mid SOC');
legend('Location','northwest'); xlim([min(speeds_kph) max(speeds_kph)]);
hold off;

% ---- Plot 7: Cell current utilization ratio vs speed ----
figure('Name','Plot7: Cell Current Utilization Ratio', 'Position',[1490 100 700 420]);
hold on; grid on;
for c = 1:num_candidates
    plot(speeds_kph, results.cell_cur_ratio(c,:,1,2)*100, '-d', ...
        'Color', colors(c,:), 'LineWidth', 1.8, 'DisplayName', cand_names{c});
end
yline(100, 'r--', 'LineWidth', 1.5, 'DisplayName', '100% (cell limit)');
xlabel('Speed [km/h]'); ylabel('Cell current utilization [%]');
title('Cell Current Utilization vs Speed — Flat Road, Mid SOC');
legend('Location','northwest'); xlim([min(speeds_kph) max(speeds_kph)]);
hold off;

% ---- Plot 8: Storage energy comparison bar chart ----
figure('Name','Plot8: Storage Energy Comparison', 'Position',[50 600 500 400]);
bh8 = bar(cand_HV_energy_Wh / 1000);  % in kWh
set(gca, 'XTickLabel', cand_names);
yline(energy_limit_MJ * Wh_per_MJ / 1000, 'r--', 'LineWidth', 1.5, ...
    'DisplayName', sprintf('%.0f MJ limit', energy_limit_MJ));
xlabel('Battery Candidate'); ylabel('HV Pack Energy [kWh]');
title('HV Pack Nominal Storage Energy Comparison');
grid on;

% ---- Plot 9: Loss breakdown stacked bar at 85 km/h, Mid SOC, Flat ----
figure('Name','Plot9: Loss Breakdown at 85 km/h', 'Position',[570 600 600 420]);
loss_data = zeros(num_candidates, 3);
for c = 1:num_candidates
    loss_data(c,1) = results.P_cell_loss(c, s_idx, 1, 2);
    loss_data(c,2) = results.P_bus_loss(c, s_idx, 1, 2);
    loss_data(c,3) = results.P_inv_loss(c, s_idx, 1, 2);
end
bh9 = bar(loss_data, 'stacked');
set(gca, 'XTickLabel', cand_names);
legend({'Cell IR loss', 'Bus loss', 'Inverter/motor loss'}, 'Location','northeast');
xlabel('Battery Candidate'); ylabel('Power loss [W]');
title('Loss Breakdown — 85 km/h, Mid SOC, Flat Road');
grid on;

% ---- Plot 10: Wh/km heatmap (speed x grade) for each candidate, Mid SOC ----
for c = 1:num_candidates
    figure('Name', sprintf('Plot10: Wh/km Heatmap — %s, Mid SOC', candidates(c).name), ...
        'Position', [50+c*60 200+c*30 600 380]);
    hmap_data = squeeze(results.Wh_km(c, :, :, 2))';  % [grade x speed]
    imagesc(speeds_kph, grades*100, hmap_data);
    colorbar; colormap('jet');
    xlabel('Speed [km/h]'); ylabel('Road grade [%]');
    title(sprintf('Wh/km Heatmap — %s, Mid SOC', candidates(c).name));
    set(gca, 'YDir', 'normal');
    xticks(speeds_kph); yticks(grades*100);
end

%% ========================================================================
%  SECTION 12: Print decision guidance
%% ========================================================================

fprintf('\n=============================================================\n');
fprintf('  DECISION GUIDANCE\n');
fprintf('=============================================================\n');

% Evaluate each non-baseline candidate against decision criteria
for c = 2:num_candidates
    fprintf('\n--- Evaluating %s vs baseline %s ---\n', ...
        candidates(c).name, candidates(baseline_idx).name);

    % Criterion 1: Voltage hard fail
    fail_v = cand_V_max(c) > V_bus_cont_limit;
    fprintf('  [1] Voltage hard fail (Vmax > 165V):    %s  (Vmax=%.2f V, margin=%.2f V)\n', ...
        bool2str_yn(~fail_v), cand_V_max(c), cand_V_margin(c));

    % Criterion 2: Energy hard fail
    fprintf('  [2] Energy within 11 MJ limit:          %s  (%.3f MJ)\n', ...
        bool2str_yn(~cand_fail_energy(c)), cand_total_MJ(c));

    % Criterion 3: Current limits at 85 km/h, 5% grade, low SOC
    gr5_idx  = find(grades == 0.05);
    soc_low_idx = 3;
    ip_worst = results.I_pack(c, s_idx, gr5_idx, soc_low_idx);
    ic_worst = results.I_cell(c, s_idx, gr5_idx, soc_low_idx);
    ok_ip = ip_worst <= I_bus_limit;
    ok_ic = ic_worst <= candidates(c).I_cell_cont;
    fprintf('  [3] Pack current ok at 85kph/5%%/LowSOC: %s  (%.1f A vs limit %.0f A)\n', ...
        bool2str_yn(ok_ip), ip_worst, I_bus_limit);
    fprintf('      Cell current ok at 85kph/5%%/LowSOC: %s  (%.2f A vs limit %.0f A)\n', ...
        bool2str_yn(ok_ic), ic_worst, candidates(c).I_cell_cont);

    % Criterion 4: Wh/km improvement at 80-95 km/h, mid SOC, flat
    avg_pct_improvement = 0;
    count_cruise = 0;
    for spd = 80:5:95
        s_i = find(speeds_kph == spd);
        Wh_c = results.Wh_km(c, s_i, 1, 2);
        Wh_b = results.Wh_km(baseline_idx, s_i, 1, 2);
        avg_pct_improvement = avg_pct_improvement + (Wh_b - Wh_c)/Wh_b * 100;
        count_cruise = count_cruise + 1;
    end
    avg_pct_improvement = avg_pct_improvement / count_cruise;
    sufficient_efficiency = avg_pct_improvement >= 1.0;
    fprintf('  [4] Wh/km improvement at cruise (>1%%):  %s  (avg %.2f%% improvement)\n', ...
        bool2str_yn(sufficient_efficiency), avg_pct_improvement);

    % Criterion 5: Storage penalty
    storage_penalty_Wh = cand_HV_energy_Wh(baseline_idx) - cand_HV_energy_Wh(c);
    fprintf('  [5] Storage penalty vs baseline:        %.1f Wh (%.1f%%)\n', ...
        storage_penalty_Wh, storage_penalty_Wh/cand_HV_energy_Wh(baseline_idx)*100);

    % Criterion 6: Voltage margin classification
    risky_v = cand_V_margin(c) < V_margin_acceptable;
    fprintf('  [6] Voltage margin classification:      %s\n', cand_margin_class{c});

    % Overall recommendation
    all_hard_pass = ~fail_v && ~cand_fail_energy(c) && ok_ip && ok_ic;
    fprintf('\n  RECOMMENDATION for %s:\n', candidates(c).name);
    if ~all_hard_pass
        fprintf('  -> REJECTED: Fails one or more hard constraints.\n');
    elseif risky_v
        fprintf('  -> REQUIRES REVIEW: Voltage margin is risky. Consider reducing charge voltage.\n');
    elseif sufficient_efficiency && avg_pct_improvement >= 1.0
        fprintf('  -> PROMISING: %.2f%% Wh/km improvement at cruise with acceptable margins.\n', ...
            avg_pct_improvement);
        fprintf('     Needs route simulation or dynamometer validation to confirm net benefit.\n');
    else
        fprintf('  -> NOT RECOMMENDED: Efficiency gain (%.2f%%) does not justify storage penalty (%.1f Wh).\n', ...
            avg_pct_improvement, storage_penalty_Wh);
    end
end

fprintf('\n--- Final Summary ---\n');
fprintf('Baseline: %s (%.1f Wh, %.3f MJ)\n', ...
    candidates(baseline_idx).name, cand_HV_energy_Wh(baseline_idx), cand_total_MJ(baseline_idx));

% Simple final recommendation
best_cand = baseline_idx;
best_reason = 'default baseline';
for c = 2:num_candidates
    fail_v = cand_V_max(c) > V_bus_cont_limit;
    fail_e = cand_fail_energy(c);
    ip_worst = results.I_pack(c, s_idx, find(grades==0.05), 3);
    ic_worst = results.I_cell(c, s_idx, find(grades==0.05), 3);
    ok_ip = ip_worst <= I_bus_limit;
    ok_ic = ic_worst <= candidates(c).I_cell_cont;
    vm    = cand_V_margin(c);
    avg_imp = 0;
    cnt = 0;
    for spd = 80:5:95
        s_i = find(speeds_kph == spd);
        avg_imp = avg_imp + (results.Wh_km(baseline_idx,s_i,1,2) - results.Wh_km(c,s_i,1,2)) ...
            / results.Wh_km(baseline_idx,s_i,1,2) * 100;
        cnt = cnt + 1;
    end
    avg_imp = avg_imp / cnt;
    if ~fail_v && ~fail_e && ok_ip && ok_ic && vm >= V_margin_acceptable && avg_imp >= 1.0
        best_cand = c;
        best_reason = sprintf('%.1f%% Wh/km improvement with %.1f V margin', avg_imp, vm);
    end
end

if best_cand == baseline_idx
    fprintf(['\nFINAL RECOMMENDATION: %s is recommended because the high-voltage\n' ...
             'candidates do not recover the storage energy penalty and/or create voltage margin risk.\n'], ...
        candidates(baseline_idx).name);
else
    fprintf(['\nFINAL RECOMMENDATION: %s is recommended for further testing because\n' ...
             'it reduces Wh/km at 80-95 km/h while maintaining adequate voltage margin.\n' ...
             'Reason: %s\n'], ...
        candidates(best_cand).name, best_reason);
end

fprintf('\nSimulation complete.\n');

%% ========================================================================
%  Helper functions
%% ========================================================================

function s = bool2str(b)
    if b, s = 'YES'; else, s = 'no'; end
end

function s = bool2str_yn(b)
    if b, s = 'PASS'; else, s = 'FAIL'; end
end

function s = pass_str(b)
    if b, s = 'PASS'; else, s = 'FAIL'; end
end
