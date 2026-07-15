%% =======================================================================
%  post_analysis_pump_compensation.m
%  -----------------------------------------------------------------
%  Analyse post-simulation : tracé des résultats, calcul des KPIs,
%  vérification des marges de stabilité, et export du rapport.
%
%  Exécuter APRÈS avoir lancé la simulation Simulink.
%  =======================================================================
fprintf('====================================================\n');
fprintf('  Analyse Post-Simulation — Compensation Volumique  \n');
fprintf('====================================================\n\n');

%% -----------------------------------------------------------------------
%  1. Récupération des données de simulation
%  -----------------------------------------------------------------------
% Les signaux sont loggés via les blocs To Workspace
if ~exist('log_debit', 'var') || ~exist('log_cmd', 'var')
    error('Données de simulation absentes. Lancez la simulation d''abord.');
end

if isa(log_debit, 'timeseries')
    t = log_debit.Time;
    Q_measured = log_debit.Data;
    cmd_vfd    = log_cmd.Data;
else
    t = log_debit.time;
    Q_measured = log_debit.signals.values;
    cmd_vfd    = log_cmd.signals.values;
end

fprintf('[Données] %d échantillons, durée = %.0f s\n', length(t), t(end));

%% -----------------------------------------------------------------------
%  2. Calcul des KPIs de Performance
%  -----------------------------------------------------------------------

% --- Erreur de régulation (hors transitoire de démarrage, t > 500s)
idx_steady = t > 500;
if any(idx_steady)
    Q_error_rms = sqrt(mean((Q_norm_setpoint - Q_measured(idx_steady)).^2));
    Q_error_max = max(abs(Q_norm_setpoint - Q_measured(idx_steady)));
else
    Q_error_rms = sqrt(mean((Q_norm_setpoint - Q_measured).^2));
    Q_error_max = max(abs(Q_norm_setpoint - Q_measured));
end
Q_error_pct = (Q_error_rms / Q_norm_setpoint) * 100;

fprintf('\n--- KPIs de Régulation ---\n');
fprintf('  Erreur RMS        : %.4f Nm³/h (%.2f%%)\n', Q_error_rms, Q_error_pct);
fprintf('  Erreur max        : %.4f Nm³/h\n', Q_error_max);

% --- Consommation énergétique simulée ---
% P_elec = P_rated * (N/N_rated)^3 = P_rated * (cmd/100)^3
P_elec_instantaneous = P_rated * (cmd_vfd / 100).^3;
E_total_sim = trapz(t, P_elec_instantaneous) / 3600;  % [Wh]
E_total_sim_kWh = E_total_sim / 1000;

% Extrapolation annuelle
E_annual_sim = E_total_sim_kWh * (hours_year * 3600 / t(end));
cost_annual_sim = E_annual_sim * cost_kWh;

% Comparaison avec fonctionnement constant à 100%
E_annual_100pct = P_rated * hours_year / 1000;
savings_sim = E_annual_100pct * cost_kWh - cost_annual_sim;
savings_sim_pct = (1 - cost_annual_sim / (E_annual_100pct * cost_kWh)) * 100;

fprintf('  Énergie simulée   : %.2f kWh (sur %.0f s)\n', E_total_sim_kWh, t(end));
fprintf('  Énergie annualisée: %.0f kWh/an\n', E_annual_sim);
fprintf('  Économie annuelle : %.0f EUR/an (%.1f%%)\n', savings_sim, savings_sim_pct);

% --- Temps de réponse à 5% (premier échelon) ---
idx_settled = find(abs(Q_error) < 0.05 * Q_norm_setpoint, 1, 'first');
if ~isempty(idx_settled)
    t_settle = t(idx_settled);
    fprintf('  Temps de réponse  : %.1f s (bande ±5%%)\n', t_settle);
else
    fprintf('  Temps de réponse  : non atteint!\n');
end

% --- Dépassement (overshoot) ---
overshoot_pct = (max(Q_measured) - Q_norm_setpoint) / Q_norm_setpoint * 100;
fprintf('  Dépassement       : %.1f%%\n', max(0, overshoot_pct));

%% -----------------------------------------------------------------------
%  3. Tracés de Résultats
%  -----------------------------------------------------------------------
figure('Name', 'Compensation Volumique — Résultats', ...
       'Position', [100, 100, 1200, 800]);

% --- Sous-figure 1 : Débit normalisé ---
subplot(3,1,1);
plot(t, Q_measured, 'b-', 'LineWidth', 1.5); hold on;
yline(Q_norm_setpoint, 'r--', 'LineWidth', 1.5, ...
      'Label', sprintf('Consigne = %.1f Nm³/h', Q_norm_setpoint));
yline(Q_norm_setpoint * 1.05, 'g:', 'LineWidth', 0.8);
yline(Q_norm_setpoint * 0.95, 'g:', 'LineWidth', 0.8);
xlabel('Temps [s]');
ylabel('Débit normalisé [Nm³/h]');
title('Suivi du Débit Normalisé');
legend('Q mesuré', 'Consigne', 'Bande ±5%', 'Location', 'best');
grid on;

% --- Sous-figure 2 : Commande VFD ---
subplot(3,1,2);
plot(t, cmd_vfd, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.5);
hold on;
yline(PI_output_max, 'r--', 'Saturation max');
yline(PI_output_min, 'r--', 'Saturation min');
xlabel('Temps [s]');
ylabel('Commande VFD [%]');
title('Commande du Variateur de Fréquence');
grid on;
ylim([0 110]);

% --- Sous-figure 3 : Puissance instantanée ---
subplot(3,1,3);
plot(t, P_elec_instantaneous, 'Color', [0.47 0.67 0.19], 'LineWidth', 1.5);
hold on;
yline(P_rated, 'r--', sprintf('P_{rated} = %.0f W', P_rated));
xlabel('Temps [s]');
ylabel('Puissance [W]');
title('Consommation Énergétique Instantanée (P \propto N³)');
grid on;

sgtitle(sprintf('Co-simulation S7-1500 + Simulink — Q_{norm} = %.1f Nm³/h, Ts = %.0f ms', ...
        Q_norm_setpoint, Ts*1000), 'FontSize', 14, 'FontWeight', 'bold');

%% -----------------------------------------------------------------------
%  4. Diagramme de Bode (Marges de Stabilité)
%  -----------------------------------------------------------------------
fprintf('\n--- Analyse Fréquentielle ---\n');

% Modèle BO continu linéarisé
s = tf('s');
G_process = K_process / ((tau_vfd*s + 1) * (tau_Debit*s + 1));
G_delay   = exp(-tau_transport * s);   % Approximation de Padé si nécessaire
G_PI      = Kp_init + Ki_init / s;

% Approximation de Padé du retard (ordre 3)
G_delay_pade = pade(G_delay, 3);
G_bo = G_PI * G_process * G_delay_pade;

figure('Name', 'Bode — Boucle Ouverte');
margin(G_bo);
grid on;
title('Diagramme de Bode — Boucle Ouverte (avec retard de Padé)');

[Gm, Pm, Wcg, Wcp] = margin(G_bo);
fprintf('  Marge de gain   : %.1f dB (cible > 6 dB)\n', 20*log10(Gm));
fprintf('  Marge de phase  : %.1f° (cible > 45°)\n', Pm);
fprintf('  Freq. crossover : %.3f rad/s\n', Wcp);

if Pm < 45
    fprintf('  *** ATTENTION : Marge de phase insuffisante! Réduire Kp.\n');
end
if 20*log10(Gm) < 6
    fprintf('  *** ATTENTION : Marge de gain insuffisante! Réduire Kp.\n');
end

%% -----------------------------------------------------------------------
%  5. Résumé Final
%  -----------------------------------------------------------------------
fprintf('\n==================== RÉSUMÉ ====================\n');
fprintf('  Conformité débit  : Erreur RMS = %.2f%% ', Q_error_pct);
if Q_error_pct < 2
    fprintf('(CONFORME < 2%%)\n');
else
    fprintf('(NON CONFORME > 2%%)\n');
end
fprintf('  Stabilité         : PM = %.1f°, GM = %.1f dB\n', Pm, 20*log10(Gm));
fprintf('  Économie énergie  : %.0f EUR/an (%.1f%%)\n', savings_sim, savings_sim_pct);
fprintf('================================================\n');

% Save figures for review
saveas(figure(1), 'results_time_series.png');
saveas(figure(2), 'results_bode.png');
