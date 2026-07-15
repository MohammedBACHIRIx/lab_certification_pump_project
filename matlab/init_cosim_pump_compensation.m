%% =======================================================================
%  init_cosim_pump_compensation.m
%  -----------------------------------------------------------------
%  Script d'initialisation — Co-simulation S7-1500 + Simulink
%  Compensation du débit de pompe selon T et P pour mesure d'émissions
%  
%  Exécuter ce script AVANT d'ouvrir le modèle Simulink.
%  Il charge toutes les constantes, paramètres du procédé et gains PI
%  dans le workspace MATLAB.
%  =======================================================================
clear; clc;
fprintf('====================================================\n');
fprintf('  Init : Compensation Volumique Pompe — Co-sim S7  \n');
fprintf('====================================================\n\n');

%% -----------------------------------------------------------------------
%  1. CONSTANTES PHYSIQUES
%  -----------------------------------------------------------------------
R       = 8.314;            % Constante universelle des gaz [J/(mol·K)]
M_air   = 28.97e-3;        % Masse molaire de l'air sec [kg/mol]
T_norm  = 273.15;           % Température normalisée [K] (0°C)
P_norm  = 101325;           % Pression normalisée [Pa] (1 atm)
rho_norm = P_norm * M_air / (R * T_norm);  % ≈ 1.293 kg/m³

fprintf('[Physique] rho_norm = %.4f kg/m³\n', rho_norm);

%% -----------------------------------------------------------------------
%  2. PARAMÈTRES DE L'USINE (À AJUSTER SELON LE SITE)
%  -----------------------------------------------------------------------

% --- Conditions ambiantes nominales ---
T_amb_nominal   = 293.15;   % Température ambiante nominale [K] (20°C)
P_amb_nominal   = 101325;   % Pression ambiante nominale [Pa]

% --- Débit normalisé de consigne ---
Q_norm_setpoint = 2.0;      % Débit normalisé cible [Nm³/h]
                             % (À définir selon le protocole de prélèvement)

% --- Humidité (correction optionnelle) ---
enable_humidity_correction = false;   % true pour activer
phi = 0.5;                           % Humidité relative (0-1)

%% -----------------------------------------------------------------------
%  3. MODÈLE DU VARIATEUR DE FRÉQUENCE (VFD)
%  -----------------------------------------------------------------------
%  G_vfd(s) = K_vfd / (tau_vfd * s + 1)   avec saturation
%  -----------------------------------------------------------------------
K_vfd    = 1.0;              % Gain statique (normalisé)
tau_vfd  = 0.5;              % Constante de temps électromécanique [s]
f_min    = 10;               % Fréquence minimale VFD [Hz]
f_max    = 50;               % Fréquence maximale VFD [Hz]
omega_min = f_min / f_max;   % Limite basse normalisée (0.2 = 20%)
omega_max = 1.0;             % Limite haute normalisée (1.0 = 100%)

fprintf('[VFD]     tau_vfd = %.2f s, plage = [%d - %d] Hz\n', tau_vfd, f_min, f_max);

%% -----------------------------------------------------------------------
%  4. MODÈLE DE LA POMPE CENTRIFUGE
%  -----------------------------------------------------------------------
%  Lois d'affinité :  Q ∝ N,  ΔP ∝ N²,  P_elec ∝ N³
%  -----------------------------------------------------------------------
Q_rated  = 5.0;              % Débit nominal de la pompe [m³/h] @ 50 Hz
N_rated  = 50;               % Vitesse nominale [Hz]
P_rated  = 2.2e3;            % Puissance nominale moteur [W] (2.2 kW)
k_pump   = Q_rated / N_rated; % Coefficient volumétrique [m³/(h·Hz)]

% Calcul du débit réel au point de fonctionnement nominal
Q_real_nominal = Q_norm_setpoint * (T_amb_nominal / T_norm) * (P_norm / P_amb_nominal);
N_operating    = Q_real_nominal / k_pump;  % Fréquence de fonctionnement [Hz]

fprintf('[Pompe]   Q_rated = %.1f m³/h, k_pump = %.4f m³/(h·Hz)\n', Q_rated, k_pump);
fprintf('[Pompe]   Point nominal : Q_real = %.3f m³/h @ %.1f Hz\n', Q_real_nominal, N_operating);

%% -----------------------------------------------------------------------
%  5. MODÈLE DE LA CONDUITE (Transport Delay)
%  -----------------------------------------------------------------------
L_pipe    = 15;              % Longueur de la conduite [m]
D_pipe    = 0.050;           % Diamètre intérieur [m] (DN50)
A_pipe    = pi * (D_pipe/2)^2;  % Section [m²]

% Vitesse du gaz et retard de transport
v_gas_nominal = (Q_real_nominal / 3600) / A_pipe;  % [m/s]
tau_transport = L_pipe / v_gas_nominal;              % [s]

fprintf('[Conduite] L = %d m, D = %d mm, v_gas = %.2f m/s\n', L_pipe, D_pipe*1000, v_gas_nominal);
fprintf('[Conduite] tau_transport = %.2f s  *** RETARD PUR ***\n', tau_transport);

%% -----------------------------------------------------------------------
%  6. MODÈLES DES CAPTEURS (1er ordre + bruit)
%  -----------------------------------------------------------------------

% --- PT100 (Température) ---
tau_PT100     = 3.0;         % Constante de temps [s]
sigma_T       = 0.1;         % Écart-type du bruit [K]
K_PT100       = 1.0;         % Gain (calibré)
% Conversion 4-20mA <-> physique
T_range       = [243.15, 358.15];  % -30°C à +85°C
T_4mA         = T_range(1);
T_20mA        = T_range(2);

% --- Transmetteur de Pression Absolue ---
tau_Press     = 0.08;        % Constante de temps [s]
sigma_P       = 30;          % Écart-type du bruit [Pa]
K_Press       = 1.0;
P_range       = [80000, 120000];   % [Pa]
P_4mA         = P_range(1);
P_20mA        = P_range(2);

% --- Débitmètre (massique thermique) ---
tau_Debit     = 0.8;         % Constante de temps [s]
sigma_Q       = Q_rated * 0.005;  % 0.5% de la pleine échelle
K_Debit       = 1.0;
Q_range       = [0, Q_rated];     % [m³/h]

fprintf('[Capteurs] PT100: tau=%.1fs | Press: tau=%.2fs | Debit: tau=%.1fs\n', ...
        tau_PT100, tau_Press, tau_Debit);

%% -----------------------------------------------------------------------
%  7. FILTRE NUMÉRIQUE PASSE-BAS (Contrôleur discret)
%  -----------------------------------------------------------------------
Ts = 0.1;                   % Période d'échantillonnage du contrôleur [s]
f_cutoff = 1.0;             % Fréquence de coupure du filtre [Hz]
alpha_filter = Ts / (Ts + 1/(2*pi*f_cutoff));  % Coefficient EMA

fprintf('[Filtre]  Ts = %.3f s, f_cutoff = %.1f Hz, alpha = %.4f\n', ...
        Ts, f_cutoff, alpha_filter);

%% -----------------------------------------------------------------------
%  8. RÉGLAGE INITIAL DU RÉGULATEUR PI (Ziegler-Nichols modifié)
%  -----------------------------------------------------------------------
%  Modèle BO simplifié :
%    G_bo(s) = K_process / ((tau_vfd*s+1)(tau_sensor*s+1)) * exp(-tau_tr*s)
%  -----------------------------------------------------------------------
K_process  = K_vfd * k_pump;        % Gain statique du procédé
tau_eq     = tau_vfd + tau_Debit;    % Constante de temps équivalente

% Limite de stabilité imposée par le retard de transport
Kp_max_stable = 1 / (2 * tau_transport * K_process);

% Ziegler-Nichols pour système avec retard pur
Kp_zn = 0.9 * tau_eq / (K_process * tau_transport);
Ti_init = 3.3 * tau_transport;       % Temps intégral [s]

% Clamper Kp à 70% de la limite de stabilité si Z-N dépasse
if Kp_zn >= Kp_max_stable
    Kp_init = 0.7 * Kp_max_stable;   % Marge de sécurité 30%
    fprintf('\n[PI Init] WARNING: Z-N Kp (%.4f) > Kp_max_stable (%.4f)\n', Kp_zn, Kp_max_stable);
    fprintf('[PI Init] Kp clampé à 0.7 * Kp_max = %.4f (delay-dominant process)\n', Kp_init);
else
    Kp_init = Kp_zn;
end
Ki_init = Kp_init / Ti_init;         % Gain intégral

fprintf('[PI Init] Kp = %.4f, Ti = %.2f s, Ki = %.6f\n', Kp_init, Ti_init, Ki_init);
fprintf('[PI Init] Kp_max_stable = %.4f (marge = %.0f%%)\n', ...
        Kp_max_stable, (1 - Kp_init/Kp_max_stable)*100);
fprintf('[PI Init] (À affiner avec pidTuner ou PID_Compact Tuning)\n');

% Limites d'Anti-Windup
PI_output_min = omega_min * 100;  % 20%
PI_output_max = omega_max * 100;  % 100%

%% -----------------------------------------------------------------------
%  9. PERTURBATIONS RÉALISTES (Test de Robustesse)
%  -----------------------------------------------------------------------
%  Définition de profils temporels pour signaux de perturbation

% Simulation totale
T_sim = 3600;                % Durée de simulation [s] (1 heure)

% --- Profil de Température ---
%  Scénario : montée de 15°C à 35°C sur 30 min, puis échelon -5°C (porte)
T_perturb.time   = [0, 1800, 1801, 2400, 2401, T_sim]';
T_perturb.values = [288.15, 308.15, 308.15, 303.15, 303.15, 313.15]';
%                    15°C    35°C    35°C    30°C    30°C    40°C

% --- Profil de Pression ---
%  Scénario : variation barométrique sinusoïdale +/-2 kPa
P_perturb_amplitude = 2000;  % [Pa]
P_perturb_period    = 3600;  % [s] (1 cycle sur la durée de sim)
% Sera généré comme : P_amb_nominal + amplitude * sin(2*pi*t/period)

fprintf('[Perturb] T : %d°C -> %d°C (rampe 30min) + échelon\n', ...
        T_perturb.values(1)-273.15, T_perturb.values(2)-273.15);
fprintf('[Perturb] P : %.0f +/- %.0f Pa (sinusoide)\n', ...
        P_amb_nominal, P_perturb_amplitude);

%% -----------------------------------------------------------------------
% 10. CONFIGURATION OPC UA (Co-simulation avec S7-1500)
%  -----------------------------------------------------------------------
OPC_UA.ServerURL   = 'opc.tcp://192.168.0.1:4840';
OPC_UA.Namespace   = 3;     % Namespace index for user-defined variables
OPC_UA.DB_Number   = 10;    % DB_Simulation number in TIA Portal

% Node IDs dans le DB_Simulation
OPC_UA.Nodes.CMD_Vitesse = '"DB_Simulation".CMD_Vitesse';
OPC_UA.Nodes.CMD_Enable  = '"DB_Simulation".CMD_Enable';
OPC_UA.Nodes.MES_Temp    = '"DB_Simulation".MES_Temp';
OPC_UA.Nodes.MES_Press   = '"DB_Simulation".MES_Press';
OPC_UA.Nodes.MES_Debit   = '"DB_Simulation".MES_Debit';
OPC_UA.Nodes.MES_Densite = '"DB_Simulation".MES_Densite';

fprintf('\n[OPC UA]  Server: %s\n', OPC_UA.ServerURL);
fprintf('[OPC UA]  DB%d — %d variables configurées\n', ...
        OPC_UA.DB_Number, numel(fieldnames(OPC_UA.Nodes)));

%% -----------------------------------------------------------------------
% 11. CALCUL OPEX — Retour sur Investissement Énergétique
%  -----------------------------------------------------------------------
cost_kWh   = 0.15;           % Coût de l'énergie [EUR/kWh]
hours_year = 8760;            % Heures/an (fonctionnement 24/7)

% Sans compensation : pompe tourne à 100%
P_elec_full = P_rated;
E_annual_full = P_elec_full * hours_year / 1000;  % [kWh/an]
cost_full = E_annual_full * cost_kWh;

% Avec compensation : vitesse moyenne estimée à ~75% nominal
N_avg_ratio  = 0.75;
P_elec_comp  = P_rated * N_avg_ratio^3;  % Loi d'affinité P proportionnelle N^3
E_annual_comp = P_elec_comp * hours_year / 1000;
cost_comp = E_annual_comp * cost_kWh;

savings_annual = cost_full - cost_comp;
savings_pct    = (1 - N_avg_ratio^3) * 100;

fprintf('\n====== BILAN OPEX ======\n');
fprintf('  Sans compensation : %.0f kWh/an -> %.0f EUR/an\n', E_annual_full, cost_full);
fprintf('  Avec compensation : %.0f kWh/an -> %.0f EUR/an\n', E_annual_comp, cost_comp);
fprintf('  Economie annuelle : %.0f EUR/an (%.1f%%)\n', savings_annual, savings_pct);
fprintf('========================\n');

%% -----------------------------------------------------------------------
% 12. VÉRIFICATION DE COHÉRENCE
%  -----------------------------------------------------------------------
fprintf('\n--- Vérification de cohérence ---\n');

% Le débit réel nominal doit être < Q_rated
assert(Q_real_nominal < Q_rated, ...
    'ERREUR: Q_real_nominal (%.2f) dépasse Q_rated (%.2f)! Pompe sous-dimensionnée.', ...
    Q_real_nominal, Q_rated);
fprintf('  OK : Q_real_nominal (%.2f) < Q_rated (%.2f)\n', Q_real_nominal, Q_rated);

% La fréquence de fonctionnement doit être dans la plage du VFD
assert(N_operating >= f_min && N_operating <= f_max, ...
    'ERREUR: N_operating (%.1f Hz) hors plage VFD [%d-%d Hz]!', ...
    N_operating, f_min, f_max);
fprintf('  OK : N_operating (%.1f Hz) dans plage VFD [%d-%d Hz]\n', N_operating, f_min, f_max);

% Vérification critère de stabilité (retard vs gain)
% (Kp_max_stable déjà calculé en section 8, Kp clampé si nécessaire)
stability_margin_pct = (1 - Kp_init / Kp_max_stable) * 100;
fprintf('  OK : Kp (%.4f) < Kp_max_stable (%.4f) — Marge %.0f%%\n', ...
        Kp_init, Kp_max_stable, stability_margin_pct);

% Shannon: Ts doit être <= tau_transport / 5
assert(Ts <= tau_transport / 5, ...
    'ERREUR: Ts (%.3f) trop grand par rapport à tau_transport (%.2f)!', ...
    Ts, tau_transport);
fprintf('  OK : Ts (%.3f s) << tau_transport (%.2f s) — Shannon OK\n', Ts, tau_transport);

fprintf('\n=== Tous les paramètres sont cohérents. Prêt pour la simulation. ===\n');
fprintf('   -> Ouvrez le modèle Simulink : pump_compensation_cosim.slx\n');
fprintf('====================================================\n');
