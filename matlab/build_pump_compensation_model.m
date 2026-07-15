%% =======================================================================
%  build_pump_compensation_model.m
%  -----------------------------------------------------------------
%  Crée programmatiquement le modèle Simulink pour la co-simulation
%  S7-1500 + Simulink : Compensation volumique de pompe
%
%  Usage : 
%    1. Exécuter init_cosim_pump_compensation.m  (charge les paramètres)
%    2. Exécuter ce script                        (construit le modèle)
%    3. Ouvrir pump_compensation_cosim.slx
%  =======================================================================
fprintf('Construction du modèle Simulink...\n');

modelName = 'pump_compensation_cosim';

% Fermer le modèle s'il est ouvert
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end

% Créer un nouveau modèle
new_system(modelName);
open_system(modelName);

%% -----------------------------------------------------------------------
%  Configuration du Solveur (Fixed-Step Discret)
%  -----------------------------------------------------------------------
set_param(modelName, ...
    'Solver',          'FixedStepDiscrete', ...
    'FixedStep',       num2str(Ts), ...
    'StopTime',        num2str(T_sim), ...
    'SaveOutput',      'on', ...
    'SaveTime',        'on', ...
    'SimulationMode',  'normal');

% Activer le cadencement en temps réel (pour co-simulation)
set_param(modelName, 'EnablePacing', 'on', 'PacingRate', '1');

%% -----------------------------------------------------------------------
%  Créer le sous-système PLANT (Procédé Physique)
%  -----------------------------------------------------------------------
plantSys = [modelName '/Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', plantSys);

% Supprimer les blocs par défaut à l'intérieur
delete_line(plantSys, 'In1/1', 'Out1/1');
delete_block([plantSys '/In1']);
delete_block([plantSys '/Out1']);

% --- Entrée : Commande VFD (0-100%) ---
add_block('simulink/Sources/In1', [plantSys '/CMD_Vitesse']);
set_param([plantSys '/CMD_Vitesse'], 'Position', '[30, 200, 60, 214]');

% --- VFD Transfer Function (1st order) ---
add_block('simulink/Continuous/Transfer Fcn', [plantSys '/VFD_TF']);
set_param([plantSys '/VFD_TF'], ...
    'Numerator',   num2str(K_vfd), ...
    'Denominator', ['[' num2str(tau_vfd) ' 1]'], ...
    'Position',    '[120, 192, 200, 228]');

% --- Saturation VFD ---
add_block('simulink/Discontinuities/Saturation', [plantSys '/VFD_Sat']);
set_param([plantSys '/VFD_Sat'], ...
    'UpperLimit', num2str(omega_max * 100), ...
    'LowerLimit', num2str(omega_min * 100), ...
    'Position',   '[250, 195, 290, 225]');

% --- Pompe : Gain k_pump (vitesse -> débit) ---
add_block('simulink/Math Operations/Gain', [plantSys '/Pump_Gain']);
set_param([plantSys '/Pump_Gain'], ...
    'Gain',     num2str(k_pump * f_max / 100), ...  % Conversion %->Hz->m3/h
    'Position', '[340, 195, 380, 225]');

% --- Transport Delay ---
add_block('simulink/Continuous/Transport Delay', [plantSys '/Pipe_Delay']);
set_param([plantSys '/Pipe_Delay'], ...
    'DelayTime', 'tau_transport', ...
    'Position',  '[430, 195, 490, 225]');

% --- Connexions VFD chain ---
add_line(plantSys, 'CMD_Vitesse/1', 'VFD_TF/1');
add_line(plantSys, 'VFD_TF/1',     'VFD_Sat/1');
add_line(plantSys, 'VFD_Sat/1',    'Pump_Gain/1');
add_line(plantSys, 'Pump_Gain/1',  'Pipe_Delay/1');

% --- Perturbation : Température (From Workspace) ---
add_block('simulink/Sources/From Workspace', [plantSys '/T_Perturb']);
set_param([plantSys '/T_Perturb'], ...
    'VariableName', 'T_perturb', ...
    'Position',     '[30, 60, 130, 90]');

% --- Perturbation : Pression (Sine Wave + Constant) ---
add_block('simulink/Sources/Sine Wave', [plantSys '/P_Sine']);
set_param([plantSys '/P_Sine'], ...
    'Amplitude',  num2str(P_perturb_amplitude), ...
    'Frequency',  num2str(2*pi/P_perturb_period), ...
    'SampleTime', num2str(Ts), ...
    'Position',   '[30, 330, 80, 360]');

add_block('simulink/Sources/Constant', [plantSys '/P_Offset']);
set_param([plantSys '/P_Offset'], ...
    'Value',    num2str(P_amb_nominal), ...
    'Position', '[30, 280, 80, 310]');

add_block('simulink/Math Operations/Sum', [plantSys '/P_Sum']);
set_param([plantSys '/P_Sum'], ...
    'Inputs',   '++', ...
    'Position', '[150, 295, 170, 325]');

add_line(plantSys, 'P_Offset/1', 'P_Sum/1');
add_line(plantSys, 'P_Sine/1',   'P_Sum/2');

% --- Normalisation du Débit (MATLAB Function) ---
add_block('simulink/User-Defined Functions/MATLAB Function', [plantSys '/Normalize_Flow']);
set_param([plantSys '/Normalize_Flow'], 'Position', '[560, 140, 680, 280]');

% --- Densité (MATLAB Function) ---
add_block('simulink/User-Defined Functions/MATLAB Function', [plantSys '/Calc_Density']);
set_param([plantSys '/Calc_Density'], 'Position', '[560, 310, 680, 380]');

% --- Sorties du Plant ---
add_block('simulink/Sinks/Out1', [plantSys '/MES_Temp']);
set_param([plantSys '/MES_Temp'], 'Position', '[800, 68, 830, 82]');

add_block('simulink/Sinks/Out1', [plantSys '/MES_Press']);
set_param([plantSys '/MES_Press'], 'Position', '[800, 303, 830, 317]');

add_block('simulink/Sinks/Out1', [plantSys '/MES_Debit']);
set_param([plantSys '/MES_Debit'], 'Position', '[800, 203, 830, 217]');

add_block('simulink/Sinks/Out1', [plantSys '/MES_Densite']);
set_param([plantSys '/MES_Densite'], 'Position', '[800, 343, 830, 357]');

% --- Sensor Models (1st order low-pass) ---
add_block('simulink/Continuous/Transfer Fcn', [plantSys '/Sensor_T']);
set_param([plantSys '/Sensor_T'], ...
    'Numerator',   '1', ...
    'Denominator', ['[' num2str(tau_PT100) ' 1]'], ...
    'Position',    '[700, 55, 760, 95]');

add_block('simulink/Continuous/Transfer Fcn', [plantSys '/Sensor_P']);
set_param([plantSys '/Sensor_P'], ...
    'Numerator',   '1', ...
    'Denominator', ['[' num2str(tau_Press) ' 1]'], ...
    'Position',    '[700, 290, 760, 330]');

add_block('simulink/Continuous/Transfer Fcn', [plantSys '/Sensor_Q']);
set_param([plantSys '/Sensor_Q'], ...
    'Numerator',   '1', ...
    'Denominator', ['[' num2str(tau_Debit) ' 1]'], ...
    'Position',    '[700, 190, 760, 230]');

% Connect sensor outputs
add_line(plantSys, 'T_Perturb/1', 'Sensor_T/1');
add_line(plantSys, 'Sensor_T/1',  'MES_Temp/1');
add_line(plantSys, 'P_Sum/1',     'Sensor_P/1');
add_line(plantSys, 'Sensor_P/1',  'MES_Press/1');

% Connect Pipe_Delay -> Normalize_Flow and sensors
add_line(plantSys, 'Pipe_Delay/1', 'Normalize_Flow/1');
add_line(plantSys, 'T_Perturb/1',  'Normalize_Flow/2', 'autorouting', 'smart');
add_line(plantSys, 'P_Sum/1',      'Normalize_Flow/3', 'autorouting', 'smart');

% Connect density calculation
add_line(plantSys, 'T_Perturb/1',  'Calc_Density/1', 'autorouting', 'smart');
add_line(plantSys, 'P_Sum/1',      'Calc_Density/2', 'autorouting', 'smart');

%% -----------------------------------------------------------------------
%  Créer le sous-système CONTROLLER (Algorithme — cible S7-1500)
%  -----------------------------------------------------------------------
ctrlSys = [modelName '/Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', ctrlSys);

% Supprimer les blocs par défaut
delete_line(ctrlSys, 'In1/1', 'Out1/1');
delete_block([ctrlSys '/In1']);
delete_block([ctrlSys '/Out1']);

% --- Entrées : mesures capteurs ---
add_block('simulink/Sources/In1', [ctrlSys '/MES_Temp']);
set_param([ctrlSys '/MES_Temp'], 'Position', '[30, 50, 60, 64]');

add_block('simulink/Sources/In1', [ctrlSys '/MES_Press']);
set_param([ctrlSys '/MES_Press'], 'Position', '[30, 120, 60, 134]');

add_block('simulink/Sources/In1', [ctrlSys '/MES_Debit']);
set_param([ctrlSys '/MES_Debit'], 'Position', '[30, 190, 60, 204]');

% --- Consigne normalisée (constante) ---
add_block('simulink/Sources/Constant', [ctrlSys '/Q_norm_SP']);
set_param([ctrlSys '/Q_norm_SP'], ...
    'Value',    num2str(Q_norm_setpoint), ...
    'Position', '[30, 270, 80, 300]');

% --- Calcul de la consigne dynamique (MATLAB Function) ---
add_block('simulink/User-Defined Functions/MATLAB Function', [ctrlSys '/Calc_Setpoint']);
set_param([ctrlSys '/Calc_Setpoint'], 'Position', '[150, 50, 280, 180]');

% --- Filtre passe-bas numérique sur le débit mesuré ---
add_block('simulink/Discrete/Discrete Filter', [ctrlSys '/LP_Filter']);
set_param([ctrlSys '/LP_Filter'], ...
    'Numerator',   num2str(alpha_filter), ...
    'Denominator', ['[1 ' num2str(-(1-alpha_filter)) ']'], ...
    'SampleTime',  num2str(Ts), ...
    'Position',    '[150, 185, 230, 215]');

% --- Erreur (consigne - mesure) ---
add_block('simulink/Math Operations/Sum', [ctrlSys '/Error_Sum']);
set_param([ctrlSys '/Error_Sum'], ...
    'Inputs',   '+-', ...
    'Position', '[350, 130, 370, 160]');

% --- Régulateur PI Discret ---
add_block('simulink/Discrete/Discrete PID Controller', [ctrlSys '/PI_Controller']);
set_param([ctrlSys '/PI_Controller'], ...
    'Controller',       'PI', ...
    'P',                num2str(Kp_init), ...
    'I',                num2str(Ki_init), ...
    'SampleTime',       num2str(Ts), ...
    'AntiWindupMode',   'clamping', ...
    'UpperSaturationLimit', num2str(PI_output_max), ...
    'LowerSaturationLimit', num2str(PI_output_min), ...
    'Position',         '[420, 120, 520, 170]');

% --- Sortie : Commande VFD ---
add_block('simulink/Sinks/Out1', [ctrlSys '/CMD_Vitesse']);
set_param([ctrlSys '/CMD_Vitesse'], 'Position', '[580, 138, 610, 152]');

% --- Connexions internes du contrôleur ---
add_line(ctrlSys, 'MES_Temp/1',      'Calc_Setpoint/1');
add_line(ctrlSys, 'MES_Press/1',     'Calc_Setpoint/2');
add_line(ctrlSys, 'Q_norm_SP/1',     'Calc_Setpoint/3');
add_line(ctrlSys, 'MES_Debit/1',     'LP_Filter/1');
add_line(ctrlSys, 'Calc_Setpoint/1', 'Error_Sum/1');
add_line(ctrlSys, 'LP_Filter/1',     'Error_Sum/2');
add_line(ctrlSys, 'Error_Sum/1',     'PI_Controller/1');
add_line(ctrlSys, 'PI_Controller/1', 'CMD_Vitesse/1');

%% -----------------------------------------------------------------------
%  Connexions Top-Level : Controller <-> Plant
%  -----------------------------------------------------------------------

% Plant outputs -> Controller inputs
add_line(modelName, 'Plant/1', 'Controller/1');   % MES_Temp
add_line(modelName, 'Plant/2', 'Controller/2');   % MES_Press  
add_line(modelName, 'Plant/3', 'Controller/3');   % MES_Debit

% Controller output -> Plant input
add_line(modelName, 'Controller/1', 'Plant/1');   % CMD_Vitesse

%% -----------------------------------------------------------------------
%  Ajouter des Scopes pour la visualisation
%  -----------------------------------------------------------------------
add_block('simulink/Sinks/Scope', [modelName '/Scope_Debit']);
set_param([modelName '/Scope_Debit'], ...
    'NumInputPorts', '2', ...
    'Position', '[800, 140, 840, 180]');

add_block('simulink/Sinks/Scope', [modelName '/Scope_CMD']);
set_param([modelName '/Scope_CMD'], 'Position', '[800, 60, 840, 100]');

add_block('simulink/Sinks/Scope', [modelName '/Scope_TempPress']);
set_param([modelName '/Scope_TempPress'], ...
    'NumInputPorts', '2', ...
    'Position', '[800, 240, 840, 280]');

%% -----------------------------------------------------------------------
%  Ajouter des blocs To Workspace (pour post-traitement)
%  -----------------------------------------------------------------------
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Debit']);
set_param([modelName '/Log_Debit'], ...
    'VariableName', 'log_debit', ...
    'Position',     '[800, 330, 860, 350]');

add_block('simulink/Sinks/To Workspace', [modelName '/Log_CMD']);
set_param([modelName '/Log_CMD'], ...
    'VariableName', 'log_cmd', ...
    'Position',     '[800, 370, 860, 390]');

%% -----------------------------------------------------------------------
%  Layout & Annotations
%  -----------------------------------------------------------------------
% Positionner les sous-systèmes
set_param([modelName '/Plant'],      'Position', '[300, 150, 500, 350]');
set_param([modelName '/Controller'], 'Position', '[100, 150, 250, 350]');

% Ajouter un titre
add_block('built-in/Note', [modelName '/Title']);
set_param([modelName '/Title'], ...
    'Text', sprintf(['Compensation Volumique de Pompe\n' ...
                     'Co-simulation S7-1500 + Simulink via OPC UA\n' ...
                     'Q_norm = %.1f Nm³/h | Ts = %.0f ms'], Q_norm_setpoint, Ts*1000), ...
    'Position', '[100, 20, 500, 60]');

%% -----------------------------------------------------------------------
%  Sauvegarde
%  -----------------------------------------------------------------------
save_system(modelName);
fprintf('\n=== Modèle "%s.slx" créé avec succès ===\n', modelName);
fprintf('  - Sous-système Plant : dynamique VFD + pompe + capteurs\n');
fprintf('  - Sous-système Controller : PI discret + compensation\n');
fprintf('  - Perturbations : T (From Workspace) + P (sinusoide)\n');
fprintf('\n');
fprintf('IMPORTANT : Les blocs MATLAB Function nécessitent une\n');
fprintf('édition manuelle pour y coller le code des équations.\n');
fprintf('Voir les fonctions ci-dessous :\n\n');

%% -----------------------------------------------------------------------
%  Code à coller dans les blocs MATLAB Function
%  -----------------------------------------------------------------------
fprintf('=== Normalize_Flow (dans Plant) ===\n');
fprintf('function Q_norm = fcn(Q_real, T, P)\n');
fprintf('  T_norm = 273.15;\n');
fprintf('  P_norm = 101325;\n');
fprintf('  Q_norm = Q_real * (P / P_norm) * (T_norm / T);\n');
fprintf('end\n\n');

fprintf('=== Calc_Density (dans Plant) ===\n');
fprintf('function rho = fcn(T, P)\n');
fprintf('  R = 8.314;\n');
fprintf('  M_air = 28.97e-3;\n');
fprintf('  rho = P * M_air / (R * T);\n');
fprintf('end\n\n');

fprintf('=== Calc_Setpoint (dans Controller) ===\n');
fprintf('function Q_real_ref = fcn(T_meas, P_meas, Q_norm_sp)\n');
fprintf('  T_norm = 273.15;\n');
fprintf('  P_norm = 101325;\n');
fprintf('  Q_real_ref = Q_norm_sp * (T_meas / T_norm) * (P_norm / P_meas);\n');
fprintf('end\n\n');

fprintf('====================================================\n');
fprintf('Prêt. Ouvrez le modèle avec : open_system(''%s'')\n', modelName);
fprintf('====================================================\n');
