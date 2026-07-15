%% =======================================================================
%  build_pump_compensation_model.m
%  -----------------------------------------------------------------
%  Crée programmatiquement le modèle Simulink pour la co-simulation
%  S7-1500 + Simulink : Compensation volumique de pompe
%
%  USES ONLY standard Simulink blocks (no MATLAB Function blocks)
%  so that the model can be built fully programmatically.
%
%  Usage : 
%    1. Exécuter init_cosim_pump_compensation.m  (charge les paramètres)
%    2. Exécuter ce script                        (construit le modèle)
%    3. Ouvrir pump_compensation_cosim.slx
%  =======================================================================
fprintf('Construction du modele Simulink...\n');

modelName = 'pump_compensation_cosim';

% Fermer et supprimer le modèle s'il existe
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if exist([modelName '.slx'], 'file')
    delete([modelName '.slx']);
end

% Créer un nouveau modèle
new_system(modelName);
open_system(modelName);

%% -----------------------------------------------------------------------
%  Configuration du Solveur (Fixed-Step Discret)
%  -----------------------------------------------------------------------
set_param(modelName, ...
    'Solver',          'ode3', ...
    'FixedStep',       num2str(Ts), ...
    'StopTime',        num2str(T_sim), ...
    'SaveOutput',      'on', ...
    'SaveTime',        'on', ...
    'SimulationMode',  'normal');

% Désactiver le cadencement en temps réel pour l'analyse locale
% (À réactiver manuellement via l'IHM Simulink pour la co-simulation avec le PLC)
set_param(modelName, 'EnablePacing', 'off', 'PacingRate', '1');

%% =======================================================================
%  PLANT SUBSYSTEM (Procédé Physique)
%  =======================================================================
plantSys = [modelName '/Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', plantSys);

% Supprimer les blocs par défaut à l'intérieur
delete_line(plantSys, 'In1/1', 'Out1/1');
delete_block([plantSys '/In1']);
delete_block([plantSys '/Out1']);

% ---- Entrée : Commande VFD (0-100%) ----
add_block('simulink/Sources/In1', [plantSys '/CMD_Vitesse']);
set_param([plantSys '/CMD_Vitesse'], 'Position', '[30, 200, 60, 214]');

% ---- VFD Transfer Function (1st order) ----
add_block('simulink/Continuous/Transfer Fcn', [plantSys '/VFD_TF']);
set_param([plantSys '/VFD_TF'], ...
    'Numerator',   num2str(K_vfd), ...
    'Denominator', ['[' num2str(tau_vfd) ' 1]'], ...
    'Position',    '[120, 192, 200, 228]');

% ---- Saturation VFD ----
add_block('simulink/Discontinuities/Saturation', [plantSys '/VFD_Sat']);
set_param([plantSys '/VFD_Sat'], ...
    'UpperLimit', num2str(omega_max * 100), ...
    'LowerLimit', num2str(omega_min * 100), ...
    'Position',   '[250, 195, 290, 225]');

% ---- Pompe : Gain (vitesse% -> débit m3/h) ----
add_block('simulink/Math Operations/Gain', [plantSys '/Pump_Gain']);
set_param([plantSys '/Pump_Gain'], ...
    'Gain',     num2str(k_pump * f_max / 100), ...
    'Position', '[340, 195, 380, 225]');

% ---- Transport Delay ----
add_block('simulink/Continuous/Transport Delay', [plantSys '/Pipe_Delay']);
set_param([plantSys '/Pipe_Delay'], ...
    'DelayTime', 'tau_transport', ...
    'Position',  '[430, 195, 490, 225]');

% ---- VFD chain connections ----
add_line(plantSys, 'CMD_Vitesse/1', 'VFD_TF/1');
add_line(plantSys, 'VFD_TF/1',     'VFD_Sat/1');
add_line(plantSys, 'VFD_Sat/1',    'Pump_Gain/1');
add_line(plantSys, 'Pump_Gain/1',  'Pipe_Delay/1');

% ---- Perturbation : Température (From Workspace) ----
add_block('simulink/Sources/From Workspace', [plantSys '/T_Perturb']);
set_param([plantSys '/T_Perturb'], ...
    'VariableName', 'T_perturb', ...
    'Position',     '[30, 60, 130, 90]');

% ---- Perturbation : Pression (Sine Wave + Constant) ----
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

% =========================================================================
% FLOW NORMALIZATION using standard blocks:
%   Q_norm = Q_real * (P / P_norm) * (T_norm / T)
%
% Implemented as:
%   Q_norm = Q_real * P * T_norm / (P_norm * T)
%
% Step 1: Q_real * P  (Product block)
% Step 2: result * T_norm_over_Pnorm  (Gain)
% Step 3: result / T  (Divide block)
% =========================================================================

% Q_real * P_amb
add_block('simulink/Math Operations/Product', [plantSys '/QxP']);
set_param([plantSys '/QxP'], ...
    'Inputs', '**', ...
    'Position', '[560, 185, 590, 235]');

% Gain: T_norm / P_norm
add_block('simulink/Math Operations/Gain', [plantSys '/Tnorm_over_Pnorm']);
set_param([plantSys '/Tnorm_over_Pnorm'], ...
    'Gain', num2str(T_norm / P_norm, '%.10e'), ...
    'Position', '[630, 195, 690, 225]');

% Divide by T: result / T_amb
add_block('simulink/Math Operations/Product', [plantSys '/DivByT']);
set_param([plantSys '/DivByT'], ...
    'Inputs', '*/', ...
    'Position', '[730, 185, 760, 235]');

% Connect flow normalization
add_line(plantSys, 'Pipe_Delay/1', 'QxP/1');
add_line(plantSys, 'P_Sum/1',      'QxP/2', 'autorouting', 'smart');
add_line(plantSys, 'QxP/1',        'Tnorm_over_Pnorm/1');
add_line(plantSys, 'Tnorm_over_Pnorm/1', 'DivByT/1');
add_line(plantSys, 'T_Perturb/1',        'DivByT/2', 'autorouting', 'smart');

% =========================================================================
% DENSITY CALCULATION using standard blocks:
%   rho = P * M_air / (R * T)
%
% Implemented as:
%   rho = P * (M_air / R) / T
% =========================================================================

% Gain: M_air / R
add_block('simulink/Math Operations/Gain', [plantSys '/Mair_over_R']);
set_param([plantSys '/Mair_over_R'], ...
    'Gain', num2str(M_air / R, '%.10e'), ...
    'Position', '[560, 340, 620, 370]');

% Divide by T
add_block('simulink/Math Operations/Product', [plantSys '/Rho_DivT']);
set_param([plantSys '/Rho_DivT'], ...
    'Inputs', '*/', ...
    'Position', '[670, 330, 700, 380]');

% Connect density
add_line(plantSys, 'P_Sum/1',      'Mair_over_R/1', 'autorouting', 'smart');
add_line(plantSys, 'Mair_over_R/1', 'Rho_DivT/1');
add_line(plantSys, 'T_Perturb/1',   'Rho_DivT/2', 'autorouting', 'smart');

% ---- Sensor Models (1st order low-pass) ----
add_block('simulink/Continuous/Transfer Fcn', [plantSys '/Sensor_T']);
set_param([plantSys '/Sensor_T'], ...
    'Numerator',   '1', ...
    'Denominator', ['[' num2str(tau_PT100) ' 1]'], ...
    'Position',    '[250, 55, 310, 95]');

add_block('simulink/Continuous/Transfer Fcn', [plantSys '/Sensor_P']);
set_param([plantSys '/Sensor_P'], ...
    'Numerator',   '1', ...
    'Denominator', ['[' num2str(tau_Press) ' 1]'], ...
    'Position',    '[250, 290, 310, 330]');

add_block('simulink/Continuous/Transfer Fcn', [plantSys '/Sensor_Q']);
set_param([plantSys '/Sensor_Q'], ...
    'Numerator',   '1', ...
    'Denominator', ['[' num2str(tau_Debit) ' 1]'], ...
    'Position',    '[830, 190, 890, 230]');

% ---- Sorties du Plant ----
add_block('simulink/Sinks/Out1', [plantSys '/MES_Temp']);
set_param([plantSys '/MES_Temp'], 'Position', '[380, 68, 410, 82]');

add_block('simulink/Sinks/Out1', [plantSys '/MES_Press']);
set_param([plantSys '/MES_Press'], 'Position', '[380, 303, 410, 317]');

add_block('simulink/Sinks/Out1', [plantSys '/MES_Debit']);
set_param([plantSys '/MES_Debit'], 'Position', '[950, 203, 980, 217]');

add_block('simulink/Sinks/Out1', [plantSys '/MES_Densite']);
set_param([plantSys '/MES_Densite'], 'Position', '[770, 348, 800, 362]');

% Connect sensor outputs to plant outputs
add_line(plantSys, 'T_Perturb/1', 'Sensor_T/1');
add_line(plantSys, 'Sensor_T/1',  'MES_Temp/1');
add_line(plantSys, 'P_Sum/1',     'Sensor_P/1', 'autorouting', 'smart');
add_line(plantSys, 'Sensor_P/1',  'MES_Press/1');
add_line(plantSys, 'DivByT/1',    'Sensor_Q/1');    % Normalized flow -> sensor
add_line(plantSys, 'Sensor_Q/1',  'MES_Debit/1');
add_line(plantSys, 'Rho_DivT/1',  'MES_Densite/1');

%% =======================================================================
%  CONTROLLER SUBSYSTEM (Algorithme — cible S7-1500)
%  =======================================================================
ctrlSys = [modelName '/Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', ctrlSys);

% Supprimer les blocs par défaut
delete_line(ctrlSys, 'In1/1', 'Out1/1');
delete_block([ctrlSys '/In1']);
delete_block([ctrlSys '/Out1']);

% ---- Entrées : mesures capteurs ----
add_block('simulink/Sources/In1', [ctrlSys '/MES_Temp']);
set_param([ctrlSys '/MES_Temp'], 'Position', '[30, 50, 60, 64]');

add_block('simulink/Sources/In1', [ctrlSys '/MES_Press']);
set_param([ctrlSys '/MES_Press'], 'Position', '[30, 120, 60, 134]');

add_block('simulink/Sources/In1', [ctrlSys '/MES_Debit']);
set_param([ctrlSys '/MES_Debit'], 'Position', '[30, 250, 60, 264]');

% ---- Protections contre division par zéro au démarrage (t=0) ----
add_block('simulink/Discontinuities/Saturation', [ctrlSys '/Sat_Tmeas']);
set_param([ctrlSys '/Sat_Tmeas'], ...
    'UpperLimit', '400', ...
    'LowerLimit', '200', ...
    'Position', '[80, 42, 110, 72]');

add_block('simulink/Discontinuities/Saturation', [ctrlSys '/Sat_Pmeas']);
set_param([ctrlSys '/Sat_Pmeas'], ...
    'UpperLimit', '150000', ...
    'LowerLimit', '50000', ...
    'Position', '[80, 112, 110, 142]');

% ---- Consigne normalisée (constante) ----
add_block('simulink/Sources/Constant', [ctrlSys '/Q_norm_SP']);
set_param([ctrlSys '/Q_norm_SP'], ...
    'Value',    num2str(Q_norm_setpoint), ...
    'Position', '[30, 190, 80, 210]');

% =========================================================================
% DYNAMIC SETPOINT using standard blocks:
%   Q_real_ref = Q_norm_sp * (T_meas / T_norm) * (P_norm / P_meas)
%
% Implemented as:
%   Q_real_ref = Q_norm_sp * T_meas * (P_norm / T_norm) / P_meas
%
% Step 1: Q_norm_sp * T_meas  (Product)
% Step 2: result * (P_norm / T_norm)  (Gain)
% Step 3: result / P_meas  (Divide)
% =========================================================================

% Q_norm_sp * T_meas
add_block('simulink/Math Operations/Product', [ctrlSys '/SP_QxT']);
set_param([ctrlSys '/SP_QxT'], ...
    'Inputs', '**', ...
    'Position', '[150, 45, 180, 95]');

% Gain: P_norm / T_norm
add_block('simulink/Math Operations/Gain', [ctrlSys '/Pnorm_over_Tnorm']);
set_param([ctrlSys '/Pnorm_over_Tnorm'], ...
    'Gain', num2str(P_norm / T_norm, '%.10e'), ...
    'Position', '[220, 55, 280, 85]');

% Divide by P_meas
add_block('simulink/Math Operations/Product', [ctrlSys '/SP_DivP']);
set_param([ctrlSys '/SP_DivP'], ...
    'Inputs', '*/', ...
    'Position', '[320, 45, 350, 95]');

% Connect setpoint calculation
add_line(ctrlSys, 'MES_Temp/1',    'Sat_Tmeas/1');
add_line(ctrlSys, 'MES_Press/1',   'Sat_Pmeas/1');
add_line(ctrlSys, 'Q_norm_SP/1',   'SP_QxT/1');
add_line(ctrlSys, 'Sat_Tmeas/1',   'SP_QxT/2');
add_line(ctrlSys, 'SP_QxT/1',      'Pnorm_over_Tnorm/1');
add_line(ctrlSys, 'Pnorm_over_Tnorm/1', 'SP_DivP/1');
add_line(ctrlSys, 'Sat_Pmeas/1',   'SP_DivP/2', 'autorouting', 'smart');

% ---- Filtre passe-bas numérique sur le débit mesuré ----
add_block('simulink/Discrete/Discrete Filter', [ctrlSys '/LP_Filter']);
set_param([ctrlSys '/LP_Filter'], ...
    'Numerator',   num2str(alpha_filter), ...
    'Denominator', ['[1 ' num2str(-(1-alpha_filter)) ']'], ...
    'SampleTime',  num2str(Ts), ...
    'Position',    '[150, 245, 230, 275]');

% ---- Erreur (consigne - mesure) ----
add_block('simulink/Math Operations/Sum', [ctrlSys '/Error_Sum']);
set_param([ctrlSys '/Error_Sum'], ...
    'Inputs',   '+-', ...
    'Position', '[400, 140, 420, 170]');

% ---- Régulateur PI Discret ----
add_block('simulink/Discrete/Discrete PID Controller', [ctrlSys '/PI_Controller']);
set_param([ctrlSys '/PI_Controller'], ...
    'Controller',       'PI', ...
    'P',                num2str(Kp_init), ...
    'I',                num2str(Ki_init), ...
    'SampleTime',       num2str(Ts), ...
    'LimitOutput',      'on', ...
    'AntiWindupMode',   'clamping', ...
    'UpperSaturationLimit', num2str(PI_output_max), ...
    'LowerSaturationLimit', num2str(PI_output_min), ...
    'InitialConditionForIntegrator', num2str(max(PI_output_min, N_operating / f_max * 100)), ...
    'Position',         '[470, 130, 550, 180]');

% ---- Sortie : Commande VFD ----
add_block('simulink/Sinks/Out1', [ctrlSys '/CMD_Vitesse']);
set_param([ctrlSys '/CMD_Vitesse'], 'Position', '[610, 148, 640, 162]');

% ---- Connexions internes du contrôleur ----
add_line(ctrlSys, 'SP_DivP/1',        'Error_Sum/1');
add_line(ctrlSys, 'MES_Debit/1',      'LP_Filter/1');
add_line(ctrlSys, 'LP_Filter/1',      'Error_Sum/2', 'autorouting', 'smart');
add_line(ctrlSys, 'Error_Sum/1',      'PI_Controller/1');
add_line(ctrlSys, 'PI_Controller/1',  'CMD_Vitesse/1');

%% -----------------------------------------------------------------------
%  Connexions Top-Level : Controller <-> Plant
%  -----------------------------------------------------------------------

% Positionner les sous-systèmes d'abord
set_param([modelName '/Plant'],      'Position', '[400, 130, 600, 330]');
set_param([modelName '/Controller'], 'Position', '[100, 130, 300, 330]');

% Plant outputs -> Controller inputs
add_line(modelName, 'Plant/1', 'Controller/1', 'autorouting', 'smart');  % MES_Temp
add_line(modelName, 'Plant/2', 'Controller/2', 'autorouting', 'smart');  % MES_Press
add_line(modelName, 'Plant/3', 'Controller/3', 'autorouting', 'smart');  % MES_Debit

% Controller output -> Plant input
add_line(modelName, 'Controller/1', 'Plant/1', 'autorouting', 'smart');  % CMD_Vitesse

%% -----------------------------------------------------------------------
%  Scopes pour la visualisation
%  -----------------------------------------------------------------------
add_block('simulink/Sinks/Scope', [modelName '/Scope_CMD']);
set_param([modelName '/Scope_CMD'], 'Position', '[700, 60, 740, 100]');

%% -----------------------------------------------------------------------
%  To Workspace (pour post-traitement)
%  -----------------------------------------------------------------------
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Debit']);
set_param([modelName '/Log_Debit'], ...
    'VariableName', 'log_debit', ...
    'Position',     '[700, 330, 760, 350]');
add_line(modelName, 'Plant/3', 'Log_Debit/1', 'autorouting', 'smart');

add_block('simulink/Sinks/To Workspace', [modelName '/Log_CMD']);
set_param([modelName '/Log_CMD'], ...
    'VariableName', 'log_cmd', ...
    'Position',     '[700, 370, 760, 390]');
add_line(modelName, 'Controller/1', 'Log_CMD/1', 'autorouting', 'smart');

%% -----------------------------------------------------------------------
%  Ajouter un titre
%  -----------------------------------------------------------------------
add_block('built-in/Note', [modelName '/Title']);
set_param([modelName '/Title'], ...
    'Text', sprintf(['Compensation Volumique de Pompe\n' ...
                     'Co-simulation S7-1500 + Simulink via OPC UA\n' ...
                     'Q_norm = %.1f Nm3/h | Ts = %.0f ms'], Q_norm_setpoint, Ts*1000), ...
    'Position', '[100, 20, 500, 60]');

%% -----------------------------------------------------------------------
%  Sauvegarde
%  -----------------------------------------------------------------------
save_system(modelName);
fprintf('\n=== Modele "%s.slx" cree avec succes ===\n', modelName);
fprintf('  - Plant : VFD(TF) -> Sat -> Pump(Gain) -> Delay -> Normalize(Product/Divide)\n');
fprintf('  - Controller : Setpoint(Product/Divide) -> Error -> PI(Discrete) -> CMD\n');
fprintf('  - Perturbations : T (From Workspace) + P (Sine+Offset)\n');
fprintf('  - Sensors : 1st order TF on each measurement channel\n');
fprintf('  - All equations implemented with standard Simulink blocks\n');
fprintf('====================================================\n');
