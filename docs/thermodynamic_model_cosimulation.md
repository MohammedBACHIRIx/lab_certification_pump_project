# Modèle Thermodynamique Détaillé — Compensation de Débit pour Mesure d'Émissions

> [!NOTE]
> Suite de la conversation Gemini. Ce document détaille les équations thermodynamiques du sous-système **Plant** (procédé) pour la co-simulation TIA Portal S7-1500 + MATLAB/Simulink via OPC UA.

---

## 1. Fondements Physiques

### 1.1 Loi des Gaz Parfaits

Pour un gaz idéal à l'équilibre thermodynamique :

```
P·V = n·R·T
```

| Symbole | Grandeur | Unité SI |
|---------|----------|----------|
| P | Pression absolue | Pa |
| V | Volume | m³ |
| n | Quantité de matière | mol |
| R | Constante universelle des gaz | 8.314 J/(mol·K) |
| T | Température absolue | K |

### 1.2 Relation de Densité

La densité massique du gaz dépend directement de T et P :

```
ρ(T, P) = P · M / (R · T)
```

Où **M** = masse molaire de l'air ≈ **28.97 × 10⁻³ kg/mol**

### 1.3 Conditions Normalisées (ISO 10780 / EN 15259)

| Paramètre | Valeur normalisée |
|-----------|-------------------|
| T_norm | 273.15 K (0°C) |
| P_norm | 101325 Pa (1 atm) |
| ρ_norm (air sec) | 1.293 kg/m³ |

---

## 2. Équation de Compensation Volumique

### 2.1 Relation Fondamentale

Le débit normalisé **Q_norm** est lié au débit réel **Q_real** par :

```
Q_norm = Q_real × (P_real / P_norm) × (T_norm / T_real)
```

### 2.2 Consigne Dynamique du Contrôleur

Le contrôleur PID doit calculer en temps réel le débit réel de référence pour maintenir un débit normalisé constant :

```
Q_real_ref = Q_norm_setpoint × (T_real / T_norm) × (P_norm / P_real)
```

**Concrètement** : si T augmente → le gaz se dilate → il faut pomper plus vite pour compenser.

### 2.3 Correction d'Humidité (Optionnelle, EN 14181)

Pour une précision accrue, la pression partielle de vapeur d'eau réduit la pression effective du gaz sec :

```
P_dry = P_real - φ · P_sat(T_real)
```

Où :
- **φ** : humidité relative (0 à 1)
- **P_sat(T)** : pression de vapeur saturante (formule d'Antoine simplifiée) :

```
P_sat(T) = 610.78 × exp(17.27 × (T - 273.15) / (T - 35.85))    [Pa, T en K]
```

Le débit compensé avec humidité devient :

```
Q_real_ref = Q_norm_setpoint × (T_real / T_norm) × (P_norm / P_dry)
```

---

## 3. Modèle du Sous-système Plant (Simulink)

### 3.1 Architecture en Blocs

```mermaid
flowchart LR
    subgraph Perturbations
        T_amb["T_ambient\n(Signal Generator)"]
        P_amb["P_ambient\n(Signal Generator)"]
    end

    subgraph VFD_Pump["Variateur + Pompe"]
        CMD["CMD_Vitesse\n(0-100%)"]
        VFD["VFD Model\nG(s) = K_vfd / (τ_vfd·s + 1)"]
        PUMP["Pump Model\nQ = k_pump × ω"]
        CMD --> VFD --> PUMP
    end

    subgraph Thermodynamics["Thermodynamique Conduite"]
        DELAY["Transport Delay\nL / v_gas"]
        DENSITY["ρ = P·M / (R·T)"]
        QNORM["Q_norm = Q_real × (P/P0) × (T0/T)"]
    end

    PUMP --> DELAY
    T_amb --> DENSITY
    P_amb --> DENSITY
    DELAY --> QNORM
    DENSITY --> QNORM

    subgraph Sensors["Capteurs Simulés"]
        S_T["PT100 Model\n1st order + noise"]
        S_P["Pressure Tx Model\n1st order + noise"]
        S_Q["Flow Tx Model\n1st order + noise"]
    end

    T_amb --> S_T
    P_amb --> S_P
    QNORM --> S_Q

    S_T -->|MES_Temp| OPC["OPC UA\n→ S7-1500"]
    S_P -->|MES_Press| OPC
    S_Q -->|MES_Debit| OPC
```

### 3.2 Modèle du Variateur de Fréquence (VFD)

Le VFD + moteur se modélise comme un système du **premier ordre** avec saturation :

```
G_vfd(s) = K_vfd / (τ_vfd · s + 1)
```

| Paramètre | Valeur typique | Description |
|-----------|---------------|-------------|
| K_vfd | 1.0 | Gain statique (normalisé) |
| τ_vfd | 0.3 – 1.0 s | Constante de temps électromécanique |
| ω_min | 10 Hz (20% de 50Hz) | Fréquence minimale du variateur |
| ω_max | 50 Hz (100%) | Fréquence maximale |

> [!WARNING]
> La saturation est critique. Ajouter un bloc **Saturation** entre la sortie du VFD et l'entrée de la pompe pour limiter ω ∈ [ω_min, ω_max]. Sans cela, l'anti-windup du PID ne fonctionne pas correctement.

### 3.3 Modèle de la Pompe Centrifuge

Les **lois d'affinité** relient débit, pression différentielle et puissance à la vitesse :

```
Q / Q_rated     = N / N_rated
ΔP / ΔP_rated   = (N / N_rated)²
P_elec / P_rated = (N / N_rated)³
```

Linéarisé autour du point de fonctionnement :

```
Q_pump = k_pump × ω       [m³/h]
```

Où **k_pump** est le coefficient volumétrique de la pompe (déterminé à partir de la courbe constructeur au point nominal).

### 3.4 Retard de Transport dans la Conduite

Le gaz met un temps fini pour voyager de la pompe au point de prélèvement :

```
τ_transport = L / v_gas
```

| Paramètre | Formule / Valeur |
|-----------|-----------------|
| L | Longueur de la conduite [m] |
| v_gas | Q_real / A_pipe [m/s] |
| A_pipe | π × (D/2)² [m²] |

> [!IMPORTANT]
> Ce retard pur est **l'ennemi n°1 de la stabilité**. Il impose une borne supérieure au gain proportionnel K_p du régulateur PI. Règle empirique : K_p < 1 / (2 × τ_transport × K_process).

### 3.5 Modèle des Capteurs

Chaque capteur est modélisé comme un premier ordre + bruit blanc gaussien :

```
G_sensor(s) = K_sensor / (τ_sensor · s + 1)  +  σ · w(t)
```

| Capteur | τ_sensor | σ (bruit) | Plage |
|---------|----------|-----------|-------|
| PT100 (température) | 2.0 – 5.0 s | 0.1 K | -40°C à +85°C |
| Pression absolue | 0.05 – 0.1 s | 50 Pa | 80 – 120 kPa |
| Débitmètre | 0.5 – 1.0 s | 0.5% FS | 0 – Q_max |

### 3.6 Dynamique Thermique de l'Usine (Perturbations)

Pour tester la robustesse, modélisez les perturbations réalistes :

| Perturbation | Profil | Amplitude typique |
|-------------|--------|-------------------|
| Température jour | Rampe lente (8h) | 10°C → 35°C |
| Pression atmosphérique | Sinusoïde lente (24h) | ±2 kPa autour de 101.3 kPa |
| Ouverture de porte | Échelon brutal | -5°C en 30s |
| Démarrage four | Échelon + rampe | +15°C en 5 min |

---

## 4. Bilan des Variables d'Interface OPC UA

### S7-1500 → Simulink (Écrites par l'automate)

| Variable (DB_Simulation) | Type | Plage | Description |
|--------------------------|------|-------|-------------|
| CMD_Vitesse | REAL | 0.0 – 100.0 | Consigne VFD (% de 50 Hz) |
| CMD_Enable | BOOL | 0/1 | Activation de la pompe |

### Simulink → S7-1500 (Lues par l'automate)

| Variable (DB_Simulation) | Type | Plage | Description |
|--------------------------|------|-------|-------------|
| MES_Temp | REAL | 243.15 – 358.15 | Température mesurée [K] |
| MES_Press | REAL | 80000 – 120000 | Pression absolue mesurée [Pa] |
| MES_Debit | REAL | 0.0 – Q_max | Débit normalisé mesuré [Nm³/h] |
| MES_Densite | REAL | 0.9 – 1.5 | Densité calculée [kg/m³] |

---

## 5. Stabilité et Réglage du PI

### 5.1 Modèle Simplifié en Boucle Ouverte

```
G_bo(s) = K_process / ((τ_vfd·s + 1) · (τ_sensor·s + 1)) × exp(-τ_transport · s)
```

### 5.2 Réglage par Méthode de Ziegler-Nichols Modifiée

Pour un système avec retard pur :

| Paramètre | Formule |
|-----------|---------|
| K_p | 0.9 × τ_eq / (K_process × τ_transport) |
| T_i | 3.3 × τ_transport |

Où **τ_eq** = τ_vfd + τ_sensor (constante de temps équivalente).

### 5.3 Marges de Stabilité Recommandées

| Marge | Cible |
|-------|-------|
| Marge de phase | > 45° |
| Marge de gain | > 6 dB |

> [!TIP]
> Utilisez le **PID Tuner** de Simulink (`pidTuner`) ou le **PID_Compact Tuning** de TIA Portal pour affiner K_p et K_i après la co-simulation initiale. Simulink permet de tracer le diagramme de Bode en boucle ouverte pour vérifier les marges.

---

## 6. Résumé des Équations Clés pour l'Implémentation

```matlab
% === Compensation Volumique (dans le contrôleur S7-1500 ou Simulink) ===
Q_real_ref = Q_norm_setpoint * (T_meas / T_norm) * (P_norm / P_meas);

% === Densité instantanée (dans le Plant Simulink) ===
rho = P_amb * M_air / (R * T_amb);

% === Débit normalisé (dans le Plant Simulink) ===
Q_norm = Q_real * (P_amb / P_norm) * (T_norm / T_amb);

% === Puissance consommée par la pompe (pour calcul OPEX) ===
P_elec = P_rated * (N / N_rated)^3;

% === Correction humidité (optionnelle) ===
P_sat = 610.78 * exp(17.27 * (T_amb - 273.15) / (T_amb - 35.85));
P_dry = P_amb - phi * P_sat;
Q_real_ref_humid = Q_norm_setpoint * (T_meas / T_norm) * (P_norm / P_dry);
```
