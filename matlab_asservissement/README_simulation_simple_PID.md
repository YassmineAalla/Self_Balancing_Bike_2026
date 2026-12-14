# `simulation_simple_PID.m` : pourquoi un PID sur l'angle ne suffit pas

> Projet Gr5, EMINES (UM6P) : moto auto-équilibrée par une **roue de réaction**.
> Ce script court montre, chiffres et courbes à l'appui, qu'un **PID qui ne mesure que l'angle de roulis** ne peut pas stabiliser durablement la moto. C'est la justification du passage à la commande **LQR** (voir `simulation_roue_reaction.m`).

---

## Sommaire

1. [L'idée en une minute](#1-lidée-en-une-minute)
2. [Prérequis et lancement](#2-prérequis-et-lancement)
3. [Le modèle utilisé](#3-le-modèle-utilisé)
4. [Le script pas à pas](#4-le-script-pas-à-pas)
5. [Le modèle Simulink `pendule_pid_simple.slx`](#5-le-modèle-simulink-pendule_pid_simpleslx)
6. [Lire les résultats](#6-lire-les-résultats)
7. [Expériences à faire soi-même](#7-expériences-à-faire-soi-même)
8. [Questions fréquentes](#8-questions-fréquentes)

---

## 1. L'idée en une minute

Le moteur fait tourner une roue lourde ; en réaction, le châssis est poussé dans l'autre sens. Un PID classique calcule la tension du moteur à partir de l'**erreur d'angle** :

$$u = K_p\,e + K_i\int e\,dt + K_d\,\dot e,\qquad e = \theta + b - \theta_c$$

Il sait ramener la moto à la verticale. Mais **il ne voit pas la roue**. Chaque redressement laisse la roue en rotation, et le moindre défaut de mesure (biais de l'IMU) la fait accélérer sans fin jusqu'à saturation : la moto tombe.

Le script le démontre de trois façons :

| Essai | Ce qu'on fait | Ce qu'on observe |
|---|---|---|
| Analyse linéaire | on teste 378 jeux de gains | **aucun** ne rend tous les pôles stables |
| Essai 1 | départ à ±10° | l'angle revient à 0, la roue **reste lancée** |
| Essai 2 | biais de mesure de 0,5°, départ à 0° | la roue accélère en permanence, **la moto tombe** |

---

## 2. Prérequis et lancement

- **MATLAB R2020a** ou plus récent (`tiledlayout`, `exportgraphics`, `yline`).
- **Simulink** (avec le bloc *PID Controller*).
- Pas de toolbox de commande nécessaire : l'analyse linéaire utilise seulement `eig`.

Lancement : ouvrir le fichier et cliquer sur **Run**. Le script :

1. affiche les paramètres et le résultat de l'analyse linéaire dans la console ;
2. **crée** (ou recrée) le modèle `pendule_pid_simple.slx` dans le même dossier ;
3. lance les deux essais Simulink et enregistre deux figures ;
4. laisse le modèle ouvert, prêt à être exploré.

> Le `.slx` est écrit avec toutes ses valeurs numériques dans les blocs : il s'ouvre et se simule seul, même sans relancer le script.

---

## 3. Le modèle utilisé

### 3.1 Les données

Les mêmes que dans le script principal (CAO SolidWorks, roue de 0,705 kg, moteur Pololu 37D **30:1** sous 12 V) :

| Grandeur | Code | Valeur | D'où ça vient |
|---|---|---|---|
| Gain de gravité $Mg = m_p\,l_{cm}\,g$ | `Mg` | 3,04 N.m/rad | masse totale 3,00 kg, centre de masse à 0,103 m (CAO du 13/12/2026) |
| Inertie du système (sans la rotation propre de la roue) | `J_p` | 4,08·10⁻² kg.m² | $J_O - J_2$, avec $J_O = 0{,}045491$ kg.m² |
| Inertie de la roue | `J_2` | 4,74·10⁻³ kg.m² | CAO |
| Résistance d'induit | `Ra` | 2,18 Ω | 12 V / 5,5 A (courant de calage) |
| Couple de calage | `tau_s` | 1,37 N.m | 14 kgf.cm (fiche Pololu) |
| Constante de couple | `Kt` | 0,250 N.m/A | $\tau_s$ / 5,5 A |
| Constante de contre-FEM | `Kb` | 0,347 V.s/rad | 12 V / vitesse à vide (330 tr/min) |

### 3.2 Les équations

**Moteur** (inductance $L_a \approx 1$ mH négligée : $L_a/R_a \approx 0{,}5$ ms, bien plus rapide que le roulis) :

$$\tau = k_u\,u - b_e\,w,\qquad k_u = \frac{K_t}{R_a},\qquad b_e = \frac{K_t K_b}{R_a}$$

**Mécanique** (la gravité fait tomber, le couple redresse, la roue reçoit le couple opposé) :

$$J_p\,\ddot\theta = Mg\,\theta - \tau,\qquad \dot w = \frac{\tau}{J_2} - \ddot\theta$$

où $w$ est la vitesse relative de la roue (celle que voit le moteur). Avec l'état $x = [\theta,\ \dot\theta,\ w]$, cela donne le modèle d'état $\dot x = A\,x + B\,u$ (matrices de l'étape 2), mis tel quel dans un **bloc State-Space**. C'est le même modèle que celui du LQR dans le script principal.

**Pourquoi linéaire ?** $\sin\theta \approx \theta$ fait moins de 1,2 % d'écart à 15°, et la limite de couple du moteur n'est jamais atteinte avec le 30:1 (le script principal le vérifie : mêmes résultats avec ou sans). La seule non-linéarité qui compte, la saturation ±12 V, est dans le bloc PID.

### 3.3 Le seuil de chute

On ne fixe pas un angle de chute arbitraire. La moto est perdue quand la gravité dépasse le couple maximal du moteur :

$$\theta_{chute} = \arcsin\left(\frac{\tau_s}{Mg}\right) = \arcsin\left(\frac{1{,}37}{3{,}04}\right) = 26{,}9°$$

Au-delà, $\ddot\theta$ pousse vers l'extérieur quelle que soit la tension appliquée. Le script calcule ce seuil (variable `theta_chute`) et l'utilise dans l'essai 2.

---

## 4. Le script pas à pas

### Étape 1 : données et gains

```matlab
Kp = 80;   Ki = 400;   Kd = 3;   N = 100;   % N = filtre de la dérivée
```

Ce jeu de gains est l'un des rares qui rattrape un départ à 10°. Le filtre $N$ remplace la dérivée pure $K_d s$ par $K_d\,N s/(s + N)$ pour ne pas amplifier le bruit.

### Étape 2 : analyse linéaire sur une grille de gains

Le modèle d'état à 3 variables $[\theta,\ \dot\theta,\ w]$ :

```matlab
ku = Kt/Ra; be = Kt*Kb/Ra;                    % modèle tau = ku*u - be*w
A = [0 1 0; Mg/J_p 0 be/J_p; -Mg/J_p 0 -be*(1/J_2+1/J_p)];
B = [0; -ku/J_p; ku*(1/J_2+1/J_p)];
```

On y ajoute deux états pour le correcteur : l'intégrale de l'erreur et le filtre de la dérivée. Pour chacun des **378 jeux de gains** ($K_p$ de 10 à 2 500, $K_i$ de 0 à 1 000, $K_d$ de 0 à 100), on calcule les valeurs propres de la boucle fermée avec `eig` et on compte :

- les jeux dont **tous** les pôles sont stables : **0** ;
- les jeux qui stabilisent $\theta$ mais laissent un **pôle nul** : **51 (13 %)**.

**Pourquoi ce pôle nul ?** Le PID ne réagit qu'à l'angle. Si la moto est verticale et immobile, une roue qui tourne à vitesse constante ne crée aucune erreur : le correcteur ne la voit pas. La vitesse de roue est un état « neutre », jamais ramené à zéro.

### Étape 3 : construction du modèle Simulink

Le script appelle `new_system`, `add_block` et `add_line` pour dessiner le schéma bloc (voir § 5) : 7 blocs seulement. Il règle le solveur (`ode45`, pas maximal 1 ms) et enregistre `pendule_pid_simple.slx`.

### Étape 4 : essai 1, départ à +10° puis −10°

Pour chaque angle, on règle la condition initiale du bloc `Moto` (paramètre `X0` = $[\theta_0;\ 0;\ 0]$), on lance `sim(m)` sur 8 s et on trace l'angle, la vitesse de roue et la tension. Figure : `PID_essai_10deg.png`.

### Étape 5 : essai 2, biais de mesure

On met le bloc `Biais` à 0,5° (une IMU mal calibrée), on part de $\theta = 0$ et on simule 10 s. Le script cherche le premier instant où $|\theta| > \theta_{chute}$ et **arrête les courbes à la chute** (au-delà, la moto est au sol). Figure : `PID_essai_biais.png`.

### Étape 6 : remise à zéro

Le biais est remis à 0, la condition initiale à 10°, le modèle est sauvegardé puis ouvert.

---

## 5. Le modèle Simulink `pendule_pid_simple.slx`

```
 [Consigne = 0] ─(−)─┐
 [Biais] ────────(+)─┼─► e ─► [PID] ─► u ─► [Moto : x' = A x + B u, y = x] ─► [Demux] ─┬─ θ ──► Scope : pendulum_angle
                     │                 │                                              ├─ θ' ─► Scope : pendulum_velocity
                     └─(+)── θ ◄───────┼──────────────────────────────────────────────┘ w ──► Scope : motor_velocity
                                       └────────────────────────────────────────────────────► Scope : motor_voltage
```

| Bloc | Rôle |
|---|---|
| `Consigne`, `Biais`, `Erreur` | erreur $e = \theta + b - \theta_c$ |
| `PID` | correcteur ($K_p = 80$, $K_i = 400$, $K_d = 3$, filtre $N = 100$), sortie saturée à ±12 V avec anti-emballement (*clamping*) |
| `Moto` | bloc State-Space : $A$, $B$ du modèle, $C = I_3$, $D = 0$, condition initiale `X0` |
| `Demux` | sépare $\theta$, $\dot\theta$, $w$ ; $\theta$ revient sur l'erreur |
| `Scope`, `Sauve_x`, `Sauve_u` | visualisation (4 courbes nommées) et export vers le workspace |

Le modèle LQR (`pendule_lqr_simple.slx`, créé par le script principal) a **le même bloc `Moto`** : seul le correcteur change (bloqueur d'ordre zéro, puis gain $K_r$ sur les trois états, puis saturation). C'est ce qui permet une comparaison honnête.

---

## 6. Lire les résultats

### Console

```
PID pur - Pololu 37D 30:1 sous 12 V
Mg = 3.0354 N.m/rad ; J_p = 4.0753e-02 ; J_2 = 4.7379e-03 kg.m^2 ; Ra = 2.182 ohm ; Kt = 0.2496 ; Kb = 0.3472
Seuil de chute : asin(tau_s/Mg) = 26.9 deg
Analyse lineaire (378 jeux de gains testes) :
  - jeux dont TOUS les poles sont strictement stables : 0
  - jeux qui stabilisent theta mais laissent un pole a 0 (vitesse de roue non regulee) : 51 (13 %)
```

suivis d'une ligne par départ (+10°, −10°) et du résultat de l'essai avec biais.

### Figures

- **`PID_essai_10deg.png`** : en haut, $\theta$ revient bien à 0 ; au milieu, la vitesse de roue **ne revient pas à 0** ; en bas, la tension.
- **`PID_essai_biais.png`** : le PID force l'angle *mesuré* à 0, donc l'angle réel à −0,5°. La gravité exerce alors un couple constant $Mg \times 0{,}5° \approx 0{,}026$ N.m que seule une **accélération permanente** de la roue peut compenser. La roue sature, le couple disparaît, la moto tombe (ligne rouge = $\pm\theta_{chute}$).

### Conclusion à retenir

Le PID sur l'angle seul est **mono-variable** : il ne peut pas annuler à la fois l'angle et la vitesse de la roue. Il faut un correcteur qui mesure aussi $\dot\theta$ et la vitesse de roue : c'est le **LQR**, qui reste stable avec le même biais (figure `biais_pid_lqr.png` produite par `simulation_roue_reaction.m`, section 9).

---

## 7. Expériences à faire soi-même

| Modification | Où | Ce qu'on devrait voir |
|---|---|---|
| `Kp = 40; Ki = 300;` | étape 1 | avec la CAO actuelle (3,00 kg) la moto tient encore à 10°, mais la roue ne revient toujours pas au repos |
| `Kp = 80; Ki = 50;` | étape 1 | la moto tombe en 0,7 s dès l'essai 1 : le réglage est étroit |
| `biais_deg = 0.1;` | essais | la chute est retardée mais arrive quand même |
| `biais_deg = 0;` et départ à 0° | essais | équilibre parfait… tant que tout est idéal |
| ouvrir le `.slx` et modifier un gain | Simulink | relancer avec le bouton *Run* du modèle |

---

## 8. Questions fréquentes

**Le PID fonctionne pourtant dans l'essai 1 ?** Oui pour l'angle, c'est ce qui le rend trompeur. Mais la roue garde de la vitesse : le prochain redressement part d'une roue déjà lancée, plus proche de la saturation.

**Pourquoi ne pas ajouter un second PID sur la vitesse de roue ?** C'est possible (PID en cascade), mais revient à construire à la main un retour d'état : le LQR le fait de façon optimale et systématique.

**Pourquoi le seuil de chute est-il 26,9° et pas 45° ?** Parce qu'au-delà de $\arcsin(\tau_s/Mg)$ la gravité l'emporte sur le couple maximal du moteur : la moto est déjà perdue, inutile d'attendre 45°.

**Le modèle est-il le même que dans le script principal ?** Oui : mêmes données, même moteur, mêmes matrices $A$ et $B$ (bloc State-Space).

**Un modèle aussi simple est-il assez rigoureux ?** Oui pour ces essais : la limite de couple du moteur n'est jamais atteinte (vérifié dans le script principal) et $\sin\theta \approx \theta$ reste précis à 1,2 % près à 15°. Les résultats sont ceux de l'ancien modèle détaillé (chute à 3,27 s avec le biais).

**Pourquoi les courbes de l'essai 2 s'arrêtent-elles vers 3,3 s ?** La moto est tombée ($|\theta| > \theta_{chute}$) : au-delà, le modèle n'a plus de sens physique, le script coupe donc les courbes. Le script principal (section 9) refait le même essai avec ce modèle et avec le modèle LQR et trouve 3,27 s pour le PID.
