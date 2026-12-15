# `simulation_simple_PID_V1.m` : PID simple, PID cascade et LQR

> **VERSION V1 : roue simple de 736 g (moto 2,60 kg, l_cm = 104,9 mm, J_O = 0,0416374 kg.m²). Toute l'étude de commande (PID pur, PID cascade, LQR, perturbations) est faite avec cette roue. La roue cylindrique est traitée par la version V2, dans la partie comparaison des roues.**

> Projet Gr5, EMINES (UM6P) : moto auto-équilibrée par une **roue de réaction**.
> Ce script montre, chiffres et courbes à l'appui, qu'un **PID simple qui ne mesure que l'angle de roulis** ne ramène pas la roue au repos, que le **PID cascade** (une boucle externe sur la vitesse de roue) corrige ce défaut, et compare ce PID cascade à la commande **LQR** (voir `simulation_roue_reaction_V1.m`). Les trois correcteurs sont simulés sur la **même moto** et avec les **mêmes poussées**.

---

## Sommaire

1. [L'idée en une minute](#1-lidée-en-une-minute)
2. [Prérequis et lancement](#2-prérequis-et-lancement)
3. [Le modèle utilisé](#3-le-modèle-utilisé)
4. [Le script pas à pas](#4-le-script-pas-à-pas)
5. [Le modèle Simulink `pendule_pid_pur_V1.slx`](#5-le-modèle-simulink-pendule_pid_pur_V1slx)
6. [Lire les résultats](#6-lire-les-résultats)
7. [Expériences à faire soi-même](#7-expériences-à-faire-soi-même)
8. [Questions fréquentes](#8-questions-fréquentes)

---

## 1. L'idée en une minute

Le moteur fait tourner une roue lourde ; en réaction, le châssis est poussé dans l'autre sens. Un PID classique calcule la tension du moteur à partir de l'**erreur d'angle** :

$$u = K_p\,e + K_i\int e\,dt + K_d\,\dot e,\qquad e = \theta - \theta_c$$

Il sait ramener la moto à la verticale. Mais **il ne voit pas la roue**. Chaque redressement laisse la roue en rotation. Si la moto reçoit plusieurs petites poussées (choc, coup de vent), la vitesse de la roue s'additionne à chaque fois et se rapproche de la saturation : au-delà, la moto tombe.

Le script le démontre, puis teste la solution du PID cascade :

| Essai | Ce qu'on fait | Ce qu'on observe |
|---|---|---|
| Analyse linéaire | on teste 378 jeux de gains | **aucun** ne rend tous les pôles stables |
| Essai 1 | départ à ±10° | l'angle revient à 0, la roue **reste lancée** |
| Essai 2 | 3 poussées de 0,3 N.m pendant 0,1 s (t = 1, 4, 7 s), départ à 0° | la roue accumule de la vitesse à chaque poussée (12,3 puis 24,6 rad/s) et la moto tombe à 7,5 s |
| Essai 3 | PID cascade vs PID simple (départ à 10° et mêmes poussées) | avec la boucle externe, la roue **revient au repos** après chaque poussée |
| Essai 4 | PID cascade vs LQR (mêmes poussées) | les deux tiennent ; le LQR garde un angle et une vitesse de roue plus petits |

---

## 2. Prérequis et lancement

- **MATLAB R2020a** ou plus récent (`tiledlayout`, `exportgraphics`, `yline`).
- **Simulink** (avec le bloc *PID Controller*).
- Pas de toolbox de commande nécessaire : l'analyse linéaire utilise seulement `eig`.

Lancement : ouvrir le fichier et cliquer sur **Run**. Le script :

1. affiche les paramètres et le résultat de l'analyse linéaire dans la console ;
2. **crée** (ou recrée) les modèles `pendule_pid_pur_V1.slx` (PID pur) et `pendule_pid_cascade_V1.slx` (PID cascade) dans le même dossier ;
3. lance les deux essais Simulink, puis les essais PID cascade, et enregistre quatre figures ;
4. laisse le modèle ouvert, prêt à être exploré.

> Le `.slx` est écrit avec toutes ses valeurs numériques dans les blocs : il s'ouvre et se simule seul, même sans relancer le script.

---

## 3. Le modèle utilisé

### 3.1 Les données

Les mêmes que dans le script principal (CAO SolidWorks, roue simple de 0,736 kg, moteur Pololu 37D **30:1** sous 12 V) :

| Grandeur | Code | Valeur | D'où ça vient |
|---|---|---|---|
| Gain de gravité $Mg = m_p\,l_{cm}\,g$ | `Mg` | 2,68 N.m/rad | masse totale 2,60 kg, centre de masse à 0,1049 m (CAO de la roue simple) |
| Inertie du système (sans la rotation propre de la roue) | `J_p` | 3,69·10⁻² kg.m² | $J_O - J_2$, avec $J_O = 0{,}0416374$ kg.m² (moto entière) |
| Inertie de la roue | `J_2` | 4,78·10⁻³ kg.m² | CAO de la roue simple (centre de gravité, axe de rotation) |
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

$$\theta_{chute} = \arcsin\left(\frac{\tau_s}{Mg}\right) = \arcsin\left(\frac{1{,}37}{2{,}39}\right) = 35{,}1°$$

Au-delà, $\ddot\theta$ pousse vers l'extérieur quelle que soit la tension appliquée. Le script calcule ce seuil (variable `theta_chute`) et l'utilise dans l'essai 2.

---

## 4. Le script pas à pas

### Étape 1 : données et gains

```matlab
Kp = 80;   Ki = 400;   Kd = 3;   N = 100;   % N = filtre de la dérivée
```

**Comment les gains sont choisis.** En éliminant $w$, la boucle fermée a pour équation caractéristique

$$s\,(a_3 s^3 + a_2 s^2 + a_1 s + a_0) = 0,\quad a_3 = J_p J_2,\ a_2 = b_e(J_p+J_2) + J_2 k_u K_d,\ a_1 = J_2(k_u K_p - Mg),\ a_0 = J_2 k_u K_i - Mg\,b_e$$

Le facteur $s$ est le pôle nul de la roue, présent quels que soient les gains. Le critère de Routh sur le reste donne trois conditions, que le script calcule et vérifie (`assert`) :

- $K_p > K_{p,\min} = Mg/k_u = 21{,}0$ V/rad : le moteur doit vaincre la gravité. On prend $K_p = 80$, environ 4 fois le minimum ;
- $K_i > K_{i,\min} = Mg\,b_e/(J_2 k_u) = 194$ : l'intégrale compense le frottement visqueux du moteur ;
- $K_i < K_{i,\max} = (a_2 a_1/a_3 + Mg\,b_e)/(J_2 k_u) = 1\,316$ (pour $K_p = 80$, $K_d = 3$) : au-delà, la boucle oscille.

$K_d = 3$ amortit sans amplifier le bruit, et $K_i = 400$ est pris dans le bas de l'intervalle. La console affiche `Choix des gains : Kp_min = 23.4 V/rad ; Ki_min = 194 V/(rad.s) ; Ki_max = 1254 V/(rad.s)`. Le filtre $N$ remplace la dérivée pure $K_d s$ par $K_d\,N s/(s + N)$ pour ne pas amplifier le bruit.

### Étape 2 : analyse linéaire sur une grille de gains

Le modèle d'état à 3 variables $[\theta,\ \dot\theta,\ w]$ :

```matlab
ku = Kt/Ra; be = Kt*Kb/Ra;                    % modèle tau = ku*u - be*w
A = [0 1 0; Mg/J_p 0 be/J_p; -Mg/J_p 0 -be*(1/J_2+1/J_p)];
B = [0; -ku/J_p; ku*(1/J_2+1/J_p)];
```

On y ajoute deux états pour le correcteur : l'intégrale de l'erreur et le filtre de la dérivée. Pour chacun des **378 jeux de gains** ($K_p$ de 10 à 2 500, $K_i$ de 0 à 1 000, $K_d$ de 0 à 100), on calcule les valeurs propres de la boucle fermée avec `eig` et on compte :

- les jeux dont **tous** les pôles sont stables : **0** ;
- les jeux qui stabilisent $\theta$ mais laissent un **pôle nul** : **53 (14 %)**.

**Pourquoi ce pôle nul ?** Le PID ne réagit qu'à l'angle. Si la moto est verticale et immobile, une roue qui tourne à vitesse constante ne crée aucune erreur : le correcteur ne la voit pas. La vitesse de roue est un état « neutre », jamais ramené à zéro.

### Étape 3 : construction du modèle Simulink

Le script appelle `new_system`, `add_block` et `add_line` pour dessiner le schéma bloc (voir § 5) : une douzaine de blocs simples. Il règle le solveur (`ode45`, pas maximal 1 ms) et enregistre `pendule_pid_pur_V1.slx`.

### Étape 4 : essai 1, départ à +10° puis −10°

Pour chaque angle, on règle la condition initiale du bloc `Moto` (paramètre `X0` = $[\theta_0;\ 0;\ 0]$), on lance `sim(m)` sur 8 s et on trace l'angle, la vitesse de roue et la tension. Figure : `PID_essai_10deg_V1.png`.

### Étape 5 : essai 2, poussées sur la moto

On règle l'amplitude du bloc `Perturbation` à `pert_Nm = 0.3` N.m : il envoie sur le châssis trois poussées de 0,1 s, à t = 1, 4 et 7 s (générateur d'impulsions de période 3 s). On part de $\theta = 0$ et on simule 10 s. Le script cherche le premier instant où $|\theta| > \theta_{chute}$ et **arrête les courbes à la chute** (au-delà, la moto est au sol).

Pour comparer, le script refait **le même essai avec le LQR** ($K_r = [191{,}56\ \ 28{,}416\ \ 0{,}6870]$, $T_s = 1{,}5$ ms) : même moto ($A$, $B$, $B_p$), discrétisée exactement avec `expm`, saturation ±12 V, mêmes poussées. Cette boucle discrète tient en quelques lignes et ne demande ni Simulink ni la Control System Toolbox. Les deux réponses sont tracées **sur la même figure** : `PID_essai_perturbation_V1.png`.

### Étape 6 : le PID cascade

Même structure que les codes du groupe et que l'article de Zaborniak et al. (*Electronics*, 2024) :

- **boucle interne** : le PID sur l'angle, **avec les mêmes gains** que le PID simple ($K_p = 80$, $K_i = 400$, $K_d = 3$), mais sur l'erreur $e = \theta - \theta_{ref}$ ;
- **boucle externe** : un PI sur la vitesse de roue, qui fabrique la consigne d'angle

$$\theta_{ref} = -\left(K_{pw}\,w + K_{iw}\int w\,dt\right),\qquad |\theta_{ref}| \le 8°$$

```matlab
Kpw = 0.003;    % [rad/(rad/s)]
Kiw = 0.001;    % [rad/rad]
```

**Pourquoi ça marche.** En régime établi, le moteur compense la gravité : $\tau = Mg\,\theta$, donc $\dot w = Mg\,\theta/J_2$. Pour freiner une roue qui tourne dans le sens positif, il faut pencher légèrement la moto du côté négatif : la gravité fournit alors le couple qui vide la roue. C'est ce que fait la boucle externe, d'où le signe moins.

**Comment les gains sont choisis.** La boucle externe doit être plus lente que la boucle interne (3 à 4 fois ici), sinon les deux boucles se gênent. $K_{pw}$ règle la vitesse de retour de la roue ; $K_{iw}$, petit, annule l'écart de vitesse qui resterait si le centre de gravité était décalé. Le script calcule les pôles de la boucle fermée complète (6 états) et vérifie (`assert`) qu'ils sont tous stables :

$$p = \{-0{,}40\ ;\ -2{,}1\ ;\ -7{,}5\ ;\ -5{,}0 \pm 12{,}5j\ ;\ -59\}$$

Le pôle nul du PID simple est devenu $-2{,}1$ : la vitesse de roue est maintenant régulée.

**Modèle Simulink `pendule_pid_cascade_V1.slx`.** Le script construit aussi le schéma du PID cascade : mêmes blocs que `pendule_pid_pur_V1.slx`, mais la constante `Consigne` est remplacée par la boucle externe. La sortie $w$ du `Demux` entre dans un bloc **PI_roue** ($K_{pw}$, $K_{iw}$, sortie saturée à ±8°, anti-emballement), suivi d'un gain **Signe** = −1 : sa sortie `theta_ref` arrive sur l'entrée `−` de la somme `Erreur`. Le script lance les deux essais dans ce modèle (départ à 10°, puis 3 poussées) et affiche les résultats dans la console (lignes `Simulink PID cascade`).

### Étape 7 : simulations de comparaison

Le PID simple et le PID cascade sont simulés dans **la même boucle discrète que le LQR** : même moto ($A$, $B$, $B_p$ discrétisées avec `expm`), $T_s = 1{,}5$ ms, saturation ±12 V, anti-emballement de l'intégrale, dérivée filtrée. Seule la boucle externe change. Avec la roue simple, le PID simple tombe pendant la 3e poussée dans Simulink comme dans la boucle discrète (vers 7,5 s) : la ligne `Controle` n'est alors pas affichée. Le script vérifie que la roue du PID cascade revient bien au repos (`assert`).

- **`PID_cascade_vs_simple_V1.png`** : avec le PID simple, la roue garde 5,7 rad/s après le départ à 10°, et la moto tombe à 7,5 s pendant les poussées. Avec le PID cascade, $\theta_{ref}$ devient légèrement négatif après chaque poussée : la moto penche un peu, la roue retombe vers 0 en moins d'une seconde ($|w|_{\max} = 13{,}4$ rad/s) et la moto tient les 3 poussées ($|\theta|_{\max} = 3{,}25°$).
- **`PID_cascade_vs_LQR_V1.png`** : les deux correcteurs tiennent et ramènent la roue au repos. Le LQR reste meilleur : $|\theta|_{\max}$ = 0,62° contre 3,25°, $|w|_{\max}$ = 7,5 contre 13,4 rad/s, $|u|_{\max}$ = 5,3 contre 7,0 V. C'est la même conclusion que l'article de Zaborniak et al. (le LQR rejette mieux les perturbations).

### Étape 8 : remise à zéro

L'amplitude de la perturbation est remise à 0, la condition initiale à 10°, le modèle est sauvegardé puis ouvert.

---

## 5. Le modèle Simulink `pendule_pid_pur_V1.slx`

```
 [Consigne = 0] ─(−)─┐                     [Perturbation p]
                     │                            │
                     ├─► e ─► [PID] ─► u ─► [Entrees] ─► [Moto : x' = A x + B u + Bp p, y = x] ─► [Demux] ─┬─ θ ──► Scope : pendulum_angle
                     │                 │                                                                 ├─ θ' ─► Scope : pendulum_velocity
                     └─(+)── θ ◄───────┼─────────────────────────────────────────────────────────────────┘ w ──► Scope : motor_velocity
                                       └───────────────────────────────────────────────────────────────────────► Scope : motor_voltage
```

| Bloc | Rôle |
|---|---|
| `Consigne`, `Erreur` | erreur $e = \theta - \theta_c$ (somme `-+`) |
| `Perturbation`, `Entrees` | couple de perturbation $p$ sur le châssis (générateur d'impulsions, 0 par défaut), envoyé avec $u$ dans `Moto` |
| `PID` | correcteur ($K_p = 80$, $K_i = 400$, $K_d = 3$, filtre $N = 100$), sortie saturée à ±12 V avec anti-emballement (*clamping*) |
| `Moto` | bloc State-Space : $A$, entrées $[B\ \ B_p]$ avec $B_p = [0;\ 1/J_p;\ -1/J_p]$, $C = I_3$, $D$ = zéros(3,2), condition initiale `X0` |
| `Demux` | sépare $\theta$, $\dot\theta$, $w$ ; $\theta$ revient sur l'erreur |
| `Scope`, `Sauve_x`, `Sauve_u` | visualisation (4 courbes nommées) et export vers le workspace |

Le modèle LQR (`pendule_lqr_simple_V1.slx`, créé par le script principal) a **le même bloc `Moto`** : seul le correcteur change (bloqueur d'ordre zéro, puis gain $K_r$ sur les trois états, puis saturation). C'est ce qui permet une comparaison honnête.

---

## 6. Lire les résultats

### Console

```
PID pur - Pololu 37D 30:1 sous 12 V
Mg = 2.6756 N.m/rad ; J_p = 3.6861e-02 ; J_2 = 4.7768e-03 kg.m^2 ; Ra = 2.182 ohm ; Kt = 0.2496 ; Kb = 0.3472
Seuil de chute : asin(tau_s/Mg) = 30.9 deg
Analyse lineaire (378 jeux de gains testes) :
  - jeux dont TOUS les poles sont strictement stables : 0
  - jeux qui stabilisent theta mais laissent un pole a 0 (vitesse de roue non regulee) : 53 (14 %)
```

suivis d'une ligne par départ (+10°, −10°), du résultat de l'essai de perturbation, puis des essais PID cascade :

```
PID cascade : Kp = 80 ; Ki = 400 ; Kd = 3 (boucle interne) ; Kpw = 0.003 ; Kiw = 0.001 ; theta_ref sature a 8 deg
  poles en boucle fermee : [-0.375 -2.95 -7.37 -3.83-11.3i -3.83+11.3i -60.2]
PID simple  depart 10 deg : |theta| max = 10.00 deg ; w a 10 s = +5.73 rad/s ; |w| max = 18.6 rad/s ; |u| max = 12.0 V
PID simple  poussees 0.3 N.m : chute a t = 7.52 s
PID cascade depart 10 deg : |theta| max = 10.00 deg ; w a 10 s = -0.05 rad/s ; |w| max = 22.0 rad/s ; |u| max = 12.0 V
PID cascade poussees 0.3 N.m : |theta| max = 3.25 deg ; |w| max = 13.4 rad/s ; w a 10 s = -0.86 rad/s ; |u| max = 7.0 V
Bilan poussees 0.3 N.m : |theta| max LQR = 0.62 deg / cascade = 3.25 deg ; |w| max LQR = 7.5 / cascade = 13.4 rad/s ; |u| max LQR = 5.3 / cascade = 7.0 V
```

### Figures

- **`PID_essai_10deg_V1.png`** : en haut, $\theta$ revient bien à 0 ; au milieu, la vitesse de roue **ne revient pas à 0** ; en bas, la tension.
- **`PID_essai_perturbation_V1.png`** (PID et LQR superposés) : le LQR garde $|\theta| \le 0{,}6°$ et sa roue revient au repos après chaque poussée. Après chaque poussée, le PID ramène l'angle à 0, mais la roue **garde la vitesse acquise** : environ 12,3 rad/s avant la 2e poussée et 24,6 rad/s avant la 3e. Pendant la 3e poussée, le moteur n'a plus assez de couple et la moto **tombe vers 7,5 s** : la courbe s'arrête à la chute (ligne rouge = $\pm\theta_{chute}$ = ±30,9°).

- **`PID_cascade_vs_simple_V1.png`** : avec le PID simple, la roue garde 3,9 rad/s après le départ à 10° et monte à 32 rad/s après les 3 poussées. Avec le PID cascade, $\theta_{ref}$ devient légèrement négatif après chaque poussée : la moto penche un peu, la roue retombe vers 0 en moins d'une seconde ($|w|_{\max} = 12{,}2$ rad/s au lieu de 32,6). En contrepartie, l'angle bouge un peu plus ($2{,}9°$ au lieu de $2{,}5°$), puisque la moto doit pencher pour vider la roue.
- **`PID_cascade_vs_LQR_V1.png`** : les deux correcteurs tiennent et ramènent la roue au repos. Le LQR reste meilleur : $|\theta|_{\max}$ = 0,6° contre 2,9°, $|w|_{\max}$ = 7,2 contre 12,2 rad/s, $|u|_{\max}$ = 5,2 contre 6,8 V. C'est la même conclusion que l'article de Zaborniak et al. (le LQR rejette mieux les perturbations).

### Conclusion à retenir

Le PID **simple** sur l'angle est mono-variable : il ne peut pas annuler à la fois l'angle et la vitesse de la roue (pôle nul). Le **PID cascade** règle ce problème en ajoutant une boucle sur la vitesse de roue. Le **LQR** fait la même chose en une seule synthèse, sur les trois états à la fois, et donne de meilleures marges sous les mêmes poussées.

---

## 7. Expériences à faire soi-même

| Modification | Où | Ce qu'on devrait voir |
|---|---|---|
| `Kp = 40; Ki = 300;` | étape 1 | avec la roue simple (2,60 kg) la moto tient encore à 10°, mais la roue ne revient toujours pas au repos |
| `Kp = 80; Ki = 50;` | étape 1 | $K_i$ = 50 est sous $K_{i,\min}$ = 194 : l'`assert` du script s'arrête ; sans lui, la moto tombe en 1,2 s |
| `pert_Nm = 0.2;` | essai 2 | le PID simple tient les 3 poussées, mais sa roue finit vers 24 rad/s (70 % de sa vitesse à vide) |
| `pert_Nm = 0.5;` | essai 2 | le PID simple tombe plus tôt ; le PID cascade tient |
| `Kiw = 0;` | étape 6 | la roue revient au repos un peu plus vite, mais un centre de gravité décalé laisserait une vitesse résiduelle |
| `Kpw = 0.01;` | étape 6 | la boucle externe devient trop rapide face à la boucle interne : deux pôles passent à droite ($+14{,}6 \pm 21{,}7j$) et l'`assert` du script s'arrête |
| ouvrir le `.slx` et modifier un gain | Simulink | relancer avec le bouton *Run* du modèle |

---

## 8. Questions fréquentes

**Le PID fonctionne pourtant dans l'essai 1 ?** Oui pour l'angle, c'est ce qui le rend trompeur. Mais la roue garde de la vitesse : le prochain redressement part d'une roue déjà lancée, plus proche de la saturation.

**Le PID cascade suffit-il alors ?** Oui, il stabilise la moto et vide la roue (étapes 6 et 7). Il revient à construire à la main un retour sur l'angle et sur la vitesse de roue, avec deux boucles à régler séparément. Le LQR fait la même chose en une seule synthèse et encaisse mieux les mêmes poussées.

**Pourquoi le seuil de chute est-il 30,9° et pas 45° ?** Parce qu'au-delà de $\arcsin(\tau_s/Mg)$ la gravité l'emporte sur le couple maximal du moteur : la moto est déjà perdue, inutile d'attendre 45°.

**Le modèle est-il le même que dans le script principal ?** Oui : mêmes données, même moteur, mêmes matrices $A$ et $B$ (bloc State-Space).

**Un modèle aussi simple est-il assez rigoureux ?** Oui pour ces essais : la limite de couple du moteur n'est jamais atteinte (vérifié dans le script principal) et $\sin\theta \approx \theta$ reste précis à 1,2 % près à 15°. Le script principal trouve aussi la chute du PID pur vers 7,5 s avec sa boucle discrète.

**Pourquoi les courbes de l'essai 2 peuvent-elles s'arrêter avant 10 s ?** Si la moto tombe ($|\theta| > \theta_{chute}$, par exemple avec `pert_Nm = 0.4`), le modèle n'a plus de sens physique au-delà : le script coupe donc les courbes. Avec 0,3 N.m et la roue simple, le PID pur tombe vers 7,5 s : les courbes s'arrêtent là. Le PID cascade et le LQR tiennent jusqu'à 10 s.

**Pourquoi des poussées et pas une perturbation constante ?** Une roue de réaction ne compense qu'un couple *transitoire*. Des poussées brèves et répétées sont réalistes (chocs, vent) et montrent la vraie faiblesse du PID : il ne vide jamais la roue, donc les poussées s'additionnent.
