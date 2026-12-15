# `simulation_roue_reaction_V1.m` : dimensionnement et commande LQR d'une moto à roue de réaction

> **VERSION V1 : roue simple de 736 g (moto 2,60 kg, l_cm = 104,9 mm, J_O = 0,0416374 kg.m²). Toute l'étude de commande (PID pur, PID cascade, LQR, perturbations) est faite avec cette roue. La roue cylindrique est traitée par la version V2, dans la partie comparaison des roues.**

> Projet Gr5, EMINES (UM6P) : moto électrique autonome de livraison, auto-équilibrée par une **roue de réaction**.
> Ce script contient **tout le calcul** du dossier de dimensionnement : modèle, pré-dimensionnement, commande LQR, simulations, choix des moteurs, traction, freinage, direction, énergie et modèle Simulink.

---

## Sommaire

1. [En une minute](#1-en-une-minute)
2. [Prérequis et lancement](#2-prérequis-et-lancement)
3. [Le problème physique](#3-le-problème-physique)
4. [Organisation du script (sections 1 à 9)](#4-organisation-du-script-sections-1-à-9)
5. [Les fonctions locales, une par une](#5-les-fonctions-locales-une-par-une)
6. [Ce que le script affiche et produit](#6-ce-que-le-script-affiche-et-produit)
7. [Modifier le dimensionnement](#7-modifier-le-dimensionnement)
8. [Questions fréquentes](#8-questions-fréquentes)
9. [Glossaire des variables](#9-glossaire-des-variables)

---

## 1. En une minute

Une moto à l'arrêt tombe. On la maintient debout avec une **roue de réaction** : une roue lourde, d'axe parallèle au châssis, entraînée par un moteur. Quand le moteur accélère la roue dans un sens, la roue pousse le châssis dans l'autre sens (action-réaction) : on peut ainsi redresser la moto.

Le script répond à quatre questions :

| Question | Où dans le script | Réponse obtenue |
|---|---|---|
| Quel moteur et quelle roue pour redresser la moto de 10° en 0,5 s ? | sections 3, 4, 5 | Pololu 37D **30:1** + roue simple de 0,736 kg (limite simulée 14,5°) |
| Comment commander le moteur ? | section 2 | **LQR discret** à 1,5 ms : $u = K_r\,[\theta,\ \dot\theta,\ w]^T$ |
| Est-ce robuste ? Pourquoi pas un PID ? | sections 6, 7 | Oui jusqu'à 6 ms de retard ; le PID tombe après 3 poussées de 0,3 N.m, le LQR reste stable |
| Les autres actionneurs suffisent-ils ? | section 8 | Traction 19:1 + courroie 2, servo S-U400 en prise directe (7,4 V), batterie 4S 10 Ah |

---

## 2. Prérequis et lancement

### Logiciels

| Outil | Nécessaire pour | Remarque |
|---|---|---|
| MATLAB R2020a ou plus récent | tout le script | `tiledlayout` (R2019b) et `exportgraphics` (R2020a) servent aux figures |
| Control System Toolbox | section 2 | fonction `dlqr` (gain LQR discret) et `ctrb` |
| Simulink | section 9 uniquement | construit et simule `pendule_lqr_simple_V1.slx` et `pendule_pid_simple_V1.slx` |

### Lancement

1. Placer `simulation_roue_reaction_V1.m` dans un dossier.
2. L'ouvrir dans MATLAB et cliquer sur **Run** (ou taper `simulation_roue_reaction_V1` dans la console).
3. Lire les résultats dans la console ; les figures et fichiers sont écrits **dans le même dossier** que le script.

Durée : environ une minute pour les sections 1 à 8 ; la section 9 ajoute la construction du modèle Simulink.

### Deux interrupteurs en tête de fichier

```matlab
do_plots        = true;   % false : calculs seuls, sans figures (plus rapide)
lancer_simulink = true;   % false : saute la section 9 (pas besoin de Simulink)
```

### Et sous GNU Octave ?

Les sections 1 à 8 tournent sous Octave avec le paquet `control` (`pkg install -forge control`), à deux conditions : mettre `do_plots = false` (Octave n'a pas `tiledlayout` ni `exportgraphics`) et **déplacer le bloc « FONCTIONS LOCALES » en tête du fichier** (Octave exige que les fonctions d'un script soient définies avant leur appel). C'est ainsi que les valeurs du rapport ont été revérifiées.

---

## 3. Le problème physique

### 3.1 Le modèle : un pendule inversé à roue de réaction

Voir la figure 1 du rapport : châssis ($m_1$, $J_1$), roue ($m_2$, $J_2$), pivot $O$ au sol.

Deux degrés de liberté :

- $\theta$ : l'angle de roulis du châssis (0 = vertical) ;
- $\varphi$ : l'angle de rotation de la roue.

On note $w = -\dot\varphi$ la **vitesse relative** de la roue par rapport au châssis : c'est la vitesse que « voit » le moteur, donc celle qui est limitée par sa vitesse à vide.

Le théorème du moment dynamique donne deux équations :

$$J_p\,\ddot\theta = k_g\sin\theta - \tau \qquad\qquad \dot w = \frac{\tau}{J_2} - \ddot\theta$$

- $J_p$ : inertie du système autour du pivot au sol, sans la rotation propre de la roue ;
- $k_g = (M_c h_c + m_w l_2)\,g$ : « gain de gravité » ($k_g\sin\theta$ est le couple qui fait tomber la moto) ;
- $\tau$ : couple du moteur sur la roue.

**Lecture physique.** Sans moteur ($\tau = 0$), la moto tombe : le pôle instable vaut $\sqrt{k_g/J_p} = 8{,}52$ rad/s, soit une constante de temps de 0,12 s. Le moteur doit fournir un couple $\tau$ de même signe que $\theta$ pour la redresser.

### 3.2 Le modèle du moteur

Le motoréducteur Pololu 37D est décrit par une droite couple-vitesse identifiée sur la fiche constructeur (fonction `motor_model`) :

$$\tau = k_u\,u - b_e\,w,\qquad k_u = \frac{\tau_s}{12\ \text{V}},\qquad b_e = \frac{\tau_s}{w_{nl}}$$

- $u$ : tension de commande (saturée à ±12 V) ;
- $\tau_s$ : couple de calage (moteur bloqué), $w_{nl}$ : vitesse à vide ;
- $b_e\,w$ : la contre-force électromotrice, qui **fait chuter le couple quand la roue tourne vite**.

Le couple est en plus saturé à $\tau_{\max} = \min(\tau_s\,;\,2{,}45\ \text{N.m})$ : 2,45 N.m (25 kgf.cm) est le couple instantané maximal que supporte la boîte 37D selon Pololu.

### 3.3 Le catalogue de moteurs

Valeurs de la fiche Pololu « 12V 37D Metal Gearmotors » (courant de calage 5,5 A pour tous) :

| Rapport | Vitesse à vide | Couple de calage | $\tau_{\max}$ retenu |
|---|---|---|---|
| 19:1 | 530 tr/min (55,5 rad/s) | 8,5 kgf.cm (0,834 N.m) | 0,834 N.m |
| **30:1** | 330 tr/min (34,6 rad/s) | 14 kgf.cm (1,37 N.m) | 1,37 N.m |
| 50:1 | 200 tr/min (20,9 rad/s) | 21 kgf.cm (2,06 N.m) | 2,06 N.m |
| 70:1 | 150 tr/min (15,7 rad/s) | 27 kgf.cm (2,65 N.m) | 2,45 N.m (boîte) |
| 100:1 | 100 tr/min (10,5 rad/s) | 34 kgf.cm (3,33 N.m) | 2,45 N.m (boîte) |

Le choix est un **compromis couple / vitesse** : un fort rapport donne beaucoup de couple mais la roue sature vite en vitesse ; un faible rapport tourne vite mais manque de couple.

### 3.4 Quand la moto est-elle « tombée » ?

Pas de seuil arbitraire : la moto est perdue dès que la gravité dépasse le couple maximal du moteur. D'après $J_p\ddot\theta = k_g\sin\theta - \tau$ avec $|\tau| \le \tau_{\max}$ :

$$\theta_{chute} = \arcsin\left(\frac{\tau_{\max}}{k_g}\right)$$

Au-delà, $\ddot\theta$ pousse vers l'extérieur quelle que soit la commande. Avec le 30:1 et la roue simple : $\theta_{chute} = \arcsin(1{,}373/2{,}676) = 30{,}9°$. Ce seuil est **recalculé pour chaque cas** (fonction `seuil_chute`), car il dépend du moteur ($\tau_{\max}$) et de la masse de la roue ($k_g$).

---

## 4. Organisation du script (sections 1 à 9)

Chaque section commence par `%% n. TITRE` : dans MATLAB, on peut l'exécuter seule avec **Run Section** (Ctrl+Entrée) une fois les sections précédentes exécutées.

### Section 1 : paramètres mécaniques et moteur

- Le tableau `VERSIONS` contient les deux CAO SolidWorks, une ligne par roue (nom, `m_w`, `J_2`, `m_p`, `l_cm`, `J_O`) :

| Roue | `m_w` [kg] | `J_2` [kg.m²] | `m_p` [kg] | `l_cm` [m] | `J_O` [kg.m²] |
|---|---|---|---|---|---|
| roue simple (736 g) | 0,73596 | 0,00477681297 | 2,60 | 0,1049 | 0,0416374 |
| **roue cylindrique (608 g)** | 0,60764 | 0,00500505521 | 2,40 | 0,10148 | 0,03820593 |

  `i_ver = 1` choisit la roue étudiée dans tout le script (la roue simple). La fonction `roue(P, J_O, m_w, J_2, m_p, l_cm)` remplit `P` pour chaque roue, et les deux structures sont gardées dans `PV{1..2}` pour la comparaison de la section 5. La hauteur du centre de la roue `l2 = 0,1401 m` est commune aux deux. Pour ajouter une roue, il suffit d'ajouter une ligne au tableau.
- En déduit le châssis seul : `Jc` (inertie) et `Sc` (moment statique). Un `assert` vérifie qu'elles sont positives (sinon la CAO est incohérente).
- Définit les réglages : tension max 12 V, période d'échantillonnage `Ts = 1,5 ms`, temps de retour `T_rise = 0,5 s`, angle du cahier des charges `th_spec = 10°`.
- Construit le catalogue `cat_m` et le modèle du moteur retenu (`i_roue = 2`, le 30:1).
- Calcule pour information les constantes électriques $R_a$, $K_t$, $K_b$ (avec $k_u = K_t/R_a$ et $b_e = K_t K_b/R_a$). L'inductance $L_a \approx 1$ mH est négligée : $L_a/R_a \approx 0{,}5$ ms, bien plus rapide que le roulis.

### Section 2 : modèle linéarisé et LQR discret

1. `plant` donne les matrices $A$, $B$ du modèle linéarisé autour de $\theta = 0$, avec l'état $x = [\theta,\ \dot\theta,\ w]^T$ et l'entrée $u$ (tension).
2. `lqr_gain` discrétise exactement ce modèle (bloqueur d'ordre zéro, exponentielle de matrice) et calcule le gain optimal avec `dlqr`.
3. Les pondérations suivent la **règle de Bryson** : on divise chaque grandeur par l'écart maximal toléré (5° pour $\theta$, 0,5 rad/s pour $\dot\theta$, $4\,w_{service}$ pour la roue, 12 V pour la tension). Ces limites sont dans `P.bry = [5 0.5 4 12]` (section 1).
4. Deux `assert` vérifient que le système est commandable et que la boucle fermée est stable.

#### La règle de Bryson, pas à pas

Le LQR minimise $J = \sum_k \left(x_k^T Q\,x_k + R\,u_k^2\right)$. Le problème : $\theta$ est en radians, $\dot\theta$ en rad/s, $w$ en rad/s, $u$ en volts. Additionner ces grandeurs telles quelles n'a pas de sens, et un choix au hasard de $Q$ et $R$ donne un gain au hasard.

La règle de Bryson règle ce problème en **divisant chaque grandeur par l'écart maximal que l'on accepte pour elle** :

$$Q = \mathrm{diag}\left(\frac{1}{\theta_b^2},\ \frac{1}{\dot\theta_b^2},\ \frac{1}{w_b^2}\right), \qquad R = \frac{1}{u_b^2}$$

Chaque terme du critère vaut alors **1 quand la grandeur atteint sa limite** : on compare des grandeurs sans unité, et le LQR cherche le compromis qui garde tout sous les limites.

| Grandeur | Limite choisie | Pourquoi | Poids |
|---|---|---|---|
| $\theta$ | $\theta_b = 5°$ | la moitié des 10° à rattraper : l'angle est la priorité | $Q_{11} = 131$ |
| $\dot\theta$ | $\dot\theta_b = 0{,}5$ rad/s | amortir le retour à la verticale (réduit le dépassement) | $Q_{22} = 4{,}00$ |
| $w$ | $w_b = 4\,w_{service} = 131$ rad/s | roue freinée sans brusquer la moto (réduit le dépassement) | $Q_{33} = 5{,}8\cdot 10^{-5}$ |
| $u$ | $u_b = 12$ V | tension de saturation du moteur | $R = 0{,}0069$ |

**Comment régler ?** Diminuer une limite augmente son poids : la grandeur est régulée plus serré, au détriment des autres. Par exemple, $w_b$ plus petit ramène la roue au repos plus vite mais redresse la moto moins vite. Le script affiche $Q$ et $R$ dans la console (section 2).

Résultat (roue cylindrique) : $K_r = [182\ \ 27{,}5\ \ 0{,}685]$. Le troisième gain, sur la vitesse de la roue, est celui qui ramène la roue au repos : c'est ce qui manque au PID.

### Section 3 : pré-dimensionnement analytique (profil triangulaire)

**Idée.** Avant de simuler, on estime le couple et l'inertie de roue nécessaires avec un mouvement imposé simple : $\dot\theta$ en triangle (accélération constante vers la verticale pendant $T/2$, puis freinage constant pendant $T/2$).

$$\theta(t) = \theta_0\left(1 - \frac{2t^2}{T^2}\right)\ \text{sur}\ [0, T/2],\qquad \theta(t) = \frac{2\theta_0(T-t)^2}{T^2}\ \text{sur}\ [T/2, T]$$

- **Couple de pointe** (à $t = 0$, où la gravité est maximale et l'accélération déjà imposée) : $\tau_{req} = k_g\theta_0 + 4J_p\theta_0/T^2 = 0{,}570$ N.m pour 10° (roue simple).
- **Moment cinétique de la roue** : le moment de la gravité s'accumule dans la roue, $H(t) = k_g\int_0^t\theta\,d\lambda - J_p\dot\theta(t)$. À $T/2$ : $H = k_g\,5\theta_0T/12 + J_p\,2\theta_0/T = 0{,}123$ N.m.s.
- **Inertie minimale** : la roue doit stocker $H$ sans dépasser sa vitesse de service, $J_2 \ge H_{\max}/w_{service}$.

La fonction `presizing` fait ces calculs sur 20 001 instants (intégrale par trapèzes) et affiche, pour chaque moteur, le couple requis, l'inertie minimale et la marge.

> Ces critères sont pessimistes sur la vitesse et optimistes sur le couple : c'est la simulation (section 4) qui tranche.

### Section 4 : simulation de la boucle LQR discrète

- Simule le redressement depuis +10° et −10° pendant 5 s (`simulate`) avec le **modèle discret** $x_{k+1} = A_d x_k + B_d u_k$ (celui du LQR), la saturation de tension ±12 V, la limite de couple $\tau_{\max}$ et la chute de couple avec la vitesse ($b_e w$).
- Pourquoi pas de Runge-Kutta ? Une version précédente intégrait le modèle non linéaire ($\sin\theta$) par RK4 : les courbes sont identiques (écart < 0,5 % sur $w_{\max}$, < 0,1° sur $\theta_{0,\max}$), car l'angle reste petit ($\sin 12° \approx 0{,}99 \times 12°$ en radians). Le modèle discret est exact pour le système linéarisé et plus simple : c'est lui qui est gardé. Les modèles Simulink de la section 9 utilisent le même modèle (bloc State-Space).
- Calcule `theta0,max`, le plus grand angle récupérable (fonction `angle_max`, voir § 5).
- Critères de réussite (champ `R.ok`) : pas de chute ($|\theta| < \theta_{chute}$), $|\theta_{fin}| < 0{,}5°$, vitesse de roue toujours sous $w_{service}$, roue revenue sous 1 rad/s.
- Figure : `results_LQR_V1.png` (angle, vitesse de roulis, vitesse de roue, tension).
- **Dépassement de l'angle.** Après un départ à 10°, $\theta$ passe sous 0 puis revient (roue simple). Ce dépassement est nécessaire : pour que la roue revienne au repos, la gravité doit lui retirer tout son moment cinétique, donc $\int_0^\infty \theta\,dt = 0$. Le réglage de Bryson `P.bry = [5 0.5 4 12]` le limite : $\dot\theta_b$ petit amortit le retour, $w_b$ grand freine la roue sans brusquer la moto.

### Section 5 : comparaison des deux roues, choix du motoréducteur

- **Comparaison des deux roues**, avec le même moteur (30:1) et le même réglage LQR (règle de Bryson), chaque roue avec sa propre CAO de moto : pour chaque roue, le script affiche $m_w$, $J_2$, $J_2/m_w$, $J_p$, $k_g$, $\theta_{chute}$, $J_2^{\min}$ et sa marge, $\tau_{req}$, $\theta_{0,\max}$, $w_{\max}$ et $u_{\max}$ à 10°, le gain LQR recalculé pour chaque roue, puis refait l'essai à 15°.

| | roue simple (736 g) | **roue cylindrique (608 g)** |
|---|---|---|
| $J_2/m_w$ (rayon de giration) | 6,49·10⁻³ m² (80,6 mm) | 8,24·10⁻³ m² (90,8 mm) |
| marge sur $J_2^{\min}$ | +20,6 % | +41,3 % |
| $\theta_{0,\max}$ | 14,47° | 15,09° |
| $w_{\max}$ à 10° | 16,0 rad/s | 13,3 rad/s |
| $K_r$ | [191,56 28,416 0,6870] | [182,19 27,515 0,6850] |
| départ à 15° | chute à 0,62 s | redressée |

  La roue cylindrique est 17,4 % plus légère et a 4,8 % d'inertie en plus ($J_2/m_w$ : +26,9 %) ; la moto entière est aussi plus légère (2,40 kg au lieu de 2,60 kg) et son centre de masse plus bas (101,48 mm au lieu de 104,9 mm).
- **Contrôle que les courbes changent vraiment** : le script compare les courbes des deux roues et s'arrête avec une erreur (`assert`) si elles étaient identiques. À 10°, l'écart vaut 0,26° sur $\theta$ et 2,73 rad/s sur $w$. La figure `comparaison_roues_V1.png` a deux colonnes : 10° (les deux tiennent) et 15° (seule la roue cylindrique tient).
- **Au lancement**, le script efface les anciennes figures `.png` et les anciens modèles `.slx` du dossier : chaque image provient donc du lancement en cours. Si la partie Simulink échoue, un avertissement s'affiche au lieu d'un simple message.
- **Comparaison des 5 motoréducteurs** avec la roue simple : 19:1 → 5,91°, **30:1 → 14,47°**, 50:1 → 11,75°, 70:1 → 9,40°, 100:1 → 6,15°. Le 30:1 donne le plus grand angle récupérable (seuil de chute 30,9°) : il est retenu.

### Section 6 : robustesse

Toujours à 10° :

| Test | Comment | Résultat |
|---|---|---|
| Retard pur | la commande est appliquée 0 à 4 périodes plus tard (`P.retard`) | stable jusqu'à 6 ms ($w_{\max}$ de 16,0 à 17,0 rad/s) |
| Erreur de modèle | le correcteur est calculé sur le modèle nominal, la « vraie » moto a $k_g$ et $J_p$ multipliés par 0,8 à 1,2 (`simulate_mismatch`) | tout passe de −20 % à +20 % ($w_{\max}$ de 12,1 à 21,0 rad/s) |
| Seuil de service | $w_{service}$ = 0,90 / 0,95 / 1,00 $w_{nl}$ | 14,28 / 14,47 / 14,52° |
| Tension batterie | la fiche Pololu est à 12 V ; $\tau_s$ et $w_{nl}$ sont proportionnels à la tension (12,6 / 12 / 11,1 / 10,5 V) | $\theta_{0,\max}$ = 15,19 / 14,47 / 13,37 / 12,65° |
| Charge utile 0,5 kg | posée à $h$ = 0,10 ou 0,15 m de l'axe de roulis (`Jc` et `Sc` augmentés) | 12,37 / 11,30° à 12 V ; 11,44 / 10,43° à 11,1 V |

### Section 7 : PID contre LQR

Rejoue les simulations avec un PID sur l'angle seul ($K_p = 80$, $K_i = 400$, $K_d = 3$, anti-emballement). Le PID ramène $\theta$ à 0 mais la roue reste lancée (4,4 rad/s à 5 s, $w_{\max}$ = 19,0 rad/s), Figure : `resultats_pid_V1.png`.

Section 7 affiche aussi, dans la console, l'**essai de perturbation** sur la boucle discrète, pour le LQR et le PID : départ à l'équilibre, trois poussées sur le châssis (couple `P.pert_couple = 0.3` N.m pendant `P.pert_duree = 0.1` s, aux instants `P.pert_instants = [1 4 7]` s). Le LQR reste stable ($|\theta|_{\max} = 0{,}62°$, la roue revient à 0 après chaque poussée) ; la roue du PID garde la vitesse acquise (12,3 puis 24,6 rad/s avant les 2e et 3e poussées) et la moto **tombe à 7,5 s**, pendant la 3e poussée. La **figure de comparaison est faite dans Simulink**, en section 9 (voir plus bas).

### Section 8 : traction, freinage, direction, énergie

Remplit la structure `T` (moteur 19:1, roue $R_w = 0{,}10$ m, courroie $N = 2$, rendement 0,90, pente 15 %) et appelle quatre fonctions de vérification :

- `verifier_traction` : force à fournir $F_{tot} = M(g\sin\alpha + a)$ (frottements avec le sol négligés), couple demandé au moteur $F_{tot}R_w/(N\eta)$, couple disponible $\tau_s(1 - w/w_{nl})$, marge pour 3 cas, tous à 5 km/h (plat avec accélération, pente 15 %, pente 15 % avec accélération) ; **plage de réduction admissible** par résolution du trinôme $a_N N^2 + b_N N + c_N \le 0$ ; sensibilité au rendement.
- `verifier_freinage` : décélération pour s'arrêter en 0,5 m depuis 5 km/h (sur le plat et en descente de 15 %) en tenant compte du temps de réaction, couple de freinage, couple disponible en contre-courant, courant.
- `verifier_direction` : couple de pivotement du pneu ($\mu N_{av} r_{eq}$) + couple gyroscopique de la roue avant, puis vérification du servo Futaba S-U400 **en prise directe** (pas de réduction) à 6,6 V et 7,4 V, avec le critère « couple demandé ≤ 70 % du calage ». Résultat : 0,445 N.m, soit 64 % du calage à 6,6 V et 57 % à 7,4 V (OK) : 7,4 V reste conseillé.
- La traction est aussi vérifiée avec la charge utile (3,5 kg) et une batterie à 11,1 V (`T2`).
- `verifier_energie` : autonomie de la batterie 4S 10 Ah, compatibilité du driver MDD10A et du convertisseur 5 V.

### Section 9 : modèles Simulink simples (LQR et PID)

- Sauvegarde `parametres_simulink_V1.mat` (A, B, Bp, Kr, Ts, x0, MAXU, pid).
- `construire_simulink_lqr` crée **automatiquement** `pendule_lqr_simple_V1.slx`, le schéma du rapport :

```
            ┌──────────── Mux_u (u avant / après saturation) ─────────────► Scope : motor_voltage
            │
 ──► [Kr*u] ┴─► [Saturation ±12 V] ─► [Entrees] ─► [Moto : x' = A x + B u + Bp p, y = x] ─┬─► Demux ─► Scope : pendulum_angle,
  ▲                                         ▲                                            │            pendulum_velocity, motor_velocity
  │                          [Perturbation p] (0 par défaut)                             │
  └───────────────── [ZOH, Ts = 1,5 ms] ◄────────────────────────────────────────────────┘
```

  Le bloc **State-Space** `Moto` contient exactement les matrices $A$ et $B$ de l'équation (15) du rapport ($C = I_3$, $D = 0$). Le bloqueur d'ordre zéro reproduit l'échantillonnage du calculateur. Le bloc `Perturbation` (générateur d'impulsions, amplitude nulle par défaut) fournit un couple $p$ sur le châssis ; le Mux `Entrees` l'envoie avec $u$ dans `Moto`, dont la matrice d'entrée devient $[B\ \ B_p]$ avec $B_p = [0;\ 1/J_p;\ -1/J_p]$ ($D$ = zéros(3,2)).
- `construire_simulink_pid` crée `pendule_pid_simple_V1.slx`, aussi simple, avec **le même bloc `Moto`** :

```
 [Consigne] ─(−)─┐                                                    [Perturbation p]
                 ├─► e ─► [PID, sortie saturée ±12 V, anti-emballement] ─► [Entrees] ─► [Moto : State-Space] ─► Demux ─┬─► Scope
                 └─(+)───────────────────────── θ (sortie 1 du Demux) ◄─────────────────────────────────────────────────┘
```

  Le PID ne voit que l'angle : c'est la seule différence avec le LQR, qui voit les trois états.
- **Pourquoi le schéma est logique.** La boucle n'a pas de boucle algébrique ($D = 0$). Le bloqueur d'ordre zéro rend le schéma hybride exactement comme la discrétisation utilisée pour calculer $K_r$ : tension constante sur chaque période de 1,5 ms, comme sur le microcontrôleur.
- **Pourquoi un modèle linéaire suffit (rigueur).** Le script vérifie que la limite de couple $|k_u u - b_e w| \le \tau_{\max}$ n'est jamais atteinte avec le 30:1 : $\theta_{0,\max}$, $w_{\max}$ et le temps de chute du PID sont identiques avec ou sans elle. L'approximation $\sin\theta \approx \theta$ fait moins de 1,2 % d'écart à 15°. Le seul vrai non-linéaire est la saturation ±12 V, présente dans les deux modèles. Simulink donne donc les mêmes résultats que le script ; la console affiche $w_{\max}$ des deux pour le vérifier. Les départs à ±10° simulés dans Simulink ne sont pas tracés : seules les valeurs ($\theta$ à 5 s, $w_{\max}$, $u_{\max}$) sont affichées dans la console.
- **Essai de perturbation LQR / PID** : départ à l'équilibre, trois poussées de 0,3 N.m pendant 0,1 s à t = 1, 4 et 7 s (bloc `Perturbation` : période 3 s, retard 1 s), 10 s, dans les deux modèles. Les courbes viennent de `sim()` et sont arrêtées à la chute (fonction `jusqua_chute`) ; figure `perturbation_pid_lqr_V1.png`. Résultat attendu : LQR stable ($|\theta|_{\max} \approx 1{,}0°$, $w$ revient à 0 après chaque poussée), PID dont la roue s'emballe (12,4 puis 24,7 rad/s) et qui tombe vers 7,5 s.
- À la fin, les deux modèles sont remis à l'état nominal (départ à +10°, perturbation nulle) et ouverts : on peut cliquer sur *Run* et regarder le Scope.

---

## 5. Les fonctions locales, une par une

| Fonction | Entrées | Sortie | Rôle |
|---|---|---|---|
| `motor_model(P, tau_s, rpm)` | couple de calage, vitesse à vide | structure moteur | calcule $k_u$, $b_e$, $w_{nl}$, $\tau_{\max}$ |
| `seuil_chute(tau_max, kg)` | couple max, gain de gravité | angle en degrés | $\arcsin(\tau_{\max}/k_g)$ |
| `plant(mw, P)` | masse de roue | `A, B, Jp, J2, kg` | modèle linéarisé pour une masse donnée |
| `lqr_gain(A, B, P, wb)` | modèle, vitesse de roue tolérée | `K` | discrétisation exacte + `dlqr` (règle de Bryson) |
| `matrices(Jp, J2, kg, P)` | inerties, gain de gravité | `A, B` | matrices du modèle linéarisé |
| `discretiser(A, B, Ts)` | modèle continu | `Ad, Bd` | discrétisation exacte avec bloqueur d'ordre zéro |
| `simulate(mw, th0, T, P, wsvc, pid)` | masse, angle initial, durée | structure `R` | construit le modèle et le gain, puis appelle `integrate` |
| `construire_simulink_pid(A, B, Bp, pid, MAXU, th0, tfin)` | modèle, gains PID | nom du modèle | crée `pendule_pid_simple_V1.slx` (même modèle que `simulation_simple_PID_V1.m`) |
| `jusqua_chute(out, theta_chute)` | sortie de `sim` | courbes | coupe les courbes Simulink à la chute |
| `simulate_mismatch(P, th0, T, f)` | facteur d'erreur | `R` | correcteur nominal sur une moto « fausse » |
| `integrate(...)` | modèle, gain | `R` | **boucle de simulation** (voir ci-dessous) |
| `perturbation(t, P)` | instant, paramètres | couple en N.m | vaut `P.pert_couple` pendant chaque poussée, 0 sinon |
| `angle_max(mw, P, wsvc, T, rapide)` | masse | angle en degrés | **bissection** sur l'angle initial (voir ci-dessous) |
| `test_ok(...)` | un angle | vrai / faux | une simulation de 3 s, réussie ou non |
| `intervalle(...)` | tableau des angles | masses min / max | plage de masses qui tient 10° |
| `presizing(P, th0, T)` | moteur, angle, durée | structure `S` | calculs du profil triangulaire |
| `verifier_*` | structures `T` et `P` | affichage | calculs de la section 8 |
| `construire_simulink_lqr(A, B, Bp, Kr, Ts, MAXU, th0, tfin)` | modèle, gain | nom du modèle | crée `pendule_lqr_simple_V1.slx` bloc par bloc |
| `ajouter_perturbation(m, pos)` | modèle Simulink | — | ajoute le bloc `Perturbation` (générateur d'impulsions) et le Mux `Entrees` |
| `nommer(h, nom)` | ligne Simulink | — | donne un nom au signal (affiché dans le Scope) |

### Zoom sur `integrate` : la boucle de simulation

À chaque période $T_s = 1{,}5$ ms :

1. **Mesure** : $x_m = x$ (état mesuré).
2. **Commande** : LQR $u = K_r x_m$, ou PID ; saturation à ±12 V ; anti-emballement de l'intégrale pour le PID ; puis limite de couple : $u$ est borné pour que $|k_u u - b_e w| \le \tau_{\max}$.
3. **Retard** éventuel : la commande passe par une file d'attente de `P.retard` échantillons.
4. **Mise à jour** : $x \leftarrow A_d\,x + B_d\,u + B_{p,d}\,p$ ($p$ = couple de perturbation donné par la fonction `perturbation(t, P)`, nul hors des poussées) (la tension est constante pendant la période, comme avec un vrai calculateur ; $A_d$, $B_d$ sont ceux de la moto simulée, ce qui permet le test d'erreur de modèle).
5. **Test de chute** : si $|\theta| > \theta_{chute}$, on arrête.

En sortie, `R` contient le temps, l'état, la tension, la vitesse de roue maximale, l'instant où $\theta$ passe par 0, les couples maximal et efficace et le verdict `R.ok`.

### Zoom sur `angle_max` : la bissection

On cherche le plus grand angle initial $\theta_0$ que le LQR sait rattraper. Une propriété simplifie tout : **si la moto se redresse depuis un angle, elle se redresse depuis tout angle plus petit**. On peut donc couper l'intervalle de recherche en deux à chaque essai :

```
lo = 0,5°  ;  hi = min(25°, θ_chute)
si test_ok(hi)    -> réponse hi      (tout passe)
si non test_ok(lo)-> réponse 0       (rien ne passe)
tant que hi - lo > 0,05° :
    mid = (lo + hi)/2
    si test_ok(mid) : lo = mid    (on peut viser plus haut)
    sinon           : hi = mid    (il faut viser plus bas)
réponse : lo
```

Environ neuf simulations suffisent pour une précision de 0,05°. Avec `rapide = true`, un essai n'est réussi que si la verticale est atteinte en moins de 0,5 s (zone verte de la carte).

---

## 6. Ce que le script affiche et produit

### Console (extraits, roue simple, moteur 30:1)

```
roue simple (736 g)      : m_w = 0.736 kg, J_2 = 4.7768e-03 kg.m^2, J_2/m_w = 6.491e-03 m^2 (rayon de giration 80.6 mm) ; moto 2.600 kg, l_cm = 104.90 mm, J_O = 4.1637e-02 kg.m^2
Seuil de chute : theta_chute = asin(tau_max/k_g) = asin(1.373/2.676) = 30.9 deg
J_p = 3.6861e-02 kg.m^2, J_2 = 4.7768e-03 kg.m^2, k_g = 2.6756 N.m/rad, pole instable = 8.52 rad/s
Kr = [  191.56    28.416    0.6870]  (V/rad, V/(rad/s), V/(rad/s)) ; |poles BF| max = 0.9978
tau_req = 0.570 N.m (tau_s = 1.373) -> marge +140.9 % | H(T/2) = 0.1230, H_max exact = 0.1281 N.m.s | w_rel,pic = 27.3 rad/s (w_service = 32.8)
theta0,max (simulation) = 14.47 deg
theta0 = +10 deg : ok = 1, w_max = 16.0 rad/s (46 % w_nl), t(theta=0) = 0.329 s, tau_max = 1.373 N.m, tau_rms = 0.121 N.m (9 % tau_s)
roue simple (736 g)      : Kr = [191.56  28.416  0.6870] ; depart a 15 deg : chute = 1 (t = 0.62 s), w_max = 33.1 rad/s
roue cylindrique (608 g) : Kr = [182.19  27.515  0.6850] ; depart a 15 deg : chute = 0 (t = 5.00 s), w_max = 24.2 rad/s
Plage de N admissible (pente 15%, 5 km/h) : [0.59 ; 3.40]
S-U400 a 7.4 V : couple servo = 0.445 N.m (57 % du calage 0.775 ; critere <= 70 %) ; vitesse requise 1.05 rad/s (max servo 7.48) -> OK
Batterie 14.8 V x 10 Ah = 148 Wh ; autonomie avec 60 W = 148 min (cahier des charges : 20 min)
```

### Fichiers écrits

| Fichier | Contenu |
|---|---|
| `results_LQR_V1.png` | réponse du LQR à ±10° (4 courbes) |
| `comparaison_roues_V1.png` | roue simple et roue cylindrique, LQR à 10° et à 15° |
| `resultats_pid_V1.png` | PID contre LQR |
| `perturbation_pid_lqr_V1.png` | trois poussées de 0,3 N.m, LQR et PID simulés dans Simulink : LQR stable, roue du PID qui accumule de la vitesse jusqu'à 90 % de sa vitesse à vide |
| `parametres_simulink_V1.mat` | paramètres pour Simulink |
| `pendule_lqr_simple_V1.slx` | modèle Simulink simple du LQR |
| `pendule_pid_simple_V1.slx` | modèle Simulink simple du PID |

---

## 7. Modifier le dimensionnement

Les valeurs marquées `[A CONFIRMER]` sont des hypothèses à remplacer par les mesures ou la CAO.

| Je veux… | Je modifie… |
|---|---|
| mettre à jour la CAO | section 1 : `P.m_p`, `P.l_cm`, `P.J_O`, `P.mw0`, `P.J20`, `P.l2` |
| changer de moteur de roue | section 1 : `i_roue` (1 = 19:1, 2 = 30:1, 3 = 50:1, 4 = 70:1, 5 = 100:1) |
| ajouter un moteur | section 1 : une ligne `cat_m(k)` (nom, couple de calage en N.m, vitesse à vide en tr/min) |
| exiger un autre angle ou temps | section 1 : `th_spec`, `T_rise` |
| régler le LQR | fonction `lqr_gain` : les écarts tolérés dans `Q` et `R` |
| changer la roue motrice ou la courroie | section 8 : `T.Rw`, `T.N`, `T.eta` |
| changer le servo de direction | fonction `verifier_direction` : `D.tau_s`, `D.w_s` |

Après chaque modification : relancer tout le script, car les sections dépendent les unes des autres.

---

## 8. Questions fréquentes

**Pourquoi un LQR et pas un PID ?** Le PID ne regarde que l'angle. Or la roue accumule du moment cinétique : sans retour sur sa vitesse, elle finit par saturer. Le LQR utilise les trois états ($\theta$, $\dot\theta$, $w$) et ramène la roue au repos.

**Pourquoi la roue revient-elle au repos alors qu'elle a absorbé l'impulsion de la gravité ?** Le LQR fait légèrement dépasser la verticale à la moto : la gravité pousse alors dans l'autre sens et « vide » le moment cinétique de la roue.

**Pourquoi simuler à 1,5 ms avec un modèle discret ?** C'est la période du calculateur embarqué : le gain est calculé pour ce fonctionnement échantillonné, pas pour un correcteur continu idéal.

**Le script dit `ok = 0` alors que la moto ne tombe pas ?** `ok` exige aussi que la roue reste sous $w_{service}$ et revienne au repos. Une simulation peut ne pas chuter et échouer quand même.

**Pourquoi le seuil de chute change-t-il d'un cas à l'autre ?** Parce qu'il vaut $\arcsin(\tau_{\max}/k_g)$ : un moteur plus puissant ou une roue plus légère (donc $k_g$ plus petit) repoussent l'angle à partir duquel la gravité l'emporte.

---

## 9. Glossaire des variables

| Variable | Signification | Unité |
|---|---|---|
| `theta`, `x(1)` | angle de roulis | rad |
| `x(2)` | vitesse de roulis $\dot\theta$ | rad/s |
| `x(3)`, `w` | vitesse relative de la roue | rad/s |
| `u` | tension moteur | V |
| `tau` | couple moteur sur la roue | N.m |
| `Jp`, `J2` | inerties (système, roue) | kg.m² |
| `kg` | gain de gravité | N.m/rad |
| `tau_s`, `tau_max` | couple de calage, couple maximal retenu | N.m |
| `wnl`, `w_service` | vitesse à vide, vitesse de service (0,95 $w_{nl}$) | rad/s |
| `ku`, `be` | gain tension-couple, frottement équivalent | N.m/V, N.m.s/rad |
| `Kr` | gain LQR | V/rad, V/(rad/s), V/(rad/s) |
| `Ts` | période d'échantillonnage | s |
| `T_rise` | temps de retour imposé | s |
