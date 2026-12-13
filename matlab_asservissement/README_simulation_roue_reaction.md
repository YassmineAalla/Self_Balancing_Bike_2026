# `simulation_roue_reaction.m` : dimensionnement et commande LQR d'une moto à roue de réaction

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
| Quel moteur et quelle roue pour redresser la moto de 10° en 0,5 s ? | sections 3, 4, 5 | Pololu 37D **30:1** + roue CAO de 0,705 kg (limite simulée 10,8°) |
| Comment commander le moteur ? | section 2 | **LQR discret** à 1,5 ms : $u = K_r\,[\theta,\ \dot\theta,\ w]^T$ |
| Est-ce robuste ? Pourquoi pas un PID ? | sections 6, 7 | Oui jusqu'à 6 ms de retard ; le PID chute avec un biais capteur de 0,5° |
| Les autres actionneurs suffisent-ils ? | section 8 | Traction 19:1 + courroie 2, servo S-U400 + courroie 2, batterie 4S 10 Ah |

---

## 2. Prérequis et lancement

### Logiciels

| Outil | Nécessaire pour | Remarque |
|---|---|---|
| MATLAB R2020a ou plus récent | tout le script | `tiledlayout` (R2019b) et `exportgraphics` (R2020a) servent aux figures |
| Control System Toolbox | section 2 | fonction `dlqr` (gain LQR discret) et `ctrb` |
| Simulink | section 9 uniquement | construit et simule `pendule_lqr_simple.slx` |

### Lancement

1. Placer `simulation_roue_reaction.m` dans un dossier.
2. L'ouvrir dans MATLAB et cliquer sur **Run** (ou taper `simulation_roue_reaction` dans la console).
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

Le théorème du moment dynamique donne deux équations (fonction `rhs`) :

$$J_p\,\ddot\theta = k_g\sin\theta - \tau \qquad\qquad \dot w = \frac{\tau}{J_2} - \ddot\theta$$

- $J_p$ : inertie du système autour du pivot au sol, sans la rotation propre de la roue ;
- $k_g = (M_c h_c + m_w l_2)\,g$ : « gain de gravité » ($k_g\sin\theta$ est le couple qui fait tomber la moto) ;
- $\tau$ : couple du moteur sur la roue.

**Lecture physique.** Sans moteur ($\tau = 0$), la moto tombe : le pôle instable vaut $\sqrt{k_g/J_p} = 8{,}37$ rad/s, soit une constante de temps de 0,12 s. Le moteur doit fournir un couple $\tau$ de même signe que $\theta$ pour la redresser.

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

Au-delà, $\ddot\theta$ pousse vers l'extérieur quelle que soit la commande. Avec le 30:1 et la roue CAO : $\theta_{chute} = \arcsin(1{,}373/3{,}48) = 23{,}2°$. Ce seuil est **recalculé pour chaque cas** (fonction `seuil_chute`), car il dépend du moteur ($\tau_{\max}$) et de la masse de la roue ($k_g$).

---

## 4. Organisation du script (sections 1 à 9)

Chaque section commence par `%% n. TITRE` : dans MATLAB, on peut l'exécuter seule avec **Run Section** (Ctrl+Entrée) une fois les sections précédentes exécutées.

### Section 1 : paramètres mécaniques et moteur

- Lit les données de la CAO SolidWorks dans la structure `P` : masse totale `m_p = 3,55 kg`, hauteur du centre de masse `l_cm`, inertie `J_O`, masse `mw0` et inertie `J20` de la roue, hauteur de l'axe de la roue `l2`.
- En déduit le châssis seul : `Jc` (inertie) et `Sc` (moment statique). Un `assert` vérifie qu'elles sont positives (sinon la CAO est incohérente).
- Définit les réglages : tension max 12 V, période d'échantillonnage `Ts = 1,5 ms`, temps de retour `T_rise = 0,5 s`, angle du cahier des charges `th_spec = 10°`.
- Construit le catalogue `cat_m` et le modèle du moteur retenu (`i_roue = 2`, le 30:1).
- Calcule les constantes électriques $R_a$, $K_t$, $K_b$, $L_a$ utilisées par Simulink.

### Section 2 : modèle linéarisé et LQR discret

1. `plant` donne les matrices $A$, $B$ du modèle linéarisé autour de $\theta = 0$, avec l'état $x = [\theta,\ \dot\theta,\ w]^T$ et l'entrée $u$ (tension).
2. `lqr_gain` discrétise exactement ce modèle (bloqueur d'ordre zéro, exponentielle de matrice) et calcule le gain optimal avec `dlqr`.
3. Les pondérations suivent la **règle de Bryson** : on divise chaque grandeur par l'écart maximal toléré (5° pour $\theta$, 2 rad/s pour $\dot\theta$, $w_{service}$ pour la roue, 8 V pour la tension).
4. Deux `assert` vérifient que le système est commandable et que la boucle fermée est stable.

Résultat : $K_r = [173\ \ 18{,}5\ \ 0{,}764]$. Le troisième gain, sur la vitesse de la roue, est celui qui ramène la roue au repos : c'est ce qui manque au PID.

### Section 3 : pré-dimensionnement analytique (profil triangulaire)

**Idée.** Avant de simuler, on estime le couple et l'inertie de roue nécessaires avec un mouvement imposé simple : $\dot\theta$ en triangle (accélération constante vers la verticale pendant $T/2$, puis freinage constant pendant $T/2$).

$$\theta(t) = \theta_0\left(1 - \frac{2t^2}{T^2}\right)\ \text{sur}\ [0, T/2],\qquad \theta(t) = \frac{2\theta_0(T-t)^2}{T^2}\ \text{sur}\ [T/2, T]$$

- **Couple de pointe** (à $t = 0$, où la gravité est maximale et l'accélération déjà imposée) : $\tau_{req} = k_g\theta_0 + 4J_p\theta_0/T^2 = 0{,}747$ N.m pour 10°.
- **Moment cinétique de la roue** : le moment de la gravité s'accumule dans la roue, $H(t) = k_g\int_0^t\theta\,d\lambda - J_p\dot\theta(t)$. À $T/2$ : $H = k_g\,5\theta_0T/12 + J_p\,2\theta_0/T = 0{,}161$ N.m.s.
- **Inertie minimale** : la roue doit stocker $H$ sans dépasser sa vitesse de service, $J_2 \ge H_{\max}/w_{service}$.

La fonction `presizing` fait ces calculs sur 20 001 instants (intégrale par trapèzes) et affiche, pour chaque moteur, le couple requis, l'inertie minimale et la marge.

> Ces critères sont pessimistes sur la vitesse et optimistes sur le couple : c'est la simulation (section 4) qui tranche.

### Section 4 : simulation non linéaire du LQR

- Simule le redressement depuis +10° et −10° pendant 5 s (`simulate`), avec le vrai modèle : $\sin\theta$, saturation de tension ±12 V, saturation de couple, chute de couple avec la vitesse.
- Calcule `theta0,max`, le plus grand angle récupérable (fonction `angle_max`, voir § 5).
- Critères de réussite (champ `R.ok`) : pas de chute ($|\theta| < \theta_{chute}$), $|\theta_{fin}| < 0{,}5°$, vitesse de roue toujours sous $w_{service}$, roue revenue sous 1 rad/s.
- Figure : `results_LQR.png` (angle, vitesse de roulis, vitesse de roue, tension).

### Section 5 : masse de la roue et choix du motoréducteur

- **Balayage de la masse** $m_w$ de 0,50 à 2,50 kg. La roue reste homothétique à la CAO : $J_2 = \kappa\,m_w$ avec $\kappa = J_2^{CAO}/m_w^{CAO}$. Pour chaque masse, le modèle ($J_p$, $k_g$, $\theta_{chute}$) **et le gain LQR** sont recalculés, puis `angle_max` donne $\theta_{0,\max}$ (deux fois : sans et avec la contrainte « verticale atteinte en 0,5 s »).
- **Carte de faisabilité** `carte_faisabilite.png` : rouge = échec, orange = stabilisé en plus de 0,5 s, vert = stabilisé en moins de 0,5 s.
- **Variante anneau** : même masse placée en périphérie ($J_2 = m R^2$), plus efficace.
- **Comparaison des 5 motoréducteurs** avec la roue CAO : 19:1 → 9,94°, **30:1 → 10,8°**, 50:1 → 7,87°, 70:1 → 5,76°, 100:1 → 3,61°.

### Section 6 : robustesse

Toujours à 10° :

| Test | Comment | Résultat |
|---|---|---|
| Retard pur | la commande est appliquée 0 à 4 périodes plus tard (`P.retard`) | stable jusqu'à 6 ms |
| Erreur de modèle | le correcteur est calculé sur le modèle nominal, la « vraie » moto a $k_g$ et $J_p$ multipliés par 0,8 à 1,2 (`simulate_mismatch`) | −20 % et −10 % passent, +10 % échoue |
| Seuil de service | $w_{service}$ = 0,90 / 0,95 / 1,00 $w_{nl}$ | 10,5 / 10,8 / 11,2° |
| Biais de l'IMU | l'angle mesuré est faussé de +0,5° (`P.biais`), 60 s depuis 0° | le LQR reste stable ($w = -3{,}63$ rad/s) |

### Section 7 : PID contre LQR

Rejoue les simulations avec un PID sur l'angle seul ($K_p = 80$, $K_i = 400$, $K_d = 3$, anti-emballement). Le PID ramène $\theta$ à 0 mais la roue reste lancée (12,6 rad/s à 5 s), et il **chute en 2,5 s** avec un biais capteur de 0,5°. Figure : `resultats_pid.png`. Voir aussi le script `simulation_simple_PID.m`.

### Section 8 : traction, freinage, direction, énergie

Remplit la structure `T` (moteur 19:1, roue $R_w = 0{,}10$ m, courroie $N = 2$, rendement 0,90, pente 15 %) et appelle quatre fonctions de vérification :

- `verifier_traction` : force à fournir $F_{tot} = Mg(C_r\cos\alpha + \sin\alpha) + Ma$, couple demandé au moteur $F_{tot}R_w/(N\eta)$, couple disponible $\tau_s(1 - w/w_{nl})$, marge pour 5 cas ; **plage de réduction admissible** par résolution du trinôme $a_N N^2 + b_N N + c_N \le 0$ ; sensibilité au rendement ; adhérence.
- `verifier_freinage` : décélération pour s'arrêter en 0,5 m en tenant compte du temps de réaction, couple de freinage, couple disponible en contre-courant, courant.
- `verifier_direction` : couple de pivotement du pneu ($\mu N_{av} r_{eq}$) + couple gyroscopique de la roue avant, puis vérification du servo Futaba S-U400 en prise directe et avec une courroie de 2.
- `verifier_energie` : autonomie de la batterie 4S 10 Ah, compatibilité du driver MDD10A et du convertisseur 5 V.

### Section 9 : modèle Simulink du LQR

- Sauvegarde `parametres_simulink.mat` (A, B, Kr, Ts, x0, MAXU, Mot).
- `construire_simulink_lqr` crée **automatiquement** `pendule_lqr_simple.slx`, avec la même structure que `pendule_pid_simple.slx` :
  - **MCC** : $(V_m - E_b) \to 1/(L_a s + R_a) \to i_a \to K_t \to \tau$ ;
  - **OID** : $\ddot\theta = (k_g\sin\theta - \tau)/J_p$ et $\ddot\varphi = \tau/J_2 - \ddot\theta$ ;
  - **Correcteur** : bloqueur d'ordre zéro à $T_s$ puis gain $K_r$, saturation ±12 V.
- Simule ±10° et compare au script (`simulink_vs_script.png`). Simulink garde l'inductance $L_a$ que le script néglige : les deux donnent la même vitesse de roue à 0,5 % près, ce qui valide l'hypothèse.

---

## 5. Les fonctions locales, une par une

| Fonction | Entrées | Sortie | Rôle |
|---|---|---|---|
| `motor_model(P, tau_s, rpm)` | couple de calage, vitesse à vide | structure moteur | calcule $k_u$, $b_e$, $w_{nl}$, $\tau_{\max}$ |
| `seuil_chute(tau_max, kg)` | couple max, gain de gravité | angle en degrés | $\arcsin(\tau_{\max}/k_g)$ |
| `plant(mw, P)` | masse de roue | `A, B, Jp, J2, kg` | modèle linéarisé pour une masse donnée |
| `lqr_gain(A, B, P, wb)` | modèle, vitesse de roue tolérée | `K` | discrétisation exacte + `dlqr` (règle de Bryson) |
| `rhs(x, u, ...)` | état, tension | $\dot x$ | équations non linéaires + saturation du couple |
| `simulate(mw, th0, T, P, wsvc, pid)` | masse, angle initial, durée | structure `R` | construit le modèle et le gain, puis appelle `integrate` |
| `simulate_mismatch(P, th0, T, f)` | facteur d'erreur | `R` | correcteur nominal sur une moto « fausse » |
| `integrate(...)` | modèle, gain | `R` | **boucle de simulation** (voir ci-dessous) |
| `angle_max(mw, P, wsvc, T, rapide)` | masse | angle en degrés | **bissection** sur l'angle initial (voir ci-dessous) |
| `test_ok(...)` | un angle | vrai / faux | une simulation de 3 s, réussie ou non |
| `intervalle(...)` | tableau des angles | masses min / max | plage de masses qui tient 10° |
| `presizing(P, th0, T)` | moteur, angle, durée | structure `S` | calculs du profil triangulaire |
| `verifier_*` | structures `T` et `P` | affichage | calculs de la section 8 |
| `construire_simulink_lqr(...)` | modèle, gain | nom du modèle | crée le `.slx` bloc par bloc |

### Zoom sur `integrate` : la boucle de simulation

À chaque période $T_s = 1{,}5$ ms :

1. **Mesure** : $x_m = x + [\text{biais};\ 0;\ 0]$ (l'IMU peut être biaisée).
2. **Commande** : LQR $u = K_r x_m$, ou PID ; saturation à ±12 V ; anti-emballement de l'intégrale pour le PID.
3. **Retard** éventuel : la commande passe par une file d'attente de `P.retard` échantillons.
4. **Intégration** : un pas de **Runge-Kutta d'ordre 4** des équations de `rhs` (la tension est constante pendant la période, comme avec un vrai calculateur).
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

### Console (extraits, roue CAO, moteur 30:1)

```
Seuil de chute : theta_chute = asin(tau_max/k_g) = asin(1.373/3.483) = 23.2 deg
J_p = 4.9666e-02 kg.m^2, J_2 = 4.7379e-03 kg.m^2, k_g = 3.4825 N.m/rad, pole instable = 8.37 rad/s
Kr = [  173.36    18.541    0.7643]
tau_req = 0.747 N.m (tau_s = 1.373) -> marge +83.9 %
theta0,max (simulation) = 10.84 deg
theta0 = +10 deg : ok = 1, w_max = 28.8 rad/s (83 % w_nl), t(theta=0) = 0.249 s
Plage de N admissible (pente 15%, 5 km/h) : [1.06 ; 2.93]
N_dir = 2 : couple servo = 0.319 N.m (46 % du calage 0.696 ; critere <= 70 %) -> OK
Batterie 14.8 V x 10 Ah = 148 Wh ; autonomie avec 60 W = 148 min
```

### Fichiers écrits

| Fichier | Contenu |
|---|---|
| `results_LQR.png` | réponse du LQR à ±10° (4 courbes) |
| `carte_faisabilite.png` | carte (masse de roue, angle initial) |
| `resultats_pid.png` | PID contre LQR |
| `simulink_vs_script.png` | validation croisée Simulink / script |
| `parametres_simulink.mat` | paramètres pour Simulink |
| `pendule_lqr_simple.slx` | modèle Simulink du LQR |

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
