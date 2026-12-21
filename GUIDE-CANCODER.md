# Mise en service du swerve avec quatre CANcoders

Ce projet Java utilise WPILib 2026, REVLib et Phoenix 6 sur roboRIO. Chaque CANcoder fournit l’angle initial. Le PID utilise ensuite l’encodeur relatif du moteur de direction et le programme compare les deux mesures à chaque cycle.

**Mode de mise en service actif.** Dans `Constants.java`, `kCommissioningMode = true` limite les commandes de traction et de direction à 10 % dans tous les modes, y compris en autonome. Les limites de courant restent à 30 A. Ce plafond ne garantit ni la vitesse réelle ni la sécurité du robot. Ne teste pas une trajectoire autonome avec cette configuration de mise en service.

## IDs CAN

Identifie les coins depuis l’arrière du robot, en regardant vers son avant. Le moteur de traction fait rouler la roue. Le moteur de direction fait pivoter le module.

| Module | SPARK MAX de traction | SPARK MAX de direction | CANcoder |
| --- | ---: | ---: | ---: |
| Avant gauche | 8 | 7 | 11 |
| Avant droit | 6 | 5 | 12 |
| Arrière gauche | 2 | 1 | 13 |
| Arrière droit | 4 | 3 | 14 |

Les IDs des SPARK MAX viennent du projet d’origine. Les IDs 11 à 14 sont les valeurs proposées pour tes capteurs. Si tu gardes les IDs déjà programmés sur ton robot, remplace les valeurs correspondantes dans [Constants.java](src/main/java/frc/robot/Constants.java), dans `DriveConstants`. Vérifie les 12 correspondances, ainsi que les IDs des autres appareils sur le bus. Changer une valeur Java indique au programme quel appareil lire ou commander. Pour reprogrammer un ID dans un appareil, utilise l’outil du fabricant.

## 1. Câbler et attribuer les IDs

1. Robot hors tension, raccorde chaque CANcoder à son alimentation et au bus CAN natif du roboRIO. Sur le modèle précâblé CTRE, rouge = V+, noir = masse, jaune = CAN High et vert = CAN Low. Vérifie le brochage de ta variante et la plage d’alimentation de 6 à 16 V dans la fiche. Les deux extrémités du bus doivent être terminées. Fixe et centre chaque aimant selon le guide CTRE. [Fiche et guide du CANcoder](https://store.ctr-electronics.com/products/cancoder)
2. Robot désactivé et PC relié au roboRIO, ouvre Phoenix Tuner X et la page **Devices**. Choisis chaque CANcoder, vérifie que le firmware est compatible avec Phoenix 6 FRC 2026 et affecte son ID. Si plusieurs capteurs neufs partagent le même ID, configure-les individuellement. Étiquette chaque appareil et vérifie que les quatre apparaissent ensemble une fois le bus remonté. [Attribution des IDs dans Tuner X](https://v6.docs.ctr-electronics.com/en/stable/docs/troubleshooting/canbus-troubleshooting.html) · [Phoenix 6 pour FRC 2026](https://v6.docs.ctr-electronics.com/en/stable/docs/yearly-changes/yearly-changelog.html)
3. Pour modifier l’ID d’un moteur, configure son **SPARK MAX** avec **REV Hardware Client 2**. Connecte-le en USB, sélectionne le bon contrôleur, règle son **CAN ID**, enregistre et vérifie-le. Fais correspondre l’ID au tableau ou ajuste la constante pour ce moteur. [Configuration des SPARK MAX](https://docs.revrobotics.com/rev-hardware-client/ion/spark-max)

## 2. Régler le sens et le zéro

1. Robot désactivé, tourne le module à la main si sa mécanique le permet. Vu d’au-dessus, une rotation antihoraire du module doit faire augmenter son angle. Dans Tuner X, règle **Sensor Direction** si le sens de l’angle absolu doit être corrigé. Le graphe de position peut sauter au passage entre les deux extrémités de sa plage, ce qui est normal.
2. Aligne la roue sur l’axe avant-arrière, dans la position de référence vers l’avant (0°, pas la position à 180°). Dans la page de l’appareil, utilise le bouton de mise à zéro du CANcoder. Tuner X enregistre le `Magnet Offset` dans le capteur. Vérifie que **Absolute Position** est proche de zéro, puis répète pour chaque roue. Le programme reprend les réglages enregistrés dans chaque CANcoder. [Réglage du CANcoder](https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/cancoder/index.html)
3. Si tu refais une calibration, redémarre le code après avoir enregistré les réglages. La synchronisation et sa vérification exigent que le robot soit désactivé et les modules immobiles.

## 3. Compiler, déployer et vérifier

1. Ouvre le dossier qui contient `build.gradle` dans VS Code WPILib 2026. Vérifie le numéro d’équipe 11098 dans `.wpilib/wpilib_preferences.json`.
2. Lance **WPILib: Build Robot Code** avec Internet pour récupérer les dépendances. PC connecté au robot, lance **WPILib: Deploy Robot Code** et laisse le robot désactivé pendant l’initialisation. [Compilation et déploiement](https://docs.wpilib.org/en/stable/docs/software/vscode-overview/deploying-robot-code.html)
3. Ouvre SmartDashboard. Vérifie `Swerve/Ready = true`. Sous `Swerve/CANcoder 11/` à `14/` (ou tes IDs), **Valid** indique si la lecture est utilisable et **Synchronized** indique si le SPARK MAX de direction a reçu sa position initiale. Si un **Valid** reste faux, vérifie l’ID, le CAN, l’alimentation et l’aimant. Si **Valid** est vrai mais **Synchronized** reste faux robot désactivé, vérifie l’ID et la connexion du SPARK MAX de direction.
4. Robot désactivé, bouge chaque module à la main si possible. Vérifie que **Absolute Degrees** et **Relative Degrees** du bon coin suivent le mouvement dans le même sens. Ils doivent tous deux être près de 0° lorsque la roue est alignée sur sa référence. Un écart qui augmente en tournant indique qu’il faut vérifier le sens ou le rapport de réduction de la direction.
5. Pour le premier essai, place le robot sur des supports stables avec les quatre roues levées. Active la téléop et donne de petites consignes de translation, puis de rotation. Vérifie que chaque roue répond au bon module. La commande peut faire pivoter une roue de moins de 90° et inverser son moteur de traction pour obtenir le même déplacement.

## 4. Autorisation de mouvement et dépannage

- Avant toute activation, place le robot sur des supports stables, roues dégagées, et garde les personnes à distance. Prévois une personne prête à désactiver le robot. [Précautions WPILib](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-1/basic-robot-wiring.html)
- Vérifie `Configured`, `Motors OK`, `Valid` et `Synchronized` pour chaque module. Si `Configured` reste faux, vérifie les messages de la Driver Station et corrige le problème avant de redémarrer. Compare les deux angles sur une rotation. Une erreur de rapport, de sens ou de zéro peut subsister même quand le tableau indique que les modules sont prêts.
- Branche une manette Xbox ou une Logitech F310 en mode X sur le port 0 de la Driver Station. Le programme utilise `CommandXboxController`. Le stick gauche commande la translation (axes 1 et 0) et le stick droit la rotation (axe 4). Confirme leur sens dans la Driver Station. En téléop, recentre les trois axes pour obtenir `Swerve/Joystick Armed = true`. Un débranchement ou un défaut impose un nouveau passage au neutre. En autonome et en test, le joystick ne commande pas les roues.
- Vérifie aussi `Swerve/Gyro Ready` pour la conduite relative au terrain. Le navX sur MXP SPI doit être connecté et calibré. Le cap initial se fixe avec le robot désactivé. Une rotation du châssis vers la gauche doit augmenter le cap. Maintiens le bouton A (1) pour la conduite relative au robot. Le bouton B (2) remet le cap à zéro en téléop. Après une perte du gyro, désactive et vérifie le cap avant de repartir.
- Une mesure d’angle de plus de 100 ms, une santé magnétique de plus de 600 ms, un aimant rouge ou invalide, un défaut moteur détecté ou un écart supérieur à 20° coupe les commandes des quatre modules. Ces seuils sont des valeurs de départ à valider sur le matériel. Le signal magnétique peut arriver moins souvent que la position.
- Corrige la cause, puis désactive et attends la resynchronisation des quatre modules avec un écart initial au plus égal à 3°. Si la synchronisation échoue, immobilise les modules et redémarre le programme après diagnostic. Vérifie le cap et recale la pose avant tout essai autonome. Le logiciel ne peut pas reconstituer les déplacements pendant une perte de mesure.
- Le fichier de réglages PathPlanner et les trajectoires ne sont pas fournis. Les valeurs par défaut du modèle physique doivent être mesurées avant toute utilisation autonome.

Le test de bureau se lance avec `./gradlew.bat build`. Il contrôle les consignes logicielles en simulation. Il ne vérifie pas les branchements, le sens mécanique ou la distance de freinage.
