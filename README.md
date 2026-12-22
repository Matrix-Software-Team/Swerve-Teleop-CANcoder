# Matrix · FRC 11098 | Swerve Teleop

[English overview](#english-overview) · [Guide de mise en service](GUIDE-CANCODER.md) · [Tests](src/test/java/frc/robot/SwerveSafetyTest.java)

Chaque roue du robot peut **rouler et pivoter indépendamment**. Le pilote peut donc avancer, se déplacer de côté et tourner en même temps. Ce projet Java utilise WPILib 2026 pour calculer la vitesse et l’angle des quatre roues à partir d’une manette Xbox.

> **Mode de mise en service actif.** Dans [Constants.java](src/main/java/frc/robot/Constants.java), `kCommissioningMode = true` limite les commandes de traction et de direction à 10 %. Ce chiffre ne correspond pas à une vitesse mesurée. Les réglages et les trajectoires PathPlanner ne sont pas fournis.

## Piloter le robot

La manette utilise le port **0** de la Driver Station. Après activation en téléop, reconnexion ou défaut, recentre les deux sticks pour que `Swerve/Joystick Armed` passe à `true`.

| Commande | Effet |
| --- | --- |
| Stick gauche | Déplacer le robot vers l’avant, l’arrière ou les côtés |
| Stick droit, axe horizontal | Faire tourner le châssis |
| A maintenu | Utiliser l’avant du robot comme repère. Relâcher pour revenir au repère du terrain |
| B en téléop | Définir le cap actuel comme zéro si le gyroscope est prêt |

**Exemple.** Si le robot a fait un quart de tour, pousser le stick vers l’avant garde la même direction sur le terrain. Avec A maintenu, la même action suit le nez du robot.

## Quel capteur mesure quoi ?

| Capteur | Ce qu’il mesure | Comment le programme s’en sert |
| --- | --- | --- |
| CANcoder | L’angle du module par rapport au châssis | Initialise la direction et détecte un écart avec l’encodeur relatif. |
| Encodeur du moteur de direction | La rotation du moteur depuis la synchronisation | Permet de corriger l’angle de la roue pour atteindre la consigne. |
| Encodeur du moteur de traction | La rotation du moteur qui fait rouler la roue | Permet de calculer la distance parcourue et la vitesse de la roue. |
| Gyroscope navX | Le cap du châssis | Permet de conduire par rapport au terrain et contribue à l’estimation de la position. |

La caméra prévue pour l’intersaison apporterait une information complémentaire. Elle permettrait de savoir où se trouve le robot par rapport à une cible visible, même si l’estimation issue des roues a dérivé.

## Démarrage et configuration

- [Main.java](src/main/java/frc/robot/Main.java) lance le programme avec WPILib.
- [Robot.java](src/main/java/frc/robot/Robot.java) initialise les composants, exécute les commandes à chaque cycle et gère les changements de mode. Il lance la commande autonome sélectionnée, l’annule au passage en téléop et annule toutes les commandes à l’entrée en mode test.
- [Constants.java](src/main/java/frc/robot/Constants.java) regroupe les dimensions du châssis, les identifiants CAN, les rapports de réduction et les réglages de direction. Il définit aussi les limites de commande, les seuils de synchronisation et les paramètres de la manette et de PathPlanner.
- [build.gradle](build.gradle) définit la version de Java, les dépendances, les tests JUnit et le déploiement sur le roboRIO.

## Suivre une commande dans le code

1. [RobotContainer.java](src/main/java/frc/robot/RobotContainer.java) associe les axes et boutons aux commandes et configure le sélecteur autonome.
2. [SwerveJoystickCmd.java](src/main/java/frc/robot/commands/SwerveJoystickCmd.java) vérifie la manette, ignore les petits écarts autour du centre et limite les variations brusques. WPILib calcule ensuite un angle et une vitesse par roue.
3. [SwerveSubsystem.java](src/main/java/frc/robot/subsystems/SwerveSubsystem.java) vérifie que les quatre modules sont prêts, distribue les consignes et estime la position du robot avec les roues et le gyroscope navX.
4. [SwerveModule.java](src/main/java/frc/robot/subsystems/SwerveModule.java) commande les deux moteurs d’une roue via les SPARK MAX. Le CANcoder donne l’angle absolu au démarrage. Ensuite, le contrôleur PID corrige la direction à partir de l’encodeur relatif, dont la mesure reste comparée au CANcoder.

Une roue peut inverser son sens de roulement pour tourner moins. Par exemple, pour rouler vers l’arrière avec une roue déjà orientée vers l’avant, il suffit d’inverser la traction.

## Du CANcoder au mouvement de la roue

Pour chaque roue, un moteur assure la traction et un autre règle la direction. Le CANcoder mesure l’angle absolu du module, même si la roue a tourné quand le robot était éteint.

1. **Au démarrage, robot désactivé**, le programme vérifie la fraîcheur des mesures et l’état de l’aimant. Il copie l’angle absolu dans l’encodeur relatif de direction, puis vérifie que les deux angles concordent à 3° près.
2. **En mouvement**, le correcteur PID compare l’angle demandé à celui de l’encodeur relatif. Le programme réduit la traction tant que la roue ne pointe pas dans la bonne direction.
3. **En cas de défaut**, une lecture invalide ou un écart supérieur à 20° après synchronisation entraîne l’arrêt des quatre modules. Le robot doit repasser en mode désactivé pour se resynchroniser. SmartDashboard affiche les angles, leur écart et l’état de chaque module.

[SwerveSafetyTest.java](src/test/java/frc/robot/SwerveSafetyTest.java) contient deux tests de simulation. Le premier vérifie les changements de mode, le retour au neutre et la récupération après un défaut de capteur. Le second vérifie qu’une roue peut réduire sa rotation en inversant la traction. Pour une consigne de 150° depuis 0°, la roue pivote de −30° et roule en sens inverse.

## Objectifs de l’intersaison

Nous prévoyons deux évolutions qui ne sont pas encore implémentées.

- **Machine à états (State Machine).** Nous voulons organiser les comportements du robot et définir quand il peut passer de l’un à l’autre. Par exemple, le pilote pourrait demander un alignement, puis reprendre la main à tout moment.
- **Alignement automatique sur un AprilTag.** Nous voulons utiliser une caméra pour repérer le marqueur, puis corriger le décalage latéral, la distance et l’orientation du châssis. L’objectif est de retrouver la même position devant la cible en partant de plusieurs endroits.

Pour relier ces deux projets, nous proposons une séquence simple. Le pilote demande l’alignement, le robot vérifie que le marqueur est visible, ajuste sa position puis s’immobilise. Si la cible disparaît, la correction automatique s’arrête et le pilote peut reprendre la conduite.

## Compiler et tester sur ordinateur

Ouvre le dossier contenant `build.gradle` dans VS Code WPILib 2026. Avec Java 17 et une connexion Internet pour le premier téléchargement, lance dans PowerShell

```powershell
.\gradlew.bat build
```

Les deux tests vérifient notamment la réaction aux changements de mode, la récupération après un défaut de capteur et l’optimisation des angles. La simulation ne valide ni le câblage ni le sens réel des moteurs.

## Si le robot ne répond pas

| Indicateur SmartDashboard à `false` | Vérification |
| --- | --- |
| `Swerve/Ready` | Robot désactivé et modules immobiles, consulter `Valid` et `Synchronized` pour chaque CANcoder. Les IDs prévus sont 11 à 14. |
| `Swerve/Gyro Ready` | Vérifier la connexion et la calibration du navX. Le repère du terrain exige un gyro prêt. |
| `Swerve/Joystick Armed` | Vérifier le port 0, le mode téléop et le retour des sticks au centre. |

Avant le premier essai matériel, lire le [guide CANcoder](GUIDE-CANCODER.md) pour les IDs CAN, la calibration du zéro, le déploiement et les contrôles sur supports.

## English overview

Matrix FRC 11098 uses four independently steered wheels. The left stick moves the robot and the right stick turns it. Driving is field-relative by default. Hold **A** to drive relative to the robot or press **B** in teleop to zero the heading when the gyro is ready. Center the sticks after enabling or reconnecting the controller on port 0.

Each CANcoder supplies the initial wheel angle. The steering controller then uses the motor’s relative encoder and checks it against the absolute reading. If a module loses synchronization, all four modules stop.

**Commissioning mode limits drive and steering commands to 10%.** Run `.\gradlew.bat build` with WPILib 2026 and Java 17 to compile and run the desktop tests. See the [French setup guide](GUIDE-CANCODER.md) before hardware testing. Autonomous paths and PathPlanner settings are absent.

**Off-season plans.** We plan to build a state machine to coordinate manual driving and assisted alignment. We also plan to use a camera to align the robot with an AprilTag by correcting lateral offset, distance and heading.
