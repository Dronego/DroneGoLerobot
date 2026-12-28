# Servo Manager v0.6 — Téléopération progressive

28 décembre 2026. Deux bras assemblés et calibrés ; les six sens Leader déclarés non inversés. Le Follower utilise sa carte habituelle et le Leader une nouvelle carte : l'ancienne calibration Leader contient encore l'identifiant USB de la carte utilisée lors de sa calibration. Les deux ports doivent être physiquement vérifiés.

## Installation

Dans le dossier existant avec les deux fichiers JSON, lancer `python servo_manager_v06.py` (PySerial 3.5, Python 3.9). Ouvrir http://127.0.0.1:8080. Interface de maintenance historique : `python servo_manager_v06.py --maintenance` (un seul bus, calibration, postures/séquences). Simulation : `--demo`.

## Premier essai

1. Base du Follower fixée, bras soutenu, zone dégagée, alimentation de chaque carte adaptée et coupure physique disponible. Sélectionner les deux ports distincts et connecter en observation.
2. Cliquer « Mesurer référence », déplacer uniquement la base du Leader d'au moins 30 pas (~2,64°), puis « Confirmer déplacement Leader » (saisir LEADER). Le Follower doit rester immobile (tolérance 8 pas). Ce contrôle ne remplace pas l'identification physique des câbles.
3. Si nécessaire, cliquer « Réassocier port Leader » (ASSOCIER). Le fichier original est sauvegardé sous un nom horodaté ; seuls son port et une date d'association changent. La calibration Follower reste inchangée.
4. Vérifier les douze positions et les projections. Autoriser les commandes Follower, puis activer le couple axe par axe (soutenir chaque articulation avant activation).
5. Choisir F1. Si l'écart de projection est supérieur à 30 pas, rapprocher doucement le Leader de la posture réelle du Follower ou utiliser « Aligner un pas » sous contrôle visuel. Chaque pas est limité à 20 unités d'encodeur. Les six couples Follower doivent être actifs et les positions stabilisées.
6. Lorsque l'écart est ≤30 pas, « Armer le suivi » (SUIVRE), puis « Un pas de suivi ». Vérifier le sens et le retour. « Suivi continu » (EXECUTER) uniquement sous surveillance directe. Tester chaque axe séparément ; le suivi collectif n'est disponible qu'après réalisation et stabilisation d'un pas de mouvement sur chacun des six axes dans la session.
7. « Interrompre » ou « Verrouiller » arrête les futures consignes, en maintenant le couple et la dernière consigne. COUPLE OFF est une opération distincte pouvant entraîner une chute du bras. Soutenir le bras. Fermer l'onglet ou perdre la liaison arrête les demandes de suivi, mais ne coupe pas la puissance.
8. Le contrôle continu expire après trois secondes sans requête ; un suivi armé ou en pas à pas expire après 60 secondes. Après une interruption, réaligner si nécessaire et réarmer explicitement.

## Protections et limites

- Le Leader est protégé par une interface bus sans écriture ; pas d'activation de couple ni d'EEPROM.
- Les consignes Follower sont bornées par leur calibration et leurs limites EEPROM, au plus 20 pas par commande, vitesse brute 1–50, accélération brute 3. Les commandes sont successives, non synchronisées matériellement.
- Retour de position : tolérance 8 pas, attente jusqu'à 4 s ; erreur ou absence de réponse bloque les nouvelles consignes. Aucune libération automatique du couple.
- La projection conserve la correspondance trois points v0.5. Le passage 4095/0 reste non pris en charge. La calibration doit représenter les mêmes postures physiques. Les courses ne garantissent pas la sécurité géométrique : ni anticollision, ni régulation d'effort, ni arrêt matériel automatique.
- Enregistrement CSV local `teleop.csv` (échantillons des deux positions, projection, consigne, courant/charge bruts et états) déclenché par l'utilisateur. Non temps réel déterministe ; débit variable selon navigateur/USB. Les données privées restent locales.
- Testé en simulation : tests hérités v0.3/v0.4/v0.5, ouverture de deux bus, confirmation identité, réassociation avec sauvegarde, alignement, suivi unitaire, arrêt, expiration, rejet de faute et interdiction d'écriture Leader ; syntaxe Python 3.9 et JavaScript, API HTTP. Validation physique v0.6 à réaliser.
