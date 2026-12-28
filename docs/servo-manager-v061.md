# DroneGo Servo Manager v0.6.1 — récupération ciblée

## Incident du 28 décembre 2026

Sur le matériel, les deux ports ont été associés et identifiés. F1 était en couple ON. F2 était en couple OFF à 1963, alors que le minimum logiciel calibré est 2023. Écart de 60 pas bruts (environ 5,27°). L2 était à 1893, un pas sous son minimum 1894. Le refus v0.6 est normal ; la cause mécanique du décalage n'a pas été établie.

## Nouvelle fonction

La v0.6.1 conserve la v0.6 et les deux calibrations. Une exception locale au contrôle logiciel est proposée uniquement pour un Follower à 100 pas bruts au maximum hors plage, après contrôle des deux bus, état sain, arrêt du mouvement et autorisation explicite. Le trajet doit être physiquement libre, la position actuelle mécaniquement sûre, le bras fixé et soutenu. Ne pas utiliser cette fonction en présence d'une butée ou d'un coincement.

- Confirmation RECUPERER : consigne à la position réelle, puis activation du couple si nécessaire. Même cela peut entraîner un mouvement réel.
- Un clic distinct pour chaque pas de 10 au maximum, vitesse brute 20, accélération brute 3 ; uniquement dans le sens du retour dans la plage. Vérification des limites matérielles, mode position, retour de consigne, stabilisation et absence de dérive des autres axes.
- Aucun pas automatique, écriture EEPROM, élargissement de calibration ou commande au Leader. Interruption sur anomalie, délai de stabilisation de 5 s ou inactivité de 60 s ; couple et dernière consigne conservés. Une coupure physique reste indispensable.
- Le suivi normal est indisponible pendant la récupération ou si un axe Follower reste hors plage. L2 doit être ramené manuellement dans sa plage, sans forcer.

## Essai à effectuer

Lancer `python servo_manager_v061.py`, connecter en observation, identifier physiquement les deux bus, autoriser les commandes. Garder le bras entièrement soutenu et le trajet libre. Sur F2, utiliser Maintenir / Récupérer seulement si l'excursion actuelle est mécaniquement sûre et libre, puis attendre la stabilisation avant chaque Pas vers plage. Vérifier la télémétrie après chaque clic. Interrompre en cas de mouvement inattendu, bruit, effort anormal ou contact ; ne pas multiplier les tentatives. Si la position n'est pas sûre, vérifier la mécanique et la calibration avant toute activation. Le bouton COUPLE OFF peut provoquer une chute ; soutenir avant de l'utiliser.

## Tests

Autotests hérités et nouveau test simulé : F2 de 1963 → 2023 en six pas ; retour par le côté haut ; refus au-delà de 100 pas et hors limites matérielles ; refus des autres commandes moteur durant la récupération ; requête périmée rejetée ; annulation sans libération automatique du couple ; calibrations et autres axes inchangés. Syntaxe Python 3.9 et JavaScript vérifiées. Pas encore d'essai matériel v0.6.1.
