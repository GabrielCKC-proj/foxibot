# Communication Protocol — Foxibot
## Jetson Orin Nano ↔ STM32 Motor Controller

## Objectif

Ce document spécifie le contrat de communication entre la Jetson Orin Nano et le STM32 (NUCLEO-L432KC) du prototype actuel de Foxibot.

Le protocole reste indépendant de ROS, de la cinématique et du comportement haut niveau.

---

# I. Décisions d’architecture

## 1. Framing

Format retenu :

```text
[START][TYPE][VERSION][LEN][PAYLOAD][CRC]
```

Le récepteur cherche `START`, lit l’en-tête, vérifie que `LEN` est plausible, lit le payload et le CRC, puis valide la trame.

Le byte `START` peut apparaître dans le payload. La resynchronisation repose donc sur :

```text
START détecté
   ↓
LEN plausible
   ↓
CRC valide
```

Si la trame candidate est invalide, elle est rejetée et le décodeur recommence à chercher `START`.

---

## 2. Structure de trame

### START
Début d’une trame candidate.

### TYPE
Identifie le type de message.

Messages V1 :
- `SERVO_COMMAND`
- `ARM_STATE`
- `HEARTBEAT`
- `STATUS`

### VERSION
Version du `TYPE` concerné.

Exemples :

```text
SERVO_COMMAND V1
SERVO_COMMAND V2
STATUS V1
STATUS V2
```

### LEN
Longueur du payload en octets.

### PAYLOAD
Données propres à `TYPE + VERSION`.

### CRC
CRC 16 bits calculé sur :

```text
TYPE + VERSION + LEN + PAYLOAD
```

`START` et le champ CRC lui-même sont exclus du calcul.

---

## 3. Représentation des données

### Endianness

Tous les champs multi-octets sont transmis en **little-endian**.

Exemple :

```text
0x1234 → 0x34 0x12
```

### Angle servo

```text
Type  : int16_t
Échelle : 0.01°
Plage : -327.68° à +327.67°
```

Exemples :

```text
100    → 1.00°
12345  → 123.45°
-9000  → -90.00°
```

---

## 4. CRC

CRC retenu :

```text
CRC-16/CCITT-FALSE
```

Paramètres :

```text
Width  : 16 bits
Poly   : 0x1021
Init   : 0xFFFF
RefIn  : false
RefOut : false
Check  : 0x29B1
```

Polynôme :

```text
x^16 + x^12 + x^5 + 1
```

Vecteur de test :

```text
"123456789" → 0x29B1
```

---

## 5. Messages V1

### SERVO_COMMAND V1

Direction :

```text
Jetson → STM32
```

Période :

```text
20 ms = 50 Hz
```

Payload :

```text
[ID_SERVO][SENS][ANGLE]
```

Avec :

```text
ID_SERVO : uint8_t, 0 à 11, utilisé directement comme voie du PCA9685
SENS     : 0 ou 1 (autre valeur : trame rejetée) ; ignoré par le firmware actuel
ANGLE    : int16_t, échelle 0.01°, little-endian ; le firmware n’applique que 0 à 18000 (0° à 180°)
```

---

### ARM_STATE V1

Direction :

```text
Jetson → STM32
```

Payload :

```text
arm_state : uint8_t
```

Valeurs :

```text
0 = DISARMED
1 = ARMED
```

Le STM32 démarre en `DISARMED`.

Les trames peuvent être reçues et décodées en état `DISARMED`, mais elles ne doivent pas provoquer de mouvement tant qu’un armement explicite n’a pas été reçu.

En `DISARMED`, les SERVO_COMMAND sont décodées mais ignorées.

Une demande `ARMED` est refusée tant qu’aucun HEARTBEAT valide n’a été reçu, et toujours refusée en FAULT. Une demande `DISARMED` est acceptée à tout moment.

---

### HEARTBEAT V1

Direction :

```text
Jetson -> STM32
```

Payload vide :

```text
LEN = 0
```

Période :

```text
200 ms = 5 Hz
```

Le heartbeat signifie uniquement :

```text
"je suis vivant"
```

---

### STATUS V1

Direction :

```text
STM32 → Jetson
```

Période nominale :

```text
500 ms = 2 Hz
```

Un `STATUS` est aussi envoyé immédiatement quand `ARM_STATE` change sur demande, et au passage en FAULT. Les erreurs CRC et protocole sont signalées dans le STATUS périodique suivant (500 ms max).

Payload :

```text
ARM_STATE            : uint8_t
WATCHDOG_STATE       : uint8_t
CRC_ERROR_COUNT      : uint16_t
PROTOCOL_ERROR_COUNT : uint8_t
PROTOCOL_ERROR_CODE  : uint8_t
PROTOCOL_ERROR_VALUE : uint8_t
```

Taille actuelle :

```text
7 octets
```

`PROTOCOL_ERROR_COUNT` est saturant :

```text
0 → ... → 255 → 255
```

Il ne reboucle pas à 0.

Erreurs prévues :

```text
UNKNOWN_TYPE
UNKNOWN_VERSION
INVALIDE_FRAME_LENGTH
```

`PROTOCOL_ERROR_VALUE` contient la valeur reçue ayant provoqué l’erreur.

Exemples :

```text
UNKNOWN_TYPE    + TYPE reçu
UNKNOWN_VERSION + VERSION reçue
```

Codes : 0 = NONE, 1 = UNKNOWN_TYPE, 2 = UNKNOWN_VERSION, 3 = INVALIDE_FRAME_LENGTH.

`PROTOCOL_ERROR_VALUE` vaut toujours 0 dans le firmware actuel (le décodeur efface la trame avant de signaler l’erreur).

---

### Exclus de V1

```text
ACK / NACK
messages capteurs
champs brushless futurs
placeholders inutilisés
```

---

## 6. Timing, watchdog et erreurs

### Fréquences

```text
SERVO_COMMAND : 20 ms  = 50 Hz
HEARTBEAT     : 200 ms = 5 Hz
STATUS        : 500 ms = 2 Hz
WATCHDOG      : 600 ms
```

### Perte du heartbeat Jetson côté STM32

Le watchdog ne démarre qu’à la réception du premier HEARTBEAT valide.
Avant ce premier HEARTBEAT, une demande `ARMED` est refusée.

Après `600 ms` sans HEARTBEAT valide :

```text
timeout heartbeat
      ↓
WATCHDOG_STATE = FAULT, ARM_STATE = DISARMED
      ↓
STATUS envoyé immédiatement
      ↓
pose de repli locale
      ↓
coupure de toutes les sorties PWM
```

Pose de repli, stockée dans le STM32 : les 4 genoux (voies 2, 5, 8 et 11) à 9000 (90,00°), un par seconde. Elle dure environ 4 s et bloque la boucle principale : pendant ce temps, aucune trame n’est lue et aucun STATUS n’est envoyé.

Le FAULT est mémorisé jusqu’au reset du STM32 : en FAULT, les demandes `ARMED` sont ignorées et les SERVO_COMMAND n’ont aucun effet.

Pas de reprise automatique.

---

### Perte du STM32 côté Jetson

Le STM32 n’envoie pas de HEARTBEAT : son `STATUS` périodique (500 ms) en tient lieu.

Après `1000 ms` sans STATUS STM32 valide (2 périodes manquées) :

```text
MCU OFFLINE affiché dans l’UI
      ↓
arrêt des commandes normales
      ↓
5 commandes DEFAULT_POSE
espacées de 20 ms
      ↓
défaut latched
```

La reprise est volontaire.

L’utilisateur doit soit :
- éteindre/rallumer Foxibot ;
- relancer le launch/script côté Jetson.

Au redémarrage :

```text
communication relancée
      ↓
DISARMED
      ↓
heartbeat valide
      ↓
armement explicite
      ↓
reprise des mouvements
```

---

### CRC invalide

```text
trame rejetée
CRC_ERROR_COUNT++
heartbeat watchdog non réarmé
```

Le nombre d’erreurs CRC est purement diagnostique.

Il n’existe pas de seuil CRC provoquant directement l’arrêt du robot.

---

### LEN invalide

```text
trame rejetée (LEN > 7, LEN ≠ 0 pour un HEARTBEAT, ou LEN = 0 pour un autre TYPE)
resynchronisation
retour SEARCH_START
PROTOCOL_ERROR_COUNT++
PROTOCOL_ERROR_CODE  = INVALIDE_FRAME_LENGTH
PROTOCOL_ERROR_VALUE = 0
signalé dans le STATUS périodique suivant (500 ms max)
```

---

### TYPE inconnu

```text
trame rejetée
PROTOCOL_ERROR_COUNT++
PROTOCOL_ERROR_CODE  = UNKNOWN_TYPE
PROTOCOL_ERROR_VALUE = 0 (TYPE reçu prévu, pas encore implémenté)
signalé dans le STATUS périodique suivant (500 ms max)
```

---

### VERSION inconnue

```text
trame rejetée
PROTOCOL_ERROR_COUNT++
PROTOCOL_ERROR_CODE  = UNKNOWN_VERSION
PROTOCOL_ERROR_VALUE = 0 (VERSION reçue prévue, pas encore implémentée) 
signalé dans le STATUS périodique suivant (500 ms max)
```

Le payload ne doit pas être interprété avec une autre version.

---

## 7. Sérialisation

Choix retenu :

```text
sérialisation champ par champ
```

Pas de struct packée envoyée directement avec `memcpy`.

Exemple conceptuel :

```text
write(TYPE)
write(VERSION)
write(LEN)
write(PAYLOAD fields)
write(CRC)
```

Même principe côté décodage.

Les champs multi-octets sont écrits et lus explicitement en little-endian.

---

## 8. Décodeur

Choix retenu :

```text
machine à états incrémentale
```

Exemple :

```text
SEARCH_START
    ↓
READ_HEADER
    ↓
READ_PAYLOAD
    ↓
READ_CRC
    ↓
VALIDATE
    ↓
DISPATCH
```

En cas d’erreur :

```text
RESYNC → SEARCH_START
```

Cette FSM UART est distincte de l’état de sécurité du STM32 (`ArmState` : `DISARMED` / `ARMED`, et `WatchdogState` : `OK` / `FAULT`).

---

# II. Résumé rapide

| # | Décision | Choix |
|---|---|---|
| 1 | Framing | Start byte + length |
| 2 | Structure | `[START][TYPE][VERSION][LEN][PAYLOAD][CRC]` |
| 3 | Représentation | Little-endian, angle `int16_t` à 0.01° |
| 4 | CRC | CRC-16/CCITT-FALSE |
| 5 | Messages V1 | SERVO_COMMAND, ARM_STATE, HEARTBEAT, STATUS |
| 6 | Timing / sécurité | 50 Hz / 5 Hz / 2 Hz, watchdog 600 ms |
| 7 | Sérialisation | Champ par champ |
| 8 | Décodeur | FSM incrémentale |

---

# III. Tests minimum

- CRC `"123456789" → 0x29B1`
- encode → decode
- little-endian
- trame valide
- CRC invalide
- trame tronquée
- LEN invalide
- TYPE inconnu
- VERSION inconnue
- resynchronisation
- watchdog
- saturation du compteur protocole
- STATUS après erreur (dans le STATUS périodique suivant, 500 ms max)

# IV. Constantes numériques (fixées dans le code)

- `START` = `0xAA`
- `TYPE` : SERVO_COMMAND = 0, ARM_STATE = 1, HEARTBEAT = 2, STATUS = 3
- `VERSION` = 1 pour tous les messages V1
- `PROTOCOL_ERROR_CODE` : NONE = 0, UNKNOWN_TYPE = 1, UNKNOWN_VERSION = 2, INVALIDE_FRAME_LENGTH = 3
- `ID_SERVO` : `uint8_t`, de 0 à 11 (au-delà, trame rejetée)
- `LEN` maximal : 7 octets