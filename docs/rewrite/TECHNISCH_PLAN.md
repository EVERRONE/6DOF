# Herschrijving 6DOF-arm — technisch plan

**Status:** voorstel, nog niet gebouwd
**Datum:** 2026-12-10
**Scope:** architectuur voor alle fases, fase 1 tot op bestandsniveau uitgewerkt

---

## 1. Architectuur

```
┌────────────────────────────────────────────────────────────┐
│ UI (browser op laptop of gsm)                              │
│ Vite + React + TypeScript + React Three Fiber              │
│ Alleen weergave en bediening, geen robotlogica             │
└──────────────────────────┬─────────────────────────────────┘
                           │ WebSocket /ws (JSON)  +  HTTP (statische UI)
┌──────────────────────────▼─────────────────────────────────┐
│ BREIN (Python 3.12, op je laptop)          http://<laptop>:8000
│  robot/      model, limieten, kalibratie                   │
│  kinematics/ FK, Jacobiaan, IK                             │
│  planning/   trajecten, botsingscontrole                   │
│  safety/     laatste check vóór elke beweging              │
│  programs/   opgeslagen posities en programma's            │
│  hardware/   protocol, verbinding met ESP32, simulator     │
│  api/        FastAPI-server voor de UI                     │
│  (later) vision/, world/, skills/, agent/                  │
└──────────────────────────┬─────────────────────────────────┘
                           │ WebSocket over WiFi (tekstregels protocol v4)
┌──────────────────────────▼─────────────────────────────────┐
│ ESP32-C6 "brug"                            http://robot.local
│  WiFi + WebSocket ↔ UART, waakhond, setup-pagina, OTA      │
│  (fase 4) grijperservo via PWM                             │
└──────────────────────────┬─────────────────────────────────┘
                           │ UART 921600 baud (Serial1)
┌──────────────────────────▼─────────────────────────────────┐
│ TEENSY 4.1 (nieuwe firmware, van nul geschreven)          │
│  stappen genereren, Hermite-queue, homing, eindschakelaars │
│  eigen waakhond: geen geldig bericht = gecontroleerde stop │
└────────────────────────────────────────────────────────────┘
```

**Kernregels**

1. **De Teensy beslist hoe er bewogen wordt, het brein beslist wat er bewogen wordt.** Over WiFi gaan alleen gebufferde trajecten. Er wordt nooit live gestuurd per stap.
2. **Elke beweging gaat door één pad:** plannen → veiligheidscheck → queue naar de Teensy. Er is geen tweede uitvoeringspad meer, zoals nu met `J`-streaming.
3. **Het brein is de enige plek met robotlogica.** De UI toont en vraagt, maar rekent niet.
4. **Er zijn twee waakhonden.** De ESP32 stopt als het brein stil valt. De Teensy stopt als de ESP32 stil valt.
5. **De simulator spreekt exact hetzelfde protocol als de Teensy.** Alles is te ontwikkelen en te testen zonder arm.

**Correctie op eerdere uitleg:** de UI draait op het brein, dus op je laptop (`http://<laptop>:8000`, ook bereikbaar vanaf je gsm). `robot.local` is de ESP32 zelf. Daar vind je alleen de WiFi-setup, de status en firmware-updates.

---

## 2. Technologiekeuzes

| Onderdeel | Keuze | Waarom |
|---|---|---|
| Teensy-firmware | C++, Arduino IDE + Teensyduino | Bestaande toolchain |
| ESP32-firmware | C++, Arduino IDE met esp32-core ≥ 3.0 (ondersteunt de C6) | Zelfde workflow als de Teensy |
| Brein | Python 3.12, `uv` voor afhankelijkheden | Ecosysteem voor vision en AI, draait op Windows |
| Brein-bibliotheken | `numpy`, `scipy`, `fastapi`, `uvicorn`, `websockets`, `pydantic`, `ruckig` | Allemaal pip-installeerbaar op Windows, geen exotische builds |
| Kinematica | Eigen implementatie in numpy (keten uit `URDFParser.ts` overgenomen) | 6 gewrichten is klein, zo hebben we volledige controle en geen zware afhankelijkheden |
| Trajecten | `ruckig` (schokbegrensd, jerk-limited) voor punt-naar-punt, eigen minimum-jerk + IK voor rechte lijnen | Vloeiend en bewezen, vervangt de handgemaakte interpolatie |
| Botsingen | Capsules per link (zoals de huidige `CollisionModel.ts`) + tafelvlak + door jou getekende obstakels | Snel genoeg om elk trajectpunt te controleren |
| Opslag | SQLite (`brain/data/arm.db`) | Posities, programma's, instellingen, logboek |
| UI | Vite, React 19, TypeScript 5, React Three Fiber, Tailwind, Zustand | CRA is verouderd; Vite is sneller en eenvoudiger |
| Tests | `pytest` (brein), `vitest` (UI) | |

---

## 3. Mappenstructuur

```
6DOF/
├── firmware/
│   ├── teensy/                 ← NIEUW, van nul (zie §6)
│   │   ├── teensy.ino
│   │   ├── hardware.h          ← pinnen, stappen/graad, richtingen (feiten)
│   │   ├── Stepper.{h,cpp}
│   │   ├── Trajectory.{h,cpp}  ← ringbuffer, bijvullen tijdens uitvoering
│   │   ├── Homing.{h,cpp}      ← niet-blokkerend
│   │   ├── Link.{h,cpp}        ← framing, CRC, heartbeat, USB + Serial1
│   │   ├── Protocol.{h,cpp}
│   │   ├── Watchdog.{h,cpp}
│   │   └── Storage.{h,cpp}
│   └── esp32-bridge/           ← NIEUW
│       ├── esp32-bridge.ino
│       ├── WifiSetup.{h,cpp}   ← verbinden of eigen setup-netwerk + setup-pagina
│       ├── Bridge.{h,cpp}      ← WebSocket ↔ UART
│       ├── Watchdog.{h,cpp}
│       └── Ota.{h,cpp}         ← firmware-update via WiFi
├── brain/                      ← NIEUW (Python)
│   ├── pyproject.toml
│   ├── brain/
│   │   ├── main.py             ← start server, verbindt met robot of simulator
│   │   ├── config.py
│   │   ├── robot/
│   │   │   ├── arm.yaml        ← geometrie van de links (meetgegevens)
│   │   │   ├── model.py        ← laadt arm.yaml
│   │   │   └── limits.py       ← limieten uit INFO van de firmware
│   │   ├── kinematics/
│   │   │   ├── fk.py           ← FK + Jacobiaan in één doorloop
│   │   │   └── ik.py           ← analytische kandidaten + DLS-verfijning + continuïteit
│   │   ├── planning/
│   │   │   ├── ptp.py          ← punt-naar-punt met ruckig
│   │   │   ├── linear.py       ← rechte lijn in de ruimte
│   │   │   ├── collision.py    ← capsules, tafel, obstakels
│   │   │   └── trajectory.py   ← Trajectory-type, opdelen in queue-punten
│   │   ├── safety/
│   │   │   └── guard.py        ← laatste controle, weigert met reden
│   │   ├── hardware/
│   │   │   ├── protocol.py     ← encoderen/decoderen protocol v4
│   │   │   ├── link_ws.py      ← verbinding met de ESP32
│   │   │   ├── link_serial.py  ← reserve: rechtstreeks via USB-kabel
│   │   │   ├── sim_teensy.py   ← virtuele Teensy, zelfde protocol
│   │   │   └── robot.py        ← Robot-klasse: home(), move(), stop(), state
│   │   ├── programs/
│   │   │   ├── model.py        ← blokken: Beweeg, LijnNaar, Wacht, Herhaal …
│   │   │   ├── runner.py       ← voert programma uit, pauze/hervat/stop
│   │   │   └── store.py        ← SQLite
│   │   └── api/
│   │       ├── server.py       ← FastAPI, serveert UI
│   │       └── ws.py           ← berichten met de UI
│   └── tests/
│       └── test_*.py
├── ui/                         ← NIEUW (Vite)
│   └── src/
│       ├── api/                ← WebSocket-client, types
│       ├── scene/              ← 3D-tweeling, preview-spoor, obstakels
│       ├── screens/            ← Live, Programmas, Opstelling, Developer
│       └── components/
├── legacy/                     ← oude webapp + firmware, alleen als naslag, weg na M6
├── stl_meshes/                 ← één bron, de UI serveert ze via het brein
└── docs/
```

---

## 4. Bedrading in fase 1

| Teensy 4.1 | ESP32-C6 | Opmerking |
|---|---|---|
| Pin 1 (TX1) | UART1 RX (voorstel GPIO20) | Beide 3,3V, geen level shifter |
| Pin 0 (RX1) | UART1 TX (voorstel GPIO21) | |
| GND | GND | Verplicht gedeeld |
| 5V-pin | 5V van de buck-converter | Zie voeding hieronder |

- Teensy-pins 0 en 1 zijn vrij.
- De GPIO-nummers van de C6 moeten we nog afstemmen op wat er op je bordje uitgevoerd is. Vermijd GPIO 4, 5, 8, 9 en 15 (strapping), 12 en 13 (USB) en 16 en 17 (UART0/console).
- De USB-kabel naar de Teensy is alleen nog nodig om te flashen en voor debugging.

### Voeding: de arm draait volledig los van de pc

Nu krijgt de Teensy zijn 5V via de USB-kabel van de pc. Dat moet weg, anders is WiFi zinloos.

```
24V-voeding ──┬──────────────► NOODSTOP ──► VMOT van beide CNC shields (motoren)
              │
              └──► buck-converter 24V → 5V (≥ 2 A)
                        ├──► Teensy VIN
                        └──► ESP32-C6 5V-pin
```

- **Eén buck-converter** (bijvoorbeeld een LM2596- of MP1584-module, ~€3) voedt zowel de Teensy als de ESP32.
- **Aftakken vóór de noodstop.** Zo blijven de Teensy en de ESP32 aan als de noodstop ingedrukt wordt: het brein ziet wat er gebeurd is en de arm weet na het vrijgeven nog waar hij staat. Alleen de motoren verliezen stroom. Nu valt bij een noodstop alles uit.
- **Teensy: de VUSB-VIN-verbinding doorsnijden** (het pad aan de onderkant van de Teensy 4.1). Anders duwen de buck-converter en de USB-poort van de pc tegen elkaar in zodra je de kabel insteekt om te flashen.
- Stel de buck-converter in op 5,0 V **voordat** je iets aansluit.

---

## 5. Protocol v4

### Framing

Het blijft tekst, zodat je het in een seriële monitor kunt lezen, maar elk bericht krijgt een volgnummer en een checksum:

```
<seq> <COMMANDO> <args...>*<crc8 hex>\n
```

Voorbeeld: `42 MOVJ 0 -30 60 -120 -90 0 40*3F`

- Het brein nummert de commando's. De Teensy antwoordt met hetzelfde nummer: `42 OK` of `42 ERR JOINT_RANGE J3`.
- Gebeurtenissen zonder vraag beginnen met `EV`, bijvoorbeeld `EV STATE ...` of `EV DONE ...`.
- Een regel met een foute CRC wordt genegeerd. Het brein stuurt opnieuw na een time-out.
- De ESP32 zet regels ongewijzigd door. Alleen `PING` en `ESTOP` behandelt hij ook zelf.

### Commando's van brein naar Teensy

| Commando | Betekenis | Vervangt |
|---|---|---|
| `HB` | Heartbeat, elke 100 ms | nieuw |
| `INFO` | Firmwareversie, capaciteiten, limieten, kalibratie, home-pose (JSON) | `CFG?`, `HP?` |
| `EN 0\|1` | Motoren aan/uit | `E` |
| `HOME <joints\|ALL>` | Homen | `H` |
| `STOP` | Gecontroleerd afremmen | `S`, `TQ STOP` |
| `ESTOP` | Onmiddellijk stoppen, motoren blijven aan | nieuw onderscheid |
| `TQ BEGIN <id>` | Nieuw traject starten | `TQ CLEAR` |
| `TQ PT <t_ms> <q1..q6> <v1..v6>` | Trajectpunt toevoegen (mag tijdens uitvoering) | `TQ PT` |
| `TQ GO` | Uitvoeren | `TQ RUN` |
| `TQ END` | Laatste punt is verzonden | nieuw |
| `CAL ...`, `HP ...` | Zelfde betekenis als nu | `CAL`, `HP` |
| `DIAG` / `DIAG RESET` | Diagnose | `MQ?`, `MQ RESET` |

`J` en `JR` verdwijnen. Joggen en punt-naar-punt bewegen worden ook trajecten die het brein plant. Zo is er één bewegingspad met dezelfde garanties.

### Gebeurtenissen van Teensy naar brein

| Gebeurtenis | Frequentie | Inhoud |
|---|---|---|
| `EV STATE` | 50 Hz (nu 10 Hz) | posities, snelheden, eindschakelaars, motoren aan, homed, queue-vulling |
| `EV TQ <id> PROG\|DONE\|ERR` | bij verandering | voortgang van het traject |
| `EV HOMED <joint>` | bij verandering | |
| `EV STOP <reden>` | bij verandering | eindschakelaar, waakhond, ESTOP |

### Belangrijkste wijziging in de Teensy: een ringbuffer

Nu wordt eerst alles geladen (max. 256 punten) en daarna gestart. In v4 wordt de queue een ringbuffer:

- Het brein stuurt eerst ongeveer 0,5 s aan punten vooruit, en vult bij terwijl de arm beweegt.
- Programma's kunnen daardoor onbeperkt lang zijn.
- Raakt de buffer leeg vóór `TQ END`, dan remt de Teensy gecontroleerd af en meldt hij `EV TQ <id> ERR UNDERRUN`.

### Waakhonden

| Wie | Bewaakt | Grens | Actie |
|---|---|---|---|
| ESP32 | heartbeat van het brein | 300 ms stil | stuurt `STOP` naar de Teensy, meldt het in de log |
| Teensy | elke geldige regel van de ESP32 of USB | 500 ms stil tijdens beweging | gecontroleerde stop, motoren blijven aan |
| Hardware | — | — | bestaande noodstop op 24V blijft |

---

## 6. Teensy-firmware: volledig nieuw

Alles wordt van nul geschreven. We nemen geen code over, alleen **hardwarefeiten** (pinnen, stappen per graad, richtingen, eindschakelaars) en **lessen** uit de oude versie:

| Les uit de oude versie | Wat we ermee doen |
|---|---|
| Tijd in `millis()` gaf schokken | Trajecttijd in microseconden vanaf de start |
| Stapintervallen op basis van resterende afstand gaven ruw geluid bij trage gewrichten | Stapintervallen op basis van de gevraagde snelheid |
| Abrupt stoppen na het laatste punt gaf een schok | Afremfase na het laatste punt |
| Arduino `String` overal | Vaste buffers, geen dynamisch geheugen in de hoofdlus |

| Bestand | Verantwoordelijkheid |
|---|---|
| `hardware.h` | Pinnen, stappen per graad, richtingen, eindschakelaars (alleen feiten) |
| `Stepper.{h,cpp}` | Stappen genereren in een timer-interrupt, 6 assen |
| `Trajectory.{h,cpp}` | Ringbuffer, Hermite-interpolatie, afremmen bij underrun |
| `Homing.{h,cpp}` | Niet-blokkerend homen als toestandsmachine (STOP werkt altijd) |
| `Link.{h,cpp}` | Framing, CRC, volgnummers, USB + Serial1 |
| `Protocol.{h,cpp}` | Commando's uitvoeren, gebeurtenissen versturen |
| `Watchdog.{h,cpp}` | Stilte op de link → gecontroleerde stop |
| `Storage.{h,cpp}` | Kalibratie in EEPROM, met versie en checksum |

---

## 7. ESP32-C6-brug: wat hij doet

1. **Opstarten:** verbinden met het opgeslagen WiFi-netwerk. Lukt dat niet binnen 15 s, dan opent hij een eigen netwerk `Arm-Setup` met een setup-pagina.
2. **Bereikbaar als `robot.local`** via mDNS.
3. **`ws://robot.local/link`:** één brein tegelijk. Elke tekstregel gaat naar de UART en elke UART-regel gaat terug.
4. **Waakhond:** geen `HB` binnen 300 ms terwijl er een brein verbonden is, of de verbinding valt weg, dan stuurt hij `STOP`.
5. **Statuspagina** op `http://robot.local`: WiFi-signaal, verbonden brein, aantal verzonden en ontvangen regels, laatste fouten.
6. **OTA:** nieuwe ESP32-firmware uploaden via de statuspagina, zonder kabel.
7. **Fase 4:** grijperservo via LEDC-PWM, commando `GRIP <0-100>`.

---

## 8. Het brein: wat er per module komt

### `robot/` en `kinematics/`

- **Geometrie als data, niet als code.** De afmetingen en assen van de links worden één keer overgenomen als meetgegevens in `robot/arm.yaml`. Dat zijn fysieke feiten van de arm, geen code.
- **Eén eenvoudige hoekconventie.** Per gewricht: hoek 0 = een duidelijke, fysiek herkenbare stand, positieve richting volgens de rechterhandregel rond de as. Geen gestapelde offsets meer (URDF-offset + home-pose + richtingsvermenigvuldigers zoals nu).
- **Controle op de echte arm (M6):** de tip naar 10 standen sturen en de positie meten met een lat. Afwijkingen worden gecorrigeerd in `arm.yaml`.
- IK: analytische kandidaten voor de pols waar de geometrie het toelaat, verfijnd met damped least squares, met voorkeur voor de tak die het dichtst bij de huidige stand ligt. Limieten komen altijd uit `INFO` van de firmware.

### `planning/`

- `ptp.move_joints(doel, snelheid)`: ruckig met grenzen voor snelheid, versnelling en jerk per gewricht.
- `linear.move_line(doelpose, snelheid)`: rechte lijn met een minimum-jerk-profiel, oriëntatie via SLERP, en IK per sample.
- Elk traject wordt bemonsterd op 50 Hz en wordt zo een reeks `TQ PT`-punten met positie en snelheid.
- `collision.check(traject)`: elke sample wordt getest tegen zelfbotsing, het tafelvlak en obstakels.

### `safety/guard.py`

Een traject wordt geweigerd, met een leesbare reden, als:

- een gewricht buiten de firmwarelimiet komt (met 1° marge);
- een snelheid boven de limiet komt (start: 55°/s per gewricht, zoals nu);
- er een botsing is;
- de arm niet gehomed is of de motoren uit staan;
- de stand van de arm volgens de firmware meer dan 0,5° afwijkt van het startpunt van het traject.

### `hardware/robot.py` (centrale klasse)

```python
class Robot:
    state: RobotState            # live, 50 Hz
    async def connect(link: Link) -> None
    async def home(joints="ALL") -> None
    async def enable(on: bool) -> None
    async def execute(traj: Trajectory) -> ExecutionResult   # streamt met ringbuffer
    async def stop() -> None
    async def estop() -> None
```

Dezelfde klasse werkt met `link_ws` (echte arm via WiFi), `link_serial` (USB-kabel) of `sim_teensy` (simulatie).

### `programs/`

Een programma is een lijst blokken:

| Blok | Voorbeeld |
|---|---|
| `GaNaar` | naar opgeslagen positie "boven de doos", snelheid 50% |
| `LijnNaar` | in een rechte lijn naar positie X |
| `Relatief` | 30 mm omhoog |
| `Wacht` | 2 s |
| `Herhaal` | 5× [blokken] |
| `Roep` | voer programma "opruimen" uit |
| (fase 4) `Grijper` | open / dicht |

Elk programma bewaart een vingerafdruk van de kalibratie en home-pose waarmee het gemaakt is. Als die veranderd zijn, waarschuwt het brein voor het afspelen. Dat lost het probleem op dat oude paden nu stilletjes iets anders gaan betekenen.

### `api/`: berichten met de UI

| Richting | Bericht | Inhoud |
|---|---|---|
| brein → UI | `state` (30 Hz) | standen, TCP-pose, verbinding, homed, bezig, fouten |
| brein → UI | `preview` | gepland traject om in 3D te tonen |
| brein → UI | `event` | meldingen ("botsing voorkomen bij J3 + basis") |
| UI → brein | `jog` | gewricht of richting, ingedrukt of losgelaten |
| UI → brein | `plan` | doel (stand, pose of positienaam), geeft een preview terug |
| UI → brein | `execute` | voer de preview met id X uit |
| UI → brein | `stop`, `estop`, `home`, `enable` | |
| UI → brein | `positions.*`, `programs.*`, `obstacles.*` | opslaan, lijsten, verwijderen |

---

## 9. De UI: schermen

### Live (hoofdscherm)

- Een grote 3D-tweeling: de echte stand in kleur, de geplande stand als doorzichtige "geest", en het trajectspoor als lijn.
- Klik op de tafel of sleep een doelmarker. Je krijgt een preview, en daarna een knop **Uitvoeren**.
- Een jogpaneel per gewricht en in XYZ (wereld of gereedschap). Je houdt een knop ingedrukt om te bewegen.
- Een snelheidsschuif (10–100%).
- Knop **Positie opslaan** met een naam.
- Een vaste balk met de status (verbonden, homed, motoren) en een grote **STOP**.

### Programma's

- Een lijst met programma's en een blokeditor (slepen om te ordenen).
- **Preview** speelt het programma af in 3D zonder dat de arm beweegt.
- Afspelen met pauzeren, hervatten en stoppen, en de voortgang per blok.

### Opstelling (wizard)

1. Verbinden: ESP32 gevonden, simulatie, of USB-kabel.
2. Homen met uitleg per gewricht.
3. Kalibratie (CAL) en home-pose (HP) met live 3D.
4. Werkruimte: tafelhoogte en obstakels tekenen.

### Developer

- IK-instellingen, ruwe protocollog, diagnose (jitter, underruns), en het traject als grafieken per gewricht.

---

## 10. Mijlpalen fase 1

Elke mijlpaal levert iets op dat werkt en getest is.

| # | Wat | Klaar als | Wie test |
|---|---|---|---|
| **M1** | Brein-skelet: `arm.yaml`, FK, simulator, protocol v4 in Python | FK-tests slagen (bekende standen, Jacobiaan tegen numerieke afgeleide); de simulator homet en voert een traject uit | Claude |
| **M2** | IK, ptp, lineair, botsingen, safety guard | Testpakket met 100+ bereikbare doelen slaagt; botsingen worden geweigerd met reden | Claude |
| **M3** | UI: Live en Opstelling, verbonden met het brein in simulatie | Je kunt in je browser homen, joggen en een punt aanklikken; de arm in de simulator beweegt | Jij + Claude |
| **M4** | Programma's: posities, blokken, runner, opslag | Een programma van 10 blokken maken, opslaan, tonen als preview en afspelen in simulatie | Jij + Claude |
| **M5** | Firmware: Teensy v4 + ESP32-brug | Je flasht beide; het brein verbindt via WiFi; de waakhond stopt de arm als je de laptop-WiFi uitzet | **Jij, op de echte arm** |
| **M6** | Integratie op de echte hardware, afstellen, oude code verwijderen | Alles uit M3/M4 werkt op de echte arm, even vloeiend als nu of beter | Jij + Claude |

M1 tot M4 kan ik volledig hier bouwen en testen, zonder je hardware. M5 en M6 vragen dat jij flasht en test.

---

## 11. Fases 2–6: welke modules erbij komen

| Fase | Nieuwe modules | Hardware |
|---|---|---|
| 2 Voelen | Teensy: TMC2209-UART-driver (StallGuard, stroom); brein: `diagnostics/` (stapverlies, belasting per gewricht); sensorloos homen J1/J6 | Bedrading PDN_UART, 2 bussen (max. 4 drivers per bus) |
| 3 Zien | `vision/camera.py`, `vision/calibrate.py` (AprilTag → robotcoördinaten), `vision/detect.py` (lokaal detectiemodel), `world/model.py` (objecten + posities), cameraweergave met labels in de UI | USB-webcam |
| 4 Grijpen | `skills/pick.py`, `skills/place.py`, `skills/sort.py`, controle via camera, `GRIP`-commando op de ESP32 | Servogrijper |
| 5 Taal | `agent/` met Claude: vaardigheden als tools, plan → preview → bevestiging; chatbalk in de UI; optioneel spraak | Claude API-sleutel |
| 6 Leren | `memory/` (plekken, objecten, voorkeuren), leren door voordoen, geplande routines | — |

---

## 12. Wat er met de huidige code gebeurt

- **We beginnen van nul.** Er wordt geen tijd gestoken in het verbeteren van de huidige code.
- `robot-arm-control/` en `firmware/` gaan naar `legacy/`. We lezen er alleen nog hardwarefeiten uit (pinnen, stappen per graad, geometrie). Na M6 wordt `legacy/` verwijderd.
- Oude planningsdocumenten (`PHASE_*`, `IMPLEMENTATION_PLAN.md`, enz.) gaan naar `docs/archive/`.
- `CLAUDE.md` wordt herschreven voor de nieuwe architectuur, met behoud van de bewegingslessen.

---

## 13. Open punten

1. GPIO-pinnen op je ESP32-C6-bordje (zie §4).
2. ~~Besturingssysteem laptop~~ — beslist: **Windows**. Het brein en de tooling (`uv`, Arduino IDE) moeten daar zonder extra stappen werken.
3. Mag `J`/`JR` echt verdwijnen, of wil je nog met een seriële monitor manueel kunnen sturen? Een `DEBUG`-modus die `J` toelaat via USB is mogelijk.
