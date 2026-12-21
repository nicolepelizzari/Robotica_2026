#!/usr/bin/env pybricks-micropython
from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Direction
from pybricks.tools import wait
from pybricks.robotics import DriveBase
from pybricks.tools import StopWatch
from pybricks.parameters import Axis, Color
from pybricks.tools import wait
from pybricks.messaging import BLERadio

radio = BLERadio(broadcast_channel=2, observe_channels=[3])
hub = PrimeHub(
    top_side=Axis.Z,
    front_side=-Axis.Y,
)
hub.imu.reset_heading(0)

# --- COSTANTI ---
VEL_AVANTI_VELOCE = 200
VEL_CURVA = 80
VEL_COLORE = 50
VEL_CILINDRO = 20
VEL_AVANTI_distanza = 100
MAX_TIMER = 100000

numero_cilindri = 0
MAX_CILINDRI = 4
ricerca_cilindri = True
# Una cella per ciascuna delle 4 posizioni fisiche del revolver.
# None indica una posizione vuota.
cilindri = [None] * MAX_CILINDRI
colori_mancanti = []

posizione_revolver = 0

# ----------------- HARDWARE -----------------
hub = PrimeHub(top_side=Axis.Z, front_side=-Axis.Y)
hub.imu.reset_heading(0)

left_motor = Motor(
    Port.B, positive_direction=Direction.COUNTERCLOCKWISE, reset_angle=True
)
right_motor = Motor(Port.A, positive_direction=Direction.CLOCKWISE, reset_angle=True)

sensore_colore_dx = ColorSensor(Port.E)
sensore_colore_sx = ColorSensor(Port.C)
sensore_distanza_avanti = UltrasonicSensor(Port.D)
sensore_colore_cilindri = ColorSensor(Port.F)

robot = DriveBase(left_motor, right_motor, wheel_diameter=53, axle_track=175)
robot.settings(straight_speed=VEL_AVANTI_VELOCE, turn_rate=VEL_CURVA)
robot.use_gyro(True)

timer = StopWatch()


numero_presa = 0
chiave_presa = False
passi_percorsi = 0


def attendi_conferma(comando, conferma):
    global numero_presa
    numero_presa += 1
    identificativo = numero_presa
    messaggio = (comando, identificativo)
    conferma_attesa = (conferma, identificativo)
    print("Invio:", messaggio)

    robot.stop()

    while True:
        radio.broadcast(messaggio)
        risposta = radio.observe(3)
        if risposta == conferma_attesa:
            print("Conferma corretta:", risposta)
            return True

        wait(100)


def manda_messaggio_presa_chiave():
    return attendi_conferma("prendi_chiave", "preso_chiave")


def manda_messaggio_presa_cilindro():
    return attendi_conferma("prendi_cilindro", "preso_cilindro")


def manda_messaggio_rilascio_chiave():
    return attendi_conferma("rilascio_chiave", "rilascio_chiave")


def manda_messaggio_ruota_revolver():
    # Il ricevitore ruota fisicamente il revolver e poi conferma.
    risultato = attendi_conferma("giro_revolver", "giro_revolver")
    if risultato:
        ruota_revolver()
    return risultato


def manda_messaggio_rilascio_cilindro():
    # Il ricevitore ruota fisicamente il revolver al termine del rilascio.
    return attendi_conferma("rilascio_cilindro", "rilascio_cilindro")


def deposita_cilindri(sequenza_colori):
    global numero_cilindri
    global passi_deposito
    reset_motori()

    cilindri_da_depositare = numero_cilindri
    cilindri_depositati = 0

    print("Deposito colore:", sequenza_colori)
    print("Cilindri da depositare:", cilindri_da_depositare)

    # Esamina ogni posizione fisica, comprese quelle vuote.
    for _ in range(MAX_CILINDRI):
        colore_corrente = str(cilindri[posizione_revolver])
        if colore_corrente in sequenza_colori:
            print(colore_corrente)
            if manda_messaggio_rilascio_cilindro():
                cilindri[posizione_revolver] = None
                numero_cilindri -= 1
                cilindri_depositati += 1
                ruota_revolver()

                print("Cilindro depositato:", cilindri_depositati)

                # Mantiene lo spostamento tra una posizione di deposito
                # e la successiva, come previsto dal programma originale.
                if cilindri_depositati < cilindri_da_depositare:
                    muoviti(100)
        else:
            # Posizione vuota o con un colore diverso: passa oltre.
            print("non mi piace questo colore")
            manda_messaggio_ruota_revolver()
    passi_deposito = distanza_percorsa_mm()
    print("Deposito completato. Rimasti:", numero_cilindri)


def ruota_revolver():
    global posizione_revolver

    posizione_revolver = (posizione_revolver + 1) % MAX_CILINDRI


def stop_robot():
    robot.stop()
    left_motor.stop()
    right_motor.stop()
    print("TEMPO SCADUTO - ROBOT BLOCCATO")
    raise SystemExit


def check_time():
    tempo = timer.time() / 1000
    if tempo >= MAX_TIMER:
        stop_robot()


def lettura_distanza_avanti():
    distanza_avanti = sensore_distanza_avanti.distance()
    if distanza_avanti is None:
        return 9999  # valore molto grande per sicurezza
    return distanza_avanti


def lettura_colore(sensore, n=10):
    contatori = {
        "nero": 0,
        "bianco": 0,
        "verde": 0,
        "giallo": 0,
        "rosso": 0,
        "blu": 0,
        "altro": 0,
    }

    for _ in range(n):
        h, s, v = sensore.hsv()

        if v < 8:
            contatori["nero"] += 1
        elif s < 25 and v > 50:
            contatori["bianco"] += 1
        elif 0 <= h < 20 or 340 <= h <= 360:
            contatori["rosso"] += 1
        elif 40 <= h < 80:
            contatori["giallo"] += 1
        elif 129 <= h < 200:
            contatori["verde"] += 1
        elif 210 <= h <= 275:
            contatori["blu"] += 1
        else:
            contatori["altro"] += 1

        wait(8)

    return max(contatori, key=contatori.get)

    robot.brake()


def lettura_colore_pavimento(target_mm, turn_angle, colore_soglia, velocita):
    SOGLIA_BIANCO = 50
    SOGLIA_ROSSO = colore_soglia  # Ad esempio 50
    SOGLIA_MEDIA = (SOGLIA_BIANCO + SOGLIA_ROSSO) / 2  # Circa 74

    check_time()
    reset_motori()

    mm = distanza_percorsa_mm()

    while mm < target_mm:
        check_time()

        rif_sx = sensore_colore_sx.reflection()
        rif_dx = sensore_colore_dx.reflection()
        # print(rif_sx)
        # print(rif_dx)
        while rif_sx < SOGLIA_MEDIA and rif_dx < SOGLIA_MEDIA:
            robot.drive(velocita, 90)

            rif_sx = sensore_colore_sx.reflection()
            rif_dx = sensore_colore_dx.reflection()

        # Se il sensore sinistro vede troppo chiaro (verso il bianco)
        if rif_sx > SOGLIA_MEDIA:
            # right_motor.run_angle(VEL_COLORE, turn_angle, wait=True)
            robot.drive(velocita, -turn_angle)

        # Se il sensore destro vede troppo scuro (verso il rosso/colore)
        elif rif_dx < SOGLIA_MEDIA:
            # left_motor.run_angle(VEL_COLORE, turn_angle, wait=True)
            robot.drive(velocita, turn_angle)

        # Se entrambi sono bilanciati sulla linea
        else:
            robot.drive(velocita, 0)

        mm = distanza_percorsa_mm()

    robot.brake()


def lettura_pavimento_distanza(distanza_minima, turn_angle, colore_soglia, velocita):

    SOGLIA_BIANCO = 50
    SOGLIA_ROSSO = colore_soglia
    SOGLIA_MEDIA = (SOGLIA_BIANCO + SOGLIA_ROSSO) / 2

    check_time()

    distanza = lettura_distanza_avanti()

    while distanza > distanza_minima:

        check_time()

        rif_sx = sensore_colore_sx.reflection()
        rif_dx = sensore_colore_dx.reflection()

        # Se entrambi i sensori vedono bianco, cerca il colore
        if rif_sx < SOGLIA_BIANCO and rif_dx < SOGLIA_BIANCO:
            robot.drive(velocita, 45)
            continue

        if rif_sx > SOGLIA_MEDIA:
            robot.drive(velocita, -turn_angle)

        elif rif_dx < SOGLIA_MEDIA:
            robot.drive(velocita, turn_angle)

        else:
            robot.drive(velocita, 0)

        distanza = lettura_distanza_avanti()

    robot.brake()


def lettura_colore_pavimento_cilindro(
    tipo_oggetto, target_mm, turn_angle, colore_soglia, velocita, colori_mancanti
):

    reset_motori()
    global passi_percorsi
    global numero_cilindri
    global chiave_presa
    global ricerca_cilindri

    SOGLIA_BIANCO = 50
    SOGLIA_COLORE = colore_soglia
    SOGLIA_MEDIA = (SOGLIA_BIANCO + SOGLIA_COLORE) / 2

    oggetto_gia_rilevato = False

    check_time()
    reset_motori()

    mm = distanza_percorsa_mm()

    while mm < target_mm:

        check_time()

        colore_rilevato = None

        # Cerca cilindri solo se ci sono ancora spazi
        if tipo_oggetto == "chiave" or numero_cilindri < MAX_CILINDRI:
            colore_rilevato = str(lettura_colore(sensore_colore_cilindri))

        if colore_rilevato in colori_mancanti and not oggetto_gia_rilevato:
            colori_mancanti.remove(colore_rilevato)

            print(colore_rilevato)
            robot.stop()
            robot.brake()

            if tipo_oggetto == "chiave":
                manda_messaggio_presa_chiave()
                passi_percorsi = distanza_percorsa_mm()
                chiave_presa = True
                return None

            elif tipo_oggetto == "cilindro":

                if numero_cilindri < MAX_CILINDRI:

                    if manda_messaggio_presa_cilindro():

                        cilindri[posizione_revolver] = colore_rilevato
                        numero_cilindri += 1

                        ruota_revolver()

                        print("Cilindro numero:", numero_cilindri)

                        if numero_cilindri >= MAX_CILINDRI:

                            ricerca_cilindri = False

                            print("4 CILINDRI PRESI - STOP RICERCA COLORE")

                            passi_percorsi = distanza_percorsa_mm()
                            print("percorso distanza ", mm, "mm")

                            return None

            else:
                raise ValueError("Tipo oggetto non valido")

            oggetto_gia_rilevato = True

        elif colore_rilevato not in colori_mancanti:
            oggetto_gia_rilevato = False

        # Continua sempre a seguire la linea
        rif_sx = sensore_colore_sx.reflection()
        rif_dx = sensore_colore_dx.reflection()

        # Se entrambi i sensori vedono bianco, cerca il colore
        if rif_sx < SOGLIA_BIANCO and rif_dx < SOGLIA_BIANCO:
            robot.drive(velocita, 45)
            continue

        if rif_sx > SOGLIA_MEDIA:
            robot.drive(velocita, -turn_angle)

        elif rif_dx < SOGLIA_MEDIA:
            robot.drive(velocita, turn_angle)

        else:
            robot.drive(velocita, 0)

        mm = distanza_percorsa_mm()

    if tipo_oggetto == "chiave":
        passi_percorsi = distanza_percorsa_mm()

    robot.brake()
    print("percorso distanza ", mm, "mm")


def girati_a(desired_angle, current_angle):
    check_time()

    angolo = desired_angle - current_angle
    angolo = (angolo + 180) % 360 - 180

    robot.turn(angolo)
    check_time()
    robot.brake()


def muoviti(mm):
    check_time()
    robot.straight(mm)
    robot.brake()


def avanti_distanza(target_mm):
    check_time()
    robot.drive(VEL_AVANTI_distanza, 0)
    distanza = lettura_distanza_avanti()
    while distanza > target_mm:
        check_time()
        distanza = lettura_distanza_avanti()
    robot.brake()


def reset_motori():
    left_motor.reset_angle(0)
    right_motor.reset_angle(0)


def distanza_percorsa_mm():
    left = left_motor.angle()
    right = right_motor.angle()
    media = (left + right) / 2
    mm = media / 360 * (3.1416 * 53)
    return mm


def chiave():
    global passi_percorsi
    hub.imu.reset_heading(0)
    muoviti(280)

    colore_chiave = lettura_colore(sensore_colore_cilindri)
    while colore_chiave == "nessuno":
        check_time()
        colore_chiave = lettura_colore(sensore_colore_cilindri)
    print("colore chiave:")
    print(colore_chiave)
    print("           ")
    print("chiavi:")

    # girati_a(90,0)
    # muoviti(50)
    # girati_a(0,90)
    girati_a(0, -45)
    muoviti(150)
    girati_a(-45, 0)
    muoviti(80)

    while not chiave_presa:
        lettura_colore_pavimento_cilindro(
            "chiave", 280, 20, 8, VEL_CILINDRO, colore_chiave
        )
        lettura_colore_pavimento(280 - passi_percorsi, 20, 8, VEL_COLORE)
        if not chiave_presa:
            muoviti(-250)
            print("fischia non l'ho trovata")

    muoviti(150)
    lettura_colore_pavimento(470, 20, 8, VEL_COLORE)
    # curva per staccarsi dal giallo
    girati_a(45, 0)
    muoviti(80)
    girati_a(0, 45)
    # distanza dal muro di fondo
    avanti_distanza(50)
    girati_a(90, 0)
    # avanti fino a distanza di circa 30
    muoviti(550)
    # si gira e sbatte contro il muro
    girati_a(45, 90)
    muoviti(250)
    girati_a(180, 45)
    robot.settings(straight_speed=200, turn_rate=VEL_CURVA)
    muoviti(-550)
    robot.settings(straight_speed=VEL_AVANTI_VELOCE, turn_rate=VEL_CURVA)
    manda_messaggio_rilascio_chiave()


def molecola_rossa():
    global ricerca_cilindri
    global passi_percorsi
    global passi_deposito

    sequenza_colori = ["verde", "giallo", "giallo", "giallo"]
    colori_mancanti = sequenza_colori.copy()
    print(sequenza_colori)

    print("colore cilindri:")
    lettura_colore_pavimento(180, 20, 9, VEL_COLORE)

    muoviti(150)

    print("fila A:")

    while ricerca_cilindri:
        lettura_colore_pavimento_cilindro(
            "cilindro", 950, 10, 9, VEL_CILINDRO, colori_mancanti
        )
        if not ricerca_cilindri:
            lettura_colore_pavimento(900 - passi_percorsi, 20, 8, VEL_COLORE)
    muoviti(200)

    print("fila B:")

    if numero_cilindri < MAX_CILINDRI:

        lettura_colore_pavimento_cilindro(
            "cilindro", 900, 20, 10, VEL_CILINDRO, colori_mancanti
        )

    else:
        print("4 CILINDRI PRESI - NON CERCO ALTRI")

    lettura_pavimento_distanza(200, 20, 8, VEL_COLORE)
    girati_a(270, 180)
    avanti_distanza(50)
    girati_a(0, 270)
    muoviti(100)
    lettura_colore_pavimento(250, 20, 8, VEL_CILINDRO)
    muoviti(150)
    lettura_colore_pavimento(100, 20, 8, VEL_COLORE)
    deposita_cilindri(sequenza_colori)
    lettura_colore_pavimento(300 - passi_deposito, 20, 8, VEL_COLORE)
    girati_a(45, 0)
    muoviti(120)
    girati_a(0, 45)
    # distanza dal muro di fondo
    avanti_distanza(50)
    girati_a(90, 0)
    # avanti fino a distanza di circa 30
    muoviti(550)
    # si gira e sbatte contro il muro
    girati_a(45, 90)
    muoviti(250)
    girati_a(180, 45)
    robot.settings(straight_speed=200, turn_rate=VEL_CURVA)
    muoviti(-550)
    robot.settings(straight_speed=VEL_AVANTI_VELOCE, turn_rate=VEL_CURVA)


def molecola_gialla():
    global ricerca_cilindri
    global passi_percorsi
    global passi_deposito

    sequenza_colori = ["rosso", "rosso", "rosso", "blu"]
    colori_mancanti = sequenza_colori.copy()
    print(sequenza_colori)

    print("colore cilindri:")
    lettura_colore_pavimento(180, 20, 9, VEL_COLORE)

    muoviti(150)

    print("fila A:")

    while ricerca_cilindri:
        lettura_colore_pavimento_cilindro(
            "cilindro", 950, 10, 9, VEL_CILINDRO, colori_mancanti
        )
        if not ricerca_cilindri:
            lettura_colore_pavimento(900 - passi_percorsi, 20, 8, VEL_COLORE)
    muoviti(200)

    print("fila B:")

    if numero_cilindri < MAX_CILINDRI:

        lettura_colore_pavimento_cilindro(
            "cilindro", 900, 20, 10, VEL_CILINDRO, colori_mancanti
        )

    else:
        print("4 CILINDRI PRESI - NON CERCO ALTRI")

    lettura_pavimento_distanza(200, 20, 8, VEL_COLORE)
    girati_a(270, 180)
    avanti_distanza(50)
    girati_a(0, 270)
    muoviti(200)
    lettura_colore_pavimento(250, 20, 8, VEL_CILINDRO)
    muoviti(150)
    lettura_colore_pavimento(100, 20, 8, VEL_COLORE)
    lettura_colore_pavimento(300, 20, 8, VEL_COLORE)
    girati_a(45, 0)
    muoviti(120)
    girati_a(0, 45)
    deposita_cilindri(sequenza_colori)
    # distanza dal muro di fondo
    avanti_distanza(50)
    girati_a(90, 0)
    # avanti fino a distanza di circa 30
    muoviti(550)
    # si gira e sbatte contro il muro
    girati_a(45, 90)
    muoviti(250)
    girati_a(180, 45)
    robot.settings(straight_speed=200, turn_rate=VEL_CURVA)
    muoviti(-550)
    robot.settings(straight_speed=VEL_AVANTI_VELOCE, turn_rate=VEL_CURVA)


def prova_deposito():
    sequenza_colori = ["verde", "giallo", "giallo", "giallo"]
    colori_mancanti = sequenza_colori.copy()
    print(sequenza_colori)
    lettura_colore_pavimento_cilindro(
        "cilindro", 950, 10, 9, VEL_CILINDRO, colori_mancanti
    )
    print(cilindri)
    wait(1000)
    deposita_cilindri(sequenza_colori)


def start():
    # chiave()
    # molecola_rossa()
    molecola_gialla()


start()
