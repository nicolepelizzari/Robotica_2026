#!/usr/bin/env pybricks-micropython
from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ForceSensor
from pybricks.parameters import Port, Direction
from pybricks.tools import wait
from pybricks.messaging import BLERadio

# Hub pinza:
# riceve i comandi sul canale 2
# invia le conferme sul canale 3
radio = BLERadio(broadcast_channel=3, observe_channels=[2])


alza_pinza = Motor(Port.F, positive_direction=Direction.CLOCKWISE, reset_angle=True)
gira_revolver = Motor(
    Port.D, positive_direction=Direction.COUNTERCLOCKWISE, reset_angle=True
)
chiudi_pinza = Motor(
    Port.C, positive_direction=Direction.COUNTERCLOCKWISE, reset_angle=True
)
# sensore_forza = ForceSensor(Port.E)

# METODI SENSORE FORZA:
# sensore_forza.is_pressed(): bool
# sensore_forza.get_force_newton(): da 0.0 a circa 10.0 N
# sensore_forza.get_distance(): spostamento fisico da 0.0 a circa 8mm
# sensore_forza.wait_until_pressed/released(): blocca l'esecuzione finchè non viene premuto/rilasicato

velocita = 300
giri_alza_braccio = -250  # prima era 280
giri_alza_braccio_rilascio = -310  # prima era 340
giri_chiudi_pinza = 1700  # chiude con +, apre con -
giri_revolver = 315
# distanza_sensore_forza=7

pos_zero_alza = 0
pos_zero_revolver = 0
pos_zero_chiudi = 0


def chiusura_fino_a_contatto():
    chiudi_pinza.run(velocita)
    wait(200)

    while abs(chiudi_pinza.speed()) > 5:
        wait(10)

    chiudi_pinza.hold()


def presa_chiave():
    chiusura_fino_a_contatto()

    # Solleva e rimane con la pinza chiusa
    alza_pinza.run_angle(velocita, giri_alza_braccio)


def rilascio_chiave():
    # Prima abbassa
    alza_pinza.run_target(velocita, pos_zero_alza)

    # Poi apre
    chiudi_pinza.run_target(velocita, pos_zero_chiudi)


def presa_cilindro_test():
    # Stringe
    chiusura_fino_a_contatto()

    # Alza
    alza_pinza.run_angle(velocita, giri_alza_braccio)

    # Apre
    chiudi_pinza.run_target(velocita, pos_zero_chiudi)

    # Gira revolver
    gira_revolver.run_angle(velocita, giri_revolver)

    # Abbassa
    alza_pinza.run_target(velocita, pos_zero_alza)


def rilascio_cilindro():
    # Alza
    alza_pinza.run_angle(velocita, giri_alza_braccio_rilascio)

    # Stringe
    chiusura_fino_a_contatto()

    # Abbassa
    alza_pinza.run_target(velocita, pos_zero_alza)

    # Apre
    chiudi_pinza.run_target(velocita, pos_zero_chiudi)

    # Gira revolver
    gira_revolver.run_angle(velocita, giri_revolver)


def comunica_con_macchina():

    global pos_zero_alza
    global pos_zero_revolver
    global pos_zero_chiudi

    pos_zero_alza = alza_pinza.angle()
    pos_zero_revolver = gira_revolver.angle()
    pos_zero_chiudi = chiudi_pinza.angle()

    ultima_presa_cilindro = 0
    ultima_presa_chiave = 0
    ultimo_rilascio_chiave = 0
    ultimo_rilascio_cilindro = 0
    ultimo_giro_revolver = 0

    print("Hub pinza in ascolto...")

    while True:

        messaggio = radio.observe(2)

        if messaggio is not None:

            comando, identificativo = messaggio

            if comando == "prendi_cilindro":

                if identificativo > ultima_presa_cilindro:

                    print("Nuova presa cilindro:", identificativo)

                    presa_cilindro_test()

                    ultima_presa_cilindro = identificativo

                # Conferma anche i messaggi ripetuti senza ripetere il movimento.
                radio.broadcast(("preso_cilindro", identificativo))

            elif comando == "prendi_chiave":

                if identificativo > ultima_presa_chiave:

                    print("Nuova presa chiave:", identificativo)

                    presa_chiave()

                    ultima_presa_chiave = identificativo

                radio.broadcast(("preso_chiave", identificativo))

            elif comando == "rilascio_chiave":

                if identificativo > ultimo_rilascio_chiave:

                    print("Rilascio chiave:", identificativo)

                    rilascio_chiave()

                    ultimo_rilascio_chiave = identificativo

                radio.broadcast(("rilascio_chiave", identificativo))

            elif comando == "rilascio_cilindro":

                if identificativo > ultimo_rilascio_cilindro:

                    print("Rilascio cilindro:", identificativo)

                    rilascio_cilindro()

                    ultimo_rilascio_cilindro = identificativo

                radio.broadcast(("rilascio_cilindro", identificativo))

            elif comando == "giro_revolver":
                if identificativo > ultimo_giro_revolver:
                    # Gira una sola volta per ogni identificativo nuovo.
                    gira_revolver.run_angle(velocita, giri_revolver)
                    ultimo_giro_revolver = identificativo
                    print("Giro revolver:", identificativo)

                # Risponde anche ai messaggi ripetuti: il trasmettitore
                # può averli reinviati perché non aveva ancora ricevuto
                # la prima conferma.
                radio.broadcast(("giro_revolver", identificativo))

        wait(50)


comunica_con_macchina()
