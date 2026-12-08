# Based on previous academic work initiated by MODJBAFAN Mathieu.
# Servo control adapted from AmazingHand by Pollen Robotics.
# Modified for continuous proportional EMG control.
# See THIRD_PARTY_NOTICES.md for attribution and licensing details.

from time import sleep, monotonic
import numpy as np

from rustypot import Scs0009PyController
import requests


class Prothese:
    def __init__(self):
        # --- Parametres servomoteurs ---
        self.MaxSpeed = 6
        self.MinSpeed = 2

        # Positions centrales specifiques a la prothese
        self.MiddlePos = [-2, 10, -4, 1, -10, 1, -8, 3]

        # Adresse du Raspberry Pi Pico (verifier a chaque conexion)
        self.URL = "http://xxx.xxx.xx.xx"  

        # --- Parametres du controle continu ---
        self.DeadZone = 0.05

        # Variation maximale de hand_position par seconde
        self.MaxPositionRate = 0.8

        # Frequence cible de la boucle de pilotage sur le PC
        self.ControlPeriod = 0.02  # 20 ms -> 50 Hz

        # Position continue de la main:
        # 0.0 = ouverte
        # 1.0 = fermee
        self.hand_position = 0.0

        # Positions utilisees pour le mode normal
        self.OpenAngles = {
            "Index": (-35, 35),
            "Middle": (-35, 35),
            "Ring": (-35, 35),
            "Thumb": (-35, 35),
        }

        self.CloseAngles = {
            "Index": (90, -90),
            "Middle": (90, -90),
            "Ring": (90, -90),
            "Thumb": (90, -90),
        }

        (
            self.max1,
            self.max2,
            self.bruit1,
            self.bruit2,
            self.bruit_high1,
            self.bruit_high2,
            self.contraction1,
            self.contraction2
        ) = self.Calibration()

        print("-> recuperation des parametres de calibration")
        print(
            "FLEX  bruit:", round(self.bruit1, 1),
            "| contraction:", round(self.contraction1, 1),
            "| max: ", round (self.max1,1),
            "| bruit high: ", round(self.bruit_high1,1)
        )
        print(
            "EXT   bruit:", round(self.bruit2, 1),
            "| contraction:", round(self.contraction2, 1),
            "| max: ", round (self.max2,1),
            "| bruit high: ", round(self.bruit_high2,1)
        )

        self.init_servos()
        print("-> initialisation des servomoteurs")

        requests.get(f"{self.URL}/run", timeout=2)
        print("-> demarrage de l'acquisition")

        # La main commence en position ouverte
        self.SetHandPosition(self.hand_position, self.MaxSpeed)
        print("-> main mise en position ouverte")

        self.Listen()


    def Listen(self):
        print("-> la prothese communique avec le microcontroleur")
        print("-> controle continu actif")

        last_update = monotonic()

        try:
            while True:
                loop_start = monotonic()

                try:
                    response = requests.get(
                        f"{self.URL}/poll",
                        timeout=1
                    )
                    data = response.json()

                    signal1 = data["signal1"]  # flexion
                    signal2 = data["signal2"]  # extension

                    # 1) Normalisation des deux EMG
                    activation_flex = self.CalculateActivation(
                        signal1,
                        self.bruit1,
                        self.contraction1
                    )

                    activation_ext = self.CalculateActivation(
                        signal2,
                        self.bruit2,
                        self.contraction2
                    )

                    # 2) Commande antagoniste:
                    #    positive -> fermeture
                    #    negative -> ouverture
                    command = activation_flex - activation_ext

                    # 3) Zone morte
                    command = self.ApplyDeadZone(command)

                    # Temps reel ecoule depuis la derniere mise a jour
                    now = monotonic()
                    dt = now - last_update
                    last_update = now

                    # Evite un grand saut de position apres un retard reseau
                    if dt > 0.20:
                        dt = 0.20

                    old_position = self.hand_position

                    # 4) Integration de la commande
                    self.hand_position += command * self.MaxPositionRate * dt

                    if self.hand_position < 0.0:
                        self.hand_position = 0.0
                    elif self.hand_position > 1.0:
                        self.hand_position = 1.0

                    # 5) On envoie une nouvelle consigne uniquement si la position cible a change
                    if abs(self.hand_position - old_position) > 0.001:
                        speed = self.CalculateServoSpeed(command)
                        self.SetHandPosition(self.hand_position, speed)
                    
                    #print(
                        #"FLEX:", round(signal1, 1),
                        #"A:", round(activation_flex, 2),
                        #"| EXT:", round(signal2, 1),
                        #"A:", round(activation_ext, 2),
                        #"| CMD:", round(command, 2),
                        #"| POS:", round(self.hand_position, 2)
                    #)
                    
                    
                    #print(
                        #"dt:", round(dt * 1000, 1), "ms",
                        #"| Hz:", round(1.0 / dt, 1) if dt > 0 else 0
                    #)

                except (requests.exceptions.RequestException, ValueError):
                    sleep(0.2)
                    continue

                # Maintien approximatif de la boucle de controle a 20 Hz
                elapsed = monotonic() - loop_start
                remaining = self.ControlPeriod - elapsed

                if remaining > 0:
                    sleep(remaining)

        except KeyboardInterrupt:
            print("-> arret demande")

        finally:
            print("-> fin de session")
            self.SendStop()
    
    def Calibration(self):
        print("la calibration va commencer")
        sleep(0.5)

        while True:
            try:
                response = requests.get(
                    f"{self.URL}/calibrate",
                    timeout=60
                )

                data = response.json()

                print("Calibration effectuee avec succes !")

                return (
                    data["max1"],
                    data["max2"],
                    data["bruit1"],
                    data["bruit2"],
                    data["bruit_high1"],
                    data["bruit_high2"],
                    data["contraction1"],
                    data["contraction2"]
                )

            except (requests.exceptions.RequestException, ValueError):
                print(
                    "Impossible de joindre le microcontroleur pour calibrer. "
                    "Nouvelle tentative dans 1 seconde..."
                )
                sleep(1.0)


    def init_servos(self):
        self.c = Scs0009PyController(
            serial_port="COM6",
            baudrate=1000000,
            timeout=0.5,
        )


    def CalculateActivation(self, signal, noise, contraction):
        """
        Convertit le RMS courant en activation musculaire normalisee.
        0.0 -> niveau de repos
        1.0 -> niveau de contraction
        """
        amplitude = contraction - noise

        if amplitude <= 0:
            return 0.0

        activation = (signal - noise) / amplitude

        if activation < 0.0:
            activation = 0.0
        elif activation > 1.0:
            activation = 1.0

        return activation


    def ApplyDeadZone(self, command):
        """
        Annule les petites commandes autour de zero pour eviter que le bruit EMG fasse bouger lentement la main.
        """

        magnitude = abs(command)

        if magnitude <= self.DeadZone:
            return 0.0

        magnitude = (
            (magnitude - self.DeadZone)
            / (1.0 - self.DeadZone)
        )

        if command > 0:
            return magnitude
        else:
            return -magnitude


    def CalculateServoSpeed(self, command):
        """
        Adapte la vitesse maximale autorisee aux servos a l'intensite de la commande musculaire.
        """

        intensity = abs(command)

        if intensity > 1.0:
            intensity = 1.0

        speed = self.MinSpeed + intensity * (self.MaxSpeed - self.MinSpeed)

        return int(round(speed))


    def InterpolateAngles(self, open_angles, close_angles, position):
        """
        Interpolation lineaire entre la position ouverte et fermee.
        """

        angle1 = (open_angles[0] + position * (close_angles[0] - open_angles[0]))

        angle2 = (open_angles[1] + position * (close_angles[1] - open_angles[1]))

        return angle1, angle2


    def SetHandPosition(self, position, Speed):
        """
        Positionne les quatre doigts selon une variable continue:
        position = 0.0 -> main ouverte
        position = 1.0 -> main fermee
        """

        index_1, index_2 = self.InterpolateAngles(
            self.OpenAngles["Index"],
            self.CloseAngles["Index"],
            position
        )

        middle_1, middle_2 = self.InterpolateAngles(
            self.OpenAngles["Middle"],
            self.CloseAngles["Middle"],
            position
        )

        ring_1, ring_2 = self.InterpolateAngles(
            self.OpenAngles["Ring"],
            self.CloseAngles["Ring"],
            position
        )

        thumb_1, thumb_2 = self.InterpolateAngles(
            self.OpenAngles["Thumb"],
            self.CloseAngles["Thumb"],
            position
        )

        self.Move_Index(index_1, index_2, Speed)
        self.Move_Middle(middle_1, middle_2, Speed)
        self.Move_Ring(ring_1, ring_2, Speed)
        self.Move_Thumb(thumb_1, thumb_2, Speed)
        
        sleep(0.002)


    def Move_Ring(self, Angle_1, Angle_2, Speed):
        self.c.write_goal_speed(5, Speed)
        sleep(0.0002)

        self.c.write_goal_speed(6, Speed)
        sleep(0.0002)

        Pos_1 = np.deg2rad(self.MiddlePos[4] + Angle_1)
        Pos_2 = np.deg2rad(self.MiddlePos[5] + Angle_2)

        self.c.write_goal_position(5, Pos_1)
        self.c.write_goal_position(6, Pos_2)


    def Move_Thumb(self, Angle_1, Angle_2, Speed):
        self.c.write_goal_speed(7, Speed)
        sleep(0.0002)

        self.c.write_goal_speed(8, Speed)
        sleep(0.0002)

        Pos_1 = np.deg2rad(self.MiddlePos[6] + Angle_1)
        Pos_2 = np.deg2rad(self.MiddlePos[7] + Angle_2)

        self.c.write_goal_position(7, Pos_1)
        self.c.write_goal_position(8, Pos_2)


    def Move_Index(self, Angle_1, Angle_2, Speed):
        self.c.write_goal_speed(1, Speed)
        sleep(0.0002)

        self.c.write_goal_speed(2, Speed)
        sleep(0.0002)

        Pos_1 = np.deg2rad(self.MiddlePos[0] + Angle_1)
        Pos_2 = np.deg2rad(self.MiddlePos[1] + Angle_2)

        self.c.write_goal_position(1, Pos_1)
        self.c.write_goal_position(2, Pos_2)


    def Move_Middle(self, Angle_1, Angle_2, Speed):
        self.c.write_goal_speed(3, Speed)
        sleep(0.0002)

        self.c.write_goal_speed(4, Speed)
        sleep(0.0002)

        Pos_1 = np.deg2rad(self.MiddlePos[2] + Angle_1)
        Pos_2 = np.deg2rad(self.MiddlePos[3] + Angle_2)

        self.c.write_goal_position(3, Pos_1)
        self.c.write_goal_position(4, Pos_2)
        
    def SendStop(self):
        for attempt in range(5):
            try:
                sleep(0.2)

                requests.get(
                    f"{self.URL}/stop",
                    timeout=2
                )

                print("-> acquisition arretee")
                return

            except requests.exceptions.RequestException:

                print(
                    "-> tentative /stop",
                    attempt + 1,
                    "echouee"
                )

        print("-> impossible d'envoyer /stop au microcontroleur")



if __name__ == "__main__":
    prothese = Prothese()
