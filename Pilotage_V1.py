# Based on previous academic work initiated by MODJBAFAN Mathieu.
# Servo control adapted from AmazingHand by Pollen Robotics.
# Modified for threshold-based EMG control.
# See THIRD_PARTY_NOTICES.md for attribution and licensing details.

from time import sleep
import numpy as np

from rustypot import Scs0009PyController #donné par le fabricant pour le pilotage des doigts
import requests #commande HTML au microcontrolleur, request, json, etc

class Prothese:
    def __init__(self):
        self.MaxSpeed = 7
        self.MinSpeed = 2
        self.MiddlePos = [-2, 10, -4, 1, -10, 1, -8, 3] #valeur spécifiques à la prothese
        self.URL = "http://xxx.xxx.xx.xx" #il faut verifier l'adresse a haque fois qu'on se connecte au reseau
        (
            self.max1,
            self.max2,
            self.bruit1,
            self.bruit2,
            self.contraction1,
            self.contraction2
        ) = self.Calibration()
        print("-> récupération des seuils d'activation")
        self.init_servos()
        print("-> initialisation des servomoteurs")
        requests.get(f"{self.URL}/run") #démarre l'acquisition
        print("-> démarrage de l'acquisition")
        self.state = 0 # 0 correspond à position neutre, 1 correspond à fermé et 2 à très ouvert, ici on commence en position neutre
        self.OpenHand(6)  #position d'origine neutre
        print("-> main mise en position neutre")
        self.Listen()
    

    def Listen(self):
        print("-> la prothèse communique avec le microcontroleur")
        print("-> controle par detection de gestes actif")

        try:
            while True:
                try: 
                    response=requests.get(f"{self.URL}/poll") #signal 1 flexion et signal 2 pour extension
                    data = response.json() #le programme d'acquisition doit formater ses réponse http en json avec les memes clefs signal1 et signal2
                    signal1 = data["signal1"]
                    signal2 = data["signal2"]
                    
                    print(
                        "FLEX:", round(signal1, 1),
                        "/", round(self.max1, 1),
                        "| EXT:", round(signal2, 1),
                        "/", round(self.max2, 1),
                        "| STATE:", self.state
                    )
                    
                    if self.state==0: #si main est en position neutre
                        if signal1 > self.max1 and signal2 < self.max2: #si le signal 1 dépasse son seuil et le 2 ne dépasse pas son seuil
                            self.state = 1
                            speed = self.CalculateSpeed(signal1, self.max1, self.contraction1)
                            self.CloseHand(speed) #ferme main
                            sleep(1.0)
                            print("fermé")
                        elif signal1 < self.max1 and signal2 > self.max2: #si le signal 2 dépasse son seuil et le 1 ne dépasse pas son seuil
                            self.state = 2
                            speed = self.CalculateSpeed(signal2, self.max2, self.contraction2)
                            self.SpreadHand(speed) #ouvre main
                            sleep(1.0)
                            print("ouvert")
                    elif self.state == 1: #si main en position fermée
                        if signal1 < self.max1 and signal2 < self.max2: #si le signal 2 dépasse son seuil et le 1 ne dépasse pas son seuil
                            self.state = 0
                            speed = 6
                            self.OpenHand(speed) #main retourne en position neutre
                            sleep(1.0)
                            print("neutre")
                    elif self.state == 2: #si main en position ouverte
                        if signal1 < self.max1 and signal2 < self.max2: #si le signal 1 dépasse son seuil et le 2 ne dépasse pas son seuil
                            self.state = 0
                            speed = 6
                            self.OpenHand(speed) #main retourne en position neutre
                            sleep(1.0)
                            print("neutre")
                except (requests.exceptions.RequestException, ValueError):
                    sleep(0.2) 
                    continue
        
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
                response = requests.get(f"{self.URL}/calibrate")  #envoie la commande de calibration au programme d'acquisition
                data = response.json() #utilise json 
                print("Calibration effectuée avec succès !")
                return (
                    data["max1"],
                    data["max2"],
                    data["bruit1"],
                    data["bruit2"],
                    data["contraction1"],
                    data["contraction2"]
                )
            
            except (requests.exceptions.RequestException, ValueError):
                print("Impossible de joindre le microcontrôleur pour calibrer. Nouvelle tentative dans 1 seconde...")
                sleep(1.0)


    def init_servos(self):    
        self.c = Scs0009PyController(
        serial_port="COM6",
        baudrate=1000000,
        timeout=0.5,
    )
        
    def CalculateSpeed(self, signal, threshold, contraction):
        if contraction <= threshold:
            return self.MinSpeed
        intensity = (signal - threshold) / (contraction - threshold)
        if intensity < 0:
            intensity = 0
        elif intensity > 1:
            intensity = 1
        speed = self.MinSpeed + intensity * (self.MaxSpeed - self.MinSpeed)
        return int(round(speed))

    def OpenHand(self,Speed):
        self.Move_Index (-35,35, Speed)
        self.Move_Middle (-35,35, Speed)
        self.Move_Ring (-35,35, Speed)
        self.Move_Thumb (-35,35, Speed)
        sleep(0.5)

    def CloseHand(self,Speed):
        self.Move_Index (90,-90, Speed)
        self.Move_Middle (90,-90, Speed)
        self.Move_Ring (90,-90, Speed)
        self.Move_Thumb (90,-90, Speed)
        sleep(0.5)

    def SpreadHand(self,Speed): 
        self.Move_Index (4, 90, Speed)
        self.Move_Middle (-32, 32, Speed)
        self.Move_Ring (-90, -4, Speed)
        self.Move_Thumb (-90, -4, Speed)
        sleep(0.5)
    
    def Move_Ring(self,Angle_1,Angle_2,Speed):    
        self.c.write_goal_speed(5, Speed)
        sleep(0.0002)
        self.c.write_goal_speed(6, Speed)
        sleep(0.0002)
        Pos_1 = np.deg2rad(self.MiddlePos[4]+Angle_1)
        Pos_2 = np.deg2rad(self.MiddlePos[5]+Angle_2)
        self.c.write_goal_position(5, Pos_1)
        self.c.write_goal_position(6, Pos_2)
        sleep(0.005)

    def Move_Thumb(self,Angle_1,Angle_2,Speed):    
        self.c.write_goal_speed(7, Speed)
        sleep(0.0002)
        self.c.write_goal_speed(8, Speed)
        sleep(0.0002)
        Pos_1 = np.deg2rad(self.MiddlePos[6]+Angle_1)
        Pos_2 = np.deg2rad(self.MiddlePos[7]+Angle_2)
        self.c.write_goal_position(7, Pos_1)
        self.c.write_goal_position(8, Pos_2)
        sleep(0.005)

    def Move_Index (self,Angle_1,Angle_2,Speed):
        
        self.c.write_goal_speed(1, Speed)
        sleep(0.0002)
        self.c.write_goal_speed(2, Speed)
        sleep(0.0002)
        Pos_1 = np.deg2rad(self.MiddlePos[0]+Angle_1)
        Pos_2 = np.deg2rad(self.MiddlePos[1]+Angle_2)
        self.c.write_goal_position(1, Pos_1)
        self.c.write_goal_position(2, Pos_2)
        sleep(0.005)

    def Move_Middle(self,Angle_1,Angle_2,Speed):    
        self.c.write_goal_speed(3, Speed)
        sleep(0.0002)
        self.c.write_goal_speed(4, Speed)
        sleep(0.0002)
        Pos_1 = np.deg2rad(self.MiddlePos[2]+Angle_1)
        Pos_2 = np.deg2rad(self.MiddlePos[3]+Angle_2)
        self.c.write_goal_position(3, Pos_1)
        self.c.write_goal_position(4, Pos_2)
        sleep(0.005)
        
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

