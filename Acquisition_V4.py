# Based on previous academic work initiated by MODJBAFAN Mathieu.
# Modified for EMG signal acquisition, filtering and calibration.
# See THIRD_PARTY_NOTICES.md for attribution and licensing details.

from machine import ADC, Pin, PWM, Timer, I2C
from time import sleep_ms
import utime
import network #pour connecter microcontrolleur à internet, pc peut le faire tout seul
import usocket as socket #communication réseau bas niveau
from math import sqrt
import ujson #format de texte qui sert de langage commun entre programme du microcontrolleur et du pc, lors de la communciation http
import gc #vider ram
from ssd1306 import SSD1306_I2C #affichage ecran

class remote_measure:
    def __init__(self, emg1=26, emg2=27): #mettre valeur pin
        self.i2c = I2C(0, sda=Pin(4), scl=Pin(5), freq=400000) #initialisation ecran
        self.oled = SSD1306_I2C(128, 64, self.i2c) #on initialise l'écran oled
        self.oled.fill(0)
        self.oled.text("mise en route...", 0, 20)
        self.oled.show()
        self.oled.fill(0)
        self.emg_pin1 = emg1
        self.emg_pin2 = emg2
        self.adc1 = ADC(Pin(self.emg_pin1))
        self.adc2 = ADC(Pin(self.emg_pin2))
        self.baseline1 = 2**16/2.
        self.baseline2 = 2**16/2.
        self.led = Pin("LED", Pin.OUT)
        
        # Fenetre RMS
        self.rms_window = 50
        self.data1 = [0.0] * self.rms_window
        self.data2 = [0.0] * self.rms_window

        # Sommes des carres pour le calcul RMS optimise
        self.sum_sq1 = 0.0
        self.sum_sq2 = 0.0

        # Position de la prochaine valeur a remplacer
        self.rms_index = 0
        
        self.max1 = 0.0
        self.max2 = 0.0
        self.bruit1 = 0.0          # niveau moyen de repos
        self.bruit2 = 0.0          # niveau moyen de repos
        self.bruit_high1 = 0.0     # niveau haut du bruit (top 10 %)
        self.bruit_high2 = 0.0     # niveau haut du bruit (top 10 %)
        self.contraction1 = 0.0
        self.contraction2 = 0.0
        self.rms1 = 0.0
        self.rms2 = 0.0
        self.runner = None

        # Frequence unique utilisee pendant la calibration et pendant le pilotage
        self.sample_frequency = 1000 # Hz
        self.sample_period_us = 1000000 // self.sample_frequency

        # -------------------------------------------------
        # Filtre EMG passe-bande Butterworth ordre 4
        # Fs = 1000 Hz
        # Bande passante = 20 Hz - 150 Hz
        #
        # Le filtre est implemente avec 2 biquads en cascade
        # -------------------------------------------------

        # Section 1
        self.bp_coeff1 = (
            0.10407836,
            0.20815671,
            0.10407836,
            -0.89244687,
            0.37690262
        )

        # Section 2
        self.bp_coeff2 = (
            1.0,
            -2.0,
            1.0,
            -1.83060647,
            0.84831585
        )

        # Etats internes du filtre - canal flexion
        self.bp_state1_1 = [0.0, 0.0, 0.0, 0.0]
        self.bp_state1_2 = [0.0, 0.0, 0.0, 0.0]

        # Etats internes du filtre - canal extension
        self.bp_state2_1 = [0.0, 0.0, 0.0, 0.0]
        self.bp_state2_2 = [0.0, 0.0, 0.0, 0.0]

        #Conection au wifi
        self.do_connect()
        self.serv = socket.socket()
        addr = (self.myip,80)
        self.serv.bind(addr)
        self.serv.listen(5)
        print("Listening on", addr)
        self.oled.fill(0)
        self.oled.text("connexion", 0, 20)
        self.oled.text("au wifi !", 0, 40)
        self.oled.show()
        self.oled.fill(0)


    def wait_next_sample(self, next_sample):
        # Attend jusqu'au prochain instant d'echantillonnage
        next_sample = utime.ticks_add(next_sample, self.sample_period_us)

        while utime.ticks_diff(next_sample, utime.ticks_us()) > 0:
            pass

        return next_sample


    def transition_pause(self):
        # Pause de 1 seconde entre deux etapes de calibration: on continue a mesurer mais les valeurs ne sont pas utilisees.
        self.oled.fill(0)
        self.oled.show()

        next_sample = utime.ticks_us()

        for i in range(self.sample_frequency): # 1 seconde a 1 kHz
            self.measure()
            next_sample = self.wait_next_sample(next_sample)


    def calibrate(self):
        #Fonction principal du acquisition
    
        self.oled.fill(0)
        self.oled.text("demarrage", 0, 20)
        self.oled.text("calibration...", 0, 40) #affiche consigne sur ecran
        self.oled.show()
        self.oled.fill(0)
        sleep_ms(2000)

        gc.collect() # Libère la RAM disponible au début
        value_base1 = 0 #pour calcul de baseline
        value_base2 = 0

        value_max1 = [] #pour calcul des seuils
        value_max2 = []
        value_bruit1 = [] #pour calcul des bruits de signaux
        value_bruit2 = []

        # Sommes de toutes les valeurs RMS mesurees au repos --> utilisees pour calculer le niveau moyen reel de bruit
        sum_bruit1 = 0.0
        sum_bruit2 = 0.0

        sleep_ms(5000) 

        # --- BASELINE ---

        self.oled.text("rester au", 0, 20)
        self.oled.text("repos", 0, 40) #affiche consigne sur ecran
        self.oled.show()
        self.oled.fill(0)
        sleep_ms(2000)

        # 500 mesures a 1 kHz
        next_sample = utime.ticks_us()

        for i in range(500): #somme 500 mesures au repos pour les 2 signaux
            value_base1 += self.adc1.read_u16()
            value_base2 += self.adc2.read_u16()
            next_sample = self.wait_next_sample(next_sample)

        self.baseline1 = value_base1 / 500. #calcul de la moyenne de tension sur 500 mesures au repos
        self.baseline2 = value_base2 / 500.
        
        self.reset_filters()
        self.reset_rms()

        # --- pause entre repos et flexion ---
        self.transition_pause()
        

        # --- FLEXION ---

        sleep_ms(2000)
        self.oled.text("contracter en", 0, 20)
        self.oled.text("flexion", 0, 40) #affiche consigne sur ecran
        self.oled.show()
        self.oled.fill(0)
        sleep_ms(2000)

        # 500 mesures RMS a 1 kHz
        next_sample = utime.ticks_us()

        for i in range(500): #récupère en temps réel les 50 plus grandes valeurs RMS du signal de flexion en contraction sur 500 valeurs
            self.measure()
            val = self.rms1

            if len(value_max1) < 50:
                value_max1.append(val)
            else:
                min_actuel = min(value_max1)
                if val > min_actuel:
                    value_max1.remove(min_actuel)
                    value_max1.append(val)

            next_sample = self.wait_next_sample(next_sample)

        # --- pause entre flexion et extension ---
        self.transition_pause()

        # --- EXTENSION ---

        self.oled.text("contracter en", 0, 20)
        self.oled.text("extension", 0, 40) #affiche consigne sur ecran
        self.oled.show()
        self.oled.fill(0)
        sleep_ms(2000)

        # 500 mesures RMS a 1 kHz
        next_sample = utime.ticks_us()

        for i in range(500): #récupère en temps réel les 50 plus grandes valeurs RMS du signal d'extension en contraction sur 500 valeurs
            self.measure()
            val = self.rms2

            if len(value_max2) < 50:
                value_max2.append(val)
            else:
                min_actuel = min(value_max2)
                if val > min_actuel:
                    value_max2.remove(min_actuel)
                    value_max2.append(val)

            next_sample = self.wait_next_sample(next_sample)

        # --- pause entre extension et retour au repos ---
        self.transition_pause()

        # --- BRUIT ---

        self.oled.fill(0)
        self.oled.text("retourner au", 0, 20)
        self.oled.text("repos", 0, 40) #affiche consigne sur ecran
        self.oled.show()
        self.oled.fill(0)
        sleep_ms(2000)

        #flexion
        next_sample = utime.ticks_us()

        for i in range(500): #récupère en temps réel les 50 plus grandes valeurs RMS du signal de flexion au repos sur 500 valeurs
            self.measure()
            val = self.rms1

            # Moyenne de toutes les valeurs de repos
            sum_bruit1 += val

            # On conserve aussi les 50 valeurs les plus hautes
            if len(value_bruit1) < 50:
                value_bruit1.append(val)
            else:
                min_actuel = min(value_bruit1)
                if val > min_actuel:
                    value_bruit1.remove(min_actuel)
                    value_bruit1.append(val)

            next_sample = self.wait_next_sample(next_sample)

        #extension
        next_sample = utime.ticks_us()

        for i in range(500): #récupère en temps réel les 50 plus grandes valeurs RMS du signal d'extension au repos sur 500 valeurs
            self.measure()
            val = self.rms2

            # Moyenne de toutes les valeurs de repos
            sum_bruit2 += val

            # On conserve aussi les 50 valeurs les plus hautes
            if len(value_bruit2) < 50:
                value_bruit2.append(val)
            else:
                min_actuel = min(value_bruit2)
                if val > min_actuel:
                    value_bruit2.remove(min_actuel)
                    value_bruit2.append(val)

            next_sample = self.wait_next_sample(next_sample)
        
        # Niveau moyen de contraction
        self.contraction1 = sum(value_max1) / 50
        self.contraction2 = sum(value_max2) / 50

        # Niveau moyen reel au repos: utilisé par Pilotage_V2
        self.bruit1 = sum_bruit1 / 500
        self.bruit2 = sum_bruit2 / 500

        # Niveau haut du bruit (moyenne des 50 valeurs RMS les plus hautes): utilisé par Pilotage_V1
        self.bruit_high1 = sum(value_bruit1) / 50
        self.bruit_high2 = sum(value_bruit2) / 50

        # Position du seuil entre bruit haut et contraction
        alpha = 0.5

        self.max1 = self.bruit_high1 + alpha * (self.contraction1 - self.bruit_high1)
        self.max2 = self.bruit_high2 + alpha * (self.contraction2 - self.bruit_high2)

        # --- affichage resultats calibration
        self.oled.fill(0)
        self.oled.text("BF: " + str(self.bruit1), 0, 0) #affiche bruit du signal de flexion
        self.oled.text("CF: " + str(self.contraction1), 0, 20) #affiche seuil du signal de flexion
        self.oled.text("BE: "+ str(self.bruit2), 0, 35) #affiche bruit du signal d'extension
        self.oled.text("CE: " + str(self.contraction2), 0, 50) #affiche seuil du signal d'extension
        self.oled.show()

        sleep_ms(15000)
        self.oled.fill(0)
        self.oled.text("calibration fini", 0, 20)
        self.oled.show()
        sleep_ms(500)
        self.oled.fill(0)
        self.oled.text("communication", 0, 20)
        self.oled.text("en cours...", 0, 40)
        self.oled.show()
        self.oled.fill(0)

        # --- réponse HTTP ---
        payload = ujson.dumps({
            "max1": self.max1,
            "max2": self.max2,
            "bruit1": self.bruit1,
            "bruit2": self.bruit2,
            "bruit_high1": self.bruit_high1,
            "bruit_high2": self.bruit_high2,
            "contraction1": self.contraction1,
            "contraction2": self.contraction2
        })

        reponse = (
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: application/json\r\n"
            "\r\n" +
            payload
        )

        return reponse


    def measure(self):
        
        #Lescture de nouveux valeurs
        new1 = self.adc1.read_u16() - self.baseline1
        new2 = self.adc2.read_u16() - self.baseline2

        # Filtrage EMG avant le calcul RMS:  High-pass 20 Hz -> Notch 50 Hz -> Low-pass 150 Hz
        new1 = self.filter_channel1(new1)
        new2 = self.filter_channel2(new2)
        
        # Anciennes valeurs a remplacer
        old1 = self.data1[self.rms_index]
        old2 = self.data2[self.rms_index]

        # Mise a jour des sommes des carres
        self.sum_sq1 += new1 * new1 - old1 * old1
        self.sum_sq2 += new2 * new2 - old2 * old2

        # Remplacement dans les buffers
        self.data1[self.rms_index] = new1
        self.data2[self.rms_index] = new2

        # Calcul RMS
        if self.sum_sq1 < 0:
            self.sum_sq1 = 0

        if self.sum_sq2 < 0:
            self.sum_sq2 = 0

        self.rms1 = sqrt(self.sum_sq1 / self.rms_window)

        self.rms2 = sqrt(self.sum_sq2 / self.rms_window)

        # Passage a la prochaine position
        self.rms_index += 1

        if self.rms_index >= self.rms_window:
            self.rms_index = 0


    def apply_biquad(self, x, coeff, state):
        # Filtre IIR biquad:
        # y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2]
        #        - a1*y[n-1] - a2*y[n-2]

        b0 = coeff[0]
        b1 = coeff[1]
        b2 = coeff[2]
        a1 = coeff[3]
        a2 = coeff[4]

        y = (
            b0 * x
            + b1 * state[0]
            + b2 * state[1]
            - a1 * state[2]
            - a2 * state[3]
        )

        state[1] = state[0]
        state[0] = x
        state[3] = state[2]
        state[2] = y

        return y


    def filter_channel1(self, x):
        # Canal flexion
        # Butterworth passe-bande ordre 4: 20 - 150 Hz

        x = self.apply_biquad(x,self.bp_coeff1,self.bp_state1_1)
        x = self.apply_biquad(x,self.bp_coeff2,self.bp_state1_2)
        return x


    def filter_channel2(self, x):
        # Canal extension
        # Butterworth passe-bande ordre 4: 20 - 150 Hz

        x = self.apply_biquad(x,self.bp_coeff1,self.bp_state2_1)
        x = self.apply_biquad(x,self.bp_coeff2,self.bp_state2_2)
        return x


    def reset_filters(self):

        # Remise a zero des etats internes
        # du filtre passe-bande

        self.bp_state1_1 = [0.0, 0.0, 0.0, 0.0]
        self.bp_state1_2 = [0.0, 0.0, 0.0, 0.0]

        self.bp_state2_1 = [0.0, 0.0, 0.0, 0.0]
        self.bp_state2_2 = [0.0, 0.0, 0.0, 0.0]


    def reset_rms(self):

        self.data1 = [0.0] * self.rms_window
        self.data2 = [0.0] * self.rms_window

        self.sum_sq1 = 0.0
        self.sum_sq2 = 0.0

        self.rms1 = 0.0
        self.rms2 = 0.0

        self.rms_index = 0

    def do_connect(self): #Conection au wifi
        wlan = network.WLAN(network.STA_IF)
        wlan.active(True)
        print("Connection to WIFI...")

        while not wlan.isconnected():
            wlan.connect("XXXXXXXX","xxxxxxxx")

            for i in range(5):
                if wlan.isconnected():
                    break
                utime.sleep(1)
            if not wlan.isconnected():
                wlan.disconnect()
                utime.sleep(1)
        print("SSID:", wlan.config("ssid"))
        print("network config:", wlan.ifconfig())
        self.myip = wlan.ifconfig()[0]


    def listen(self): #Pico cree un server web --> il attende mesages de la PC
        print("READY")
        listening = True
        while listening:
            self.led.on() #indique visuellement que le microcontroleur est à l'écoute
            conn, client_addr = self.serv.accept()
            print("Client connected from", client_addr)
            request = conn.recv(1024).decode()
            print("Request:", request)

            message = ""
            self.led.on() #indique visuellement que le microcontroleur communique avec la prothese
            if "GET /calibrate" in request: #recois par internet la commande de calibration
                response = self.calibrate()    # réponse JSON construite par calibrate()
                message = f"Calibration Done. Baseline: {self.baseline1} for extension and {self.baseline2} for flexion"

            elif "GET /run" in request: #demarre l'acquisition a la meme frequence que la calibration
                self.led.on()

                # Securite si /run est appele alors qu'un Timer existe deja
                if self.runner is not None:
                    self.runner.deinit()

                self.runner = Timer(
                    freq=self.sample_frequency,
                    mode=Timer.PERIODIC,
                    callback=lambda t:self.measure()
                )
                response = "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\nAcquisition démarrée."

            elif "GET /poll" in request:
                payload = ujson.dumps({"signal1": self.rms1, "signal2": self.rms2})
                response = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n\r\n" + payload

            elif "GET /stop" in request:
                print("Fin de session")
                self.led.off()

                # Arrete l'acquisition sans arreter le serveur Wi-Fi
                if self.runner is not None:
                    self.runner.deinit()
                    self.runner = None

                # Nettoie les valeurs de la session precedente
                self.reset_filters()
                self.reset_rms()

                # Le Pico reste connecte au Wi-Fi et attend une nouvelle calibration
                self.oled.fill(0)
                self.oled.text("pret pour", 0, 20)
                self.oled.text("calibration", 0, 40)
                self.oled.show()

                response = (
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: text/plain\r\n"
                    "\r\n"
                    "Session terminee. Pret pour une nouvelle calibration."
                )

            elif "GET /off" in request:
                listening = False
                response = "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\nshutting off."
                if self.runner is not None:
                    self.runner.deinit()
                    self.runner = None
                self.oled.fill(0)
                self.oled.text("serveur", 0, 20)
                self.oled.text("arrete", 0, 40)
                self.oled.show()
                self.led.off() #indique visuellement la fin de la communciation

            else:
                response = "HTTP/1.1 404 Not Found\r\n\r\n"
                self.led.off() #indique visuellement la fin de la communciation


            conn.send(response.encode())
            conn.close()


server = remote_measure(26,27)
server.listen()
