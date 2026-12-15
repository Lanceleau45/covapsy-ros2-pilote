"""
=====================================================================================
  NŒUD ROS 2 « pilote » DE L'ÉQUIPE — LE FICHIER QUE VOUS DÉVELOPPEZ
=====================================================================================

Équipe : ........................   Membres : ......................................

Ce nœud conduit la voiture. Il fonctionne déjà : il suit la piste à VITESSE CONSTANTE
(il ralentit seulement si quelque chose est tout près, droit devant : anti-collision).
Objectifs de la semaine : comprendre et pratiquer ROS 2 sur ce nœud, puis le rendre le
plus RAPIDE possible pour gagner la course (covapsy chrono, covapsy duel).

        /scan (LaserScan) ──────┐
        /race/state (RaceState) ┼──▶ [ pilote ] ──▶ /drive_raw (AckermannDriveStamped)
        /ultrasons (Ultrasons) ─┘          ├──────▶ /pilote/angle_cible (Float32, débogage)
                                           └──────▶ /pilote/marqueur (Marker, rviz2)

  Voir la direction visée : flèche dans la fenêtre « covapsy sim », courbe avec
  « ros2 run rqt_plot rqt_plot /pilote/angle_cible/data », flèche 3D dans rviz2
  (Add -> Marker, topic /pilote/marqueur).

  /drive_raw passe ensuite par safety_watchdog (sécurité) avant d'arriver à la voiture.
  Hors état RACING / REVERSING, la voiture reste immobile quoi que publie ce nœud.

Réglages = PARAMÈTRES ROS 2 (fichier config/pilote.yaml), modifiables EN MARCHE :
    ros2 param list /pilote
    ros2 param set /pilote vitesse 1.5

Conventions REP 103 : angle et braquage > 0 = GAUCHE ; vitesse > 0 = AVANT.
Limites : braquage 0,35 rad, vitesse 3 m/s (au-delà, saturé par la sécurité).
Pistes d'amélioration : repères « AMÉLIORATION », README (§7, le défi vitesse).

PILOTE INTELLIGENT (réseau de neurones en NumPy pur, voir les deux fichiers) :
  1. CLONAGE  (behavioral_cloning.py) : enregistrer le pilote classique (enregistrer: true),
     entraîner un réseau qui l'imite, puis le laisser conduire (mode_intelligent: true).
     DAgger : enregistrer: true ET mode_intelligent: true -> le clone conduit, le pilote
     classique note ce qu'il aurait fait ; on ré-entraîne sur TOUS les fichiers (cloner ia/).
  2. A2C      (advantage_a2c.py) : partir du clone et l'améliorer par renforcement en
     roulant (apprentissage: true). Récompense : calculer_recompense() (AMÉLIORATION 5).
  Le pas à pas est dans le README, §8.
=====================================================================================
"""
import math
import os
import pickle
import signal
import time
from datetime import datetime

from ackermann_msgs.msg import AckermannDriveStamped
from covapsy_interfaces.msg import RaceState, Ultrasons
from geometry_msgs.msg import Point
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker

from covapsy_pilote.advantage_a2c import ActorCritic
from covapsy_pilote.behavioral_cloning import scan_vers_entree, sortie_vers_commande
from covapsy_pilote.outils_scan import distance_secteur, limiter, lisser, scan_vers_tableaux

BRAQUAGE_MAX = 0.35          # rad (≈ 20°), butée mécanique de la TT02
EMPATTEMENT = 0.257          # m

# race/state est publié en « transient local » : le dernier état est rejoué à l'abonnement
QOS_ETAT = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)

# Paramètres ROS 2 : nom -> (valeur par défaut, description)
PARAMETRES = {
    'vitesse': (1.0, 'm/s, vitesse CONSTANTE en course (AMÉLIORATION 1)'),
    'distance_securite': (1.0, 'm, anti-collision : ralentir si un obstacle est plus proche, '
                               'droit devant'),
    'k_direction': (1.0, 'gain : braquage = k_direction x angle visé'),
    'k_murs': (0.8, "gain du garde-fou : s'écarter du mur le plus proche"),
    'distance_murs': (0.8, "m, le garde-fou n'agit qu'en dessous de cette distance"),
    'champ_deg': (90.0, 'degrés, on ne regarde que devant : +/- champ'),
    'portee': (4.0, 'm, distances saturées au-delà'),
    'lissage': (15, 'points, lissage du scan (1 point par degré)'),
    'vitesse_recul': (0.5, 'm/s, vitesse de marche arrière'),
    # --- pilote intelligent (chemins relatifs = par rapport à student_ws) ---
    'enregistrer': (False, 'enregistrer scans + commandes (pour le clonage) ; sauvé à '
                           "l'arrêt du nœud ou en repassant à false"),
    'fichier_donnees': ('ia/donnees', 'préfixe des fichiers de données : chaque '
                                      'enregistrement crée <préfixe>_<date_heure>.pkl'),
    'mode_intelligent': (False, 'true : le réseau conduit à la place du pilote classique'),
    'apprentissage': (False, "true : l'A2C explore et apprend en roulant"),
    'poids_clone': ('ia/poids_mlp.npz', 'réseau appris par clonage (behavioral_cloning.py)'),
    'poids_a2c': ('ia/poids_a2c.npz', "réseau amélioré par l'A2C : chargé s'il existe, "
                                      "sauvé pendant l'apprentissage"),
    'a2c_sigma': (0.1, "amplitude de l'exploration (bruit sur la commande avant tanh)"),
    'a2c_gamma': (0.95, 'importance du futur dans la récompense (0 < gamma < 1)'),
    'distance_choc': (0.18, 'm, scan plus proche que ça = choc : fin d\'épisode, punition'),
}


def chemin_ia(nom):
    """Chemin relatif -> dans student_ws (COVAPSY_STUDENT_WS), quel que soit le dossier courant."""
    if os.path.isabs(nom):
        return nom
    return os.path.join(os.environ.get('COVAPSY_STUDENT_WS', os.getcwd()), nom)


class Pilote(Node):
    """Pilote de base : viser la direction la plus dégagée, à vitesse constante."""

    def __init__(self, nom='pilote'):
        super().__init__(nom)
        # 1. PARAMÈTRES (lus à chaque scan : un « ros2 param set » agit immédiatement ;
        #    « ros2 param describe /pilote vitesse » affiche la description)
        for cle, (defaut, description) in PARAMETRES.items():
            self.declare_parameter(cle, defaut, ParameterDescriptor(description=description))

        # 2. ÉTAT INTERNE (mémoire entre deux appels)
        self.etat = RaceState.WAITING
        self.us = Ultrasons(avant=math.inf, arriere=math.inf, gauche=math.inf,
                            droite=math.inf)   # dernières distances ultrasons (m)
        self.cote_recul = None       # côté choisi pendant une marche arrière

        # 3. ABONNEMENTS (entrées)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(RaceState, 'race/state', self.on_etat, QOS_ETAT)
        self.create_subscription(Ultrasons, 'ultrasons', self.on_ultrasons,
                                 qos_profile_sensor_data)

        # 4. PUBLICATIONS (sorties)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, 'drive_raw', 10)
        self.pub_cible = self.create_publisher(Float32, 'pilote/angle_cible', 10)
        self.pub_marqueur = self.create_publisher(Marker, 'pilote/marqueur', 10)

        # 5. PILOTE INTELLIGENT : données pour le clonage, agent A2C
        self.data = self.donnees_vides()
        self.enregistrait = False    # pour sauver quand « enregistrer » repasse à false
        self.agent = None            # créé au premier scan en mode intelligent
        self.agent_state = None      # transition en cours (s, a, u), None = pas encore de s
        self.agent_action = [[0.0, 0.0]]
        self.agent_u = None
        self.stats = {'n': 0, 'recompense': 0.0, 'chocs': 0}

        self.get_logger().info('pilote prêt : en attente de /scan et de /race/state')

    def p(self, cle):
        """Valeur courante d'un paramètre ROS 2."""
        return self.get_parameter(cle).value

    # ---------------------------------------------------------------------------------
    # CALLBACKS
    # ---------------------------------------------------------------------------------
    def on_etat(self, msg: RaceState):
        if msg.state != self.etat:
            self.get_logger().info(f'état de course : {msg.state} ({msg.reason})')
        if (msg.state == RaceState.REVERSING and self.agent is not None
                and self.agent_state is not None and self.p('apprentissage')):
            self.terminer_episode()               # bloqué contre un mur : grosse punition
        if msg.state != RaceState.RACING:
            self.agent_state = None               # pas de transition à cheval sur un arrêt
        self.etat = msg.state

    def on_ultrasons(self, msg: Ultrasons):
        """Les 4 ultrasons (avant, arriere, gauche, droite) en m ; inf = rien à moins de 2 m."""
        self.us = msg

    def pilotage_classique(self, msg, angles, distances):
        braquage, angle_cible = self.calculer_braquage(angles, distances)
        vitesse = self.calculer_vitesse(angles, distances, braquage)
        self.publier_debogage(msg, angle_cible, angles, distances)
        return vitesse, braquage

    def pilote_intelligent(self, angles, distances):
        """Le réseau conduit : clone seul, ou clone amélioré en ligne par l'A2C."""
        if self.agent is None:
            try:
                self.agent = self.creer_agent()
            except (OSError, ValueError, KeyError, AssertionError) as e:   # pas de réseau
                self.get_logger().error(f'pilote intelligent impossible ({e}) : '
                                        'retour au pilote classique (mode_intelligent=false)')
                self.set_parameters([Parameter('mode_intelligent', value=False)])
                return 0.0, 0.0                           # un seul scan à l'arrêt
        X = scan_vers_entree(angles, distances).reshape((1, -1))   # même prétraitement
        apprendre = self.p('apprentissage')                         # qu'au clonage !
        self.agent.sigma, self.agent.gamma = self.p('a2c_sigma'), self.p('a2c_gamma')

        # transition précédente (s, a, u) --> récompense r, état suivant s' = X
        done = False
        if apprendre and self.agent_state is not None:
            r, done = self.calculer_recompense(angles, distances)
            self.agent.learn(self.agent_state, self.agent_action, self.agent_u, r, X, done)
            self.suivre_apprentissage(r, done)

        cmd_norm, u = self.agent.choose_action(X, explorer=apprendre)
        if done:      # choc : l'épisode s'arrête, la prochaine transition part de zéro
            self.agent_state = None
        else:
            self.agent_state, self.agent_action, self.agent_u = X, cmd_norm, u
        return sortie_vers_commande(cmd_norm[0])

    def creer_agent(self):
        """Acteur = poids A2C s'ils existent (reprise), sinon le clone."""
        a2c, clone = chemin_ia(self.p('poids_a2c')), chemin_ia(self.p('poids_clone'))
        depart = a2c if os.path.isfile(a2c) else clone
        if not os.path.isfile(depart):
            raise FileNotFoundError(f'aucun réseau : {clone} (lancer behavioral_cloning)')
        agent = ActorCritic(poids_clone=depart, sigma=self.p('a2c_sigma'),
                            gamma=self.p('a2c_gamma'))
        if depart == a2c:
            agent.charger_critique(a2c)
        self.get_logger().info(f'pilote intelligent : réseau {depart}')
        return agent

    def calculer_recompense(self, angles, distances):
        """Récompense de la DERNIÈRE commande, vue depuis le nouveau scan -> (r, done).

        AMÉLIORATION 5 : c'est VOUS qui dites à l'A2C ce qu'est « bien conduire ».
        Ici : aller vite rapporte, frôler un mur coûte, un choc coûte cher et termine
        l'épisode. Essayez autre chose (rester au milieu, braquer en douceur...) et
        regardez ce que la voiture apprend : elle optimise EXACTEMENT ce que vous écrivez.
        """
        vitesse_prec = float(self.agent_action[0][1])           # dans [-1, 1] (x 3 m/s)
        
        proche = min(distance_secteur(angles, distances, -100, 100), self.us.avant)
        if proche < self.p('distance_choc'):
            return -1.0, True
        r = vitesse_prec                                       # vite = bien
        r -= 0.5 * max(0.0, (0.5 - proche) / 0.5)              # trop près d'un mur = mal
        return r, False

    def terminer_episode(self):
        """Passage en marche arrière : la dernière commande a mené au blocage."""
        s = self.agent_state
        self.agent.learn(s, self.agent_action, self.agent_u, -1.0, s, True)
        self.suivre_apprentissage(-1.0, True)
        self.agent_state = None

    def suivre_apprentissage(self, r, done):
        st = self.stats
        st['n'] += 1
        st['recompense'] += 0.01 * (r - st['recompense'])     # moyenne glissante
        st['chocs'] += int(done)
        self.get_logger().info(
            f"A2C pas {self.agent.n_pas}  récompense moy. {st['recompense']:+.3f}  "
            f"chocs {st['chocs']}", throttle_duration_sec=2.0)
        if st['n'] % 1000 == 0:                                # sauvegarde régulière
            self.agent.sauver(chemin_ia(self.p('poids_a2c')))

    @staticmethod
    def donnees_vides():
        return {'scan_angle': [], 'scan_distance': [], 'pilote_angle': [],
                'pilote_vitesse': [], 'pilote_etat': []}

    def sauvegarder(self):
        """Appelé à l'arrêt du nœud : données enregistrées et réseau A2C.

        Ctrl+C est ignoré le temps de l'écriture (ros2 launch en envoie souvent deux) :
        un fichier à moitié écrit serait illisible.
        """
        ancien = signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            if self.data['pilote_angle']:
                # un NOUVEAU fichier à chaque fois : rien n'est écrasé, on cumule les
                # pistes en donnant tous les fichiers au clonage (cloner ia/)
                prefixe = chemin_ia(self.p('fichier_donnees'))
                prefixe = prefixe[:-4] if prefixe.endswith('.pkl') else prefixe
                chemin = f"{prefixe}_{datetime.now():%Y-%m-%d_%Hh%Mm%S}.pkl"
                os.makedirs(os.path.dirname(chemin), exist_ok=True)
                with open(chemin + '.tmp', 'wb') as f:
                    pickle.dump(self.data, f)
                os.replace(chemin + '.tmp', chemin)       # le fichier n'existe qu'entier
                print(f"pilote : {len(self.data['pilote_angle'])} exemples -> {chemin}")
                self.data = self.donnees_vides()          # prochain enregistrement : à part
            if self.agent is not None and self.stats['n'] > 0:
                chemin = chemin_ia(self.p('poids_a2c'))
                self.agent.sauver(chemin)
                print(f'pilote : réseau A2C -> {chemin}')
        finally:
            signal.signal(signal.SIGINT, ancien)

    def on_scan(self, msg: LaserScan):
        """Appelé à chaque tour du lidar (~10 Hz) : décider puis publier une commande."""
        t0 = time.perf_counter()
        angles, distances = scan_vers_tableaux(msg)
        etiquette = None                                 # commande à enregistrer
        if self.etat == RaceState.RACING:
            self.cote_recul = None
            if self.p('mode_intelligent'):
                vitesse, braquage = self.pilote_intelligent(angles, distances)
                if self.p('enregistrer'):                # DAgger : le réseau conduit, mais
                    etiquette = self.pilotage_classique(msg, angles, distances)  # on note
                    # ce que le pilote classique AURAIT fait dans cette situation
            else:
                vitesse, braquage = self.pilotage_classique(msg, angles, distances)

        elif self.etat == RaceState.REVERSING:
            vitesse, braquage = self.se_degager(angles, distances)
        else:                                            # WAITING ou STOPPED
            self.cote_recul = None
            vitesse, braquage = 0.0, 0.0

        cmd = AckermannDriveStamped()
        cmd.header.stamp = msg.header.stamp
        cmd.drive.speed = float(vitesse)
        cmd.drive.steering_angle = float(braquage)
        self.pub_drive.publish(cmd)

        # ---------------- enregistrer pour le clonage --------
        enregistrer = self.p('enregistrer')
        if enregistrer:
            v_note, b_note = etiquette or (vitesse, braquage)
            self.data['scan_angle'].append(angles.astype(np.float32))
            self.data['scan_distance'].append(distances.astype(np.float32))
            self.data['pilote_etat'].append(int(self.etat))
            self.data['pilote_angle'].append(float(b_note))
            self.data['pilote_vitesse'].append(float(v_note))
        elif self.enregistrait:                          # « enregistrer » vient de passer à false
            self.sauvegarder()
        self.enregistrait = enregistrer
        # ------------------------------------------------------
        calcul_ms = (time.perf_counter() - t0) * 1e3
        self.get_logger().info(
            f'état {self.etat}  v {vitesse:+.2f} m/s  braquage {math.degrees(braquage):+5.1f}° {float(self.agent_action[0][1])}'
            f'  ({calcul_ms:.1f} ms)', throttle_duration_sec=1.0)

    # ---------------------------------------------------------------------------------
    # DÉBOGAGE : rendre visible ce que le nœud a décidé
    # ---------------------------------------------------------------------------------
    def publier_debogage(self, scan, angle, angles, distances):
        """Direction visée : angle (Float32) et flèche rviz2 (Marker) dans le repère du lidar."""
        self.pub_cible.publish(Float32(data=float(angle)))
        i = int(np.argmin(np.abs(angles - angle)))           # rayon le plus proche de l'angle
        longueur = float(min(distances[i], self.p('portee')))  # = distance libre visée
        m = Marker()
        m.header = scan.header                               # même repère et même instant
        m.ns, m.id = 'pilote', 0
        m.type, m.action = Marker.ARROW, Marker.ADD
        m.points = [Point(), Point(x=longueur * math.cos(angle), y=longueur * math.sin(angle))]
        m.scale.x, m.scale.y, m.scale.z = 0.03, 0.08, 0.1    # tige, pointe (m)
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.8, 0.2, 1.0
        m.lifetime.nanosec = 500_000_000                     # disparaît si le nœud se tait
        self.pub_marqueur.publish(m)

    # ---------------------------------------------------------------------------------
    # DIRECTION
    # ---------------------------------------------------------------------------------
    def calculer_braquage(self, angles, distances):
        """Braquer vers la direction la plus dégagée, en s'écartant des murs proches.

        AMÉLIORATION 2 : est-ce la meilleure trajectoire ? Observez où passe la voiture
        dans les virages, près du mur intérieur et autour des obstacles.
        """
        angle = self.direction_plus_degagee(angles, distances)
        lim = self.p('distance_murs')
        g = min(distance_secteur(angles, distances, 15, 120), lim)     # mur à gauche
        d = min(distance_secteur(angles, distances, -120, -15), lim)   # mur à droite
        braquage = self.p('k_direction') * angle + self.p('k_murs') * (g - d)
        return limiter(braquage, -BRAQUAGE_MAX, BRAQUAGE_MAX), angle

    def direction_plus_degagee(self, angles, distances):
        """Angle (rad) de la direction la plus dégagée devant la voiture."""
        devant = np.abs(angles) <= math.radians(self.p('champ_deg'))
        if not np.any(devant):
            return 0.0
        a = angles[devant]
        d = lisser(np.minimum(distances[devant], self.p('portee')), int(self.p('lissage')))
        meilleurs = np.flatnonzero(d >= d.max() - 0.05)     # directions ~maximales
        return float(a[meilleurs[len(meilleurs) // 2]])

    # ---------------------------------------------------------------------------------
    # VITESSE
    # ---------------------------------------------------------------------------------
    def calculer_vitesse(self, angles, distances, braquage):
        """Vitesse CONSTANTE, la même en ligne droite et en virage.

        Seule exception, l'ANTI-COLLISION : si un obstacle (mur, voiture) est à moins de
        distance_securite droit devant (lidar ou ultrason avant), la vitesse baisse,
        jusqu'à 30 % de la vitesse au contact.

        AMÉLIORATION 1 : quelle vitesse constante maximale passe sans choc ?
        AMÉLIORATION 3 : à vous d'inventer une vitesse VARIABLE. Questions pour démarrer :
        que se passe-t-il en virage quand on va trop vite ? Comment savoir, avec le scan
        seul, qu'un virage arrive ? Quelle distance faut-il pour freiner ?
        (données physiques : README, §7)
        """
        devant = min(distance_secteur(angles, distances, -10, 10), self.us.avant)
        facteur = limiter(devant / self.p('distance_securite'), 0.3, 1.0)
        return self.p('vitesse') * facteur

    # ---------------------------------------------------------------------------------
    # MARCHE ARRIÈRE (race_manager a détecté un blocage : état REVERSING)
    # ---------------------------------------------------------------------------------
    def se_degager(self, angles, distances):
        """Reculer en orientant le nez vers le côté le plus libre.

        En marche arrière, roues à DROITE = le nez pivote vers la GAUCHE.
        AMÉLIORATION 4 : chaque marche arrière coûte ~2 s : mieux vaut l'éviter.
        """
        if self.cote_recul is None:                      # choisi une fois par manœuvre
            g = distance_secteur(angles, distances, 60, 120)
            d = distance_secteur(angles, distances, -120, -60)
            self.cote_recul = 1.0 if g >= d else -1.0
        arriere = min(distance_secteur(angles, distances, 160, -160), self.us.arriere)
        braquage = -self.cote_recul * BRAQUAGE_MAX
        if arriere < 0.15:
            return 0.0, braquage
        return -self.p('vitesse_recul'), braquage


def main(args=None, classe=Pilote):
    rclpy.init(args=args)
    noeud = classe()
    try:
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        noeud.sauvegarder()                              # données / réseau appris
        try:                                             # 2e Ctrl+C : contexte déjà fermé
            noeud.destroy_node()
            rclpy.try_shutdown()
        except (Exception, KeyboardInterrupt):           # noqa: B902
            pass
