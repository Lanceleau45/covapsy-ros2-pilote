"""
Pilote de BASE (copie figée du nœud pilote d'origine).  NE PAS MODIFIER.

Sert d'ADVERSAIRE dans « covapsy duel » (exécutable « adversaire », niveaux lent / moyen /
rapide réglés par paramètres dans launch/duel.launch.py). Votre code est dans pilote.py.

L'adversaire (classe Adversaire, en bas du fichier) = ce pilote de base + UNE règle en plus :
après une bousculade, s'il roule à contresens (service perception/sens_circuit), il fait
demi-tour. Sinon il ferait des tours à l'envers et percuterait les autres de face.
"""
import math
import time

from ackermann_msgs.msg import AckermannDriveStamped
from covapsy_interfaces.msg import RaceState, Ultrasons
from covapsy_interfaces.srv import SensCircuit
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker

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
}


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
        self.etat = msg.state

    def on_ultrasons(self, msg: Ultrasons):
        """Les 4 ultrasons (avant, arriere, gauche, droite) en m ; inf = rien à moins de 2 m."""
        self.us = msg

    def on_scan(self, msg: LaserScan):
        """Appelé à chaque tour du lidar (~10 Hz) : décider puis publier une commande."""
        t0 = time.perf_counter()
        angles, distances = scan_vers_tableaux(msg)

        if self.etat == RaceState.RACING:
            self.cote_recul = None
            braquage, angle_cible = self.calculer_braquage(angles, distances)
            vitesse = self.calculer_vitesse(angles, distances, braquage)
            self.publier_debogage(msg, angle_cible, angles, distances)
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

        calcul_ms = (time.perf_counter() - t0) * 1e3
        self.get_logger().info(
            f'état {self.etat}  v {vitesse:+.2f} m/s  braquage {math.degrees(braquage):+5.1f}°'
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
        (données physiques : README, §8)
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


class Adversaire(Pilote):
    """Pilote de base + retour dans le bon sens après un contresens.

    Détection : le service perception/sens_circuit (couleurs des bordures, moyenne ~1 s)
    est interrogé toutes les 0,5 s ; 3 réponses « contresens » d'affilée -> demi-tour.
    Manœuvre : demi-tour en plusieurs fois, guidé par le cap de l'odométrie : en avant
    braqué à fond, en arrière braqué à l'opposé, jusqu'à avoir tourné de ~180°.

    Marche arrière : si une nouvelle marche arrière arrive peu après la précédente, celle-ci
    n'a pas suffi (voiture coincée en biais) : on recule cette fois braqué de l'autre côté.
    """

    PERIODE_SENS = 0.5          # s entre deux questions au service
    N_CONTRESENS = 3            # réponses « contresens » d'affilée avant de réagir
    TOLERANCE_CAP = 0.5         # rad (~30°) : demi-tour fini à moins de ça du cap visé
    DUREE_MAX = 15.0            # s : abandon d'un demi-tour qui n'aboutit pas
    REPOS = 4.0                 # s sans écouter le service après une manœuvre (sa moyenne
    #                             sur ~1 s dit encore « contresens » juste après)
    RECUL_RAPPROCHE = 6.0       # s : marche arrière moins de 6 s après la précédente = échec

    def __init__(self, nom='adversaire'):
        super().__init__(nom)
        self.declare_parameter('couleur_droite', 'vert', ParameterDescriptor(
            description='couleur du mur de DROITE dans le bon sens (vert | rouge)'))
        self.cap = None                  # cap odométrie (rad), None tant que pas d'odom
        self.n_contresens = 0
        self.demi_tour = None            # manœuvre en cours : dict, sinon None
        self.repos_jusqua = None         # instant jusqu'auquel on ignore le service
        self.attente = False             # une requête est en vol
        self.dernier_recul = None        # (fin de la dernière marche arrière, côté choisi)
        self.cote_impose = None          # côté imposé à la prochaine marche arrière
        self.client_sens = self.create_client(SensCircuit, 'perception/sens_circuit')
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_timer(self.PERIODE_SENS, self.verifier_sens)

    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9   # temps simulé (s)

    def on_etat(self, msg: RaceState):
        t = self.maintenant()
        if msg.state == RaceState.REVERSING and self.etat != RaceState.REVERSING:
            if self.dernier_recul is not None and t - self.dernier_recul[0] < self.RECUL_RAPPROCHE:
                self.cote_impose = -self.dernier_recul[1]      # l'autre côté, cette fois
        elif self.etat == RaceState.REVERSING and msg.state != RaceState.REVERSING:
            if self.cote_recul is not None:
                self.dernier_recul = (t, self.cote_recul)
            self.cote_impose = None
        super().on_etat(msg)

    def se_degager(self, angles, distances):
        if self.cote_recul is None and self.cote_impose is not None:
            self.cote_recul = self.cote_impose
        return super().se_degager(angles, distances)

    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self.cap = 2.0 * math.atan2(q.z, q.w)

    # --- détection ---------------------------------------------------------------
    def verifier_sens(self):
        if (self.etat != RaceState.RACING or self.demi_tour is not None or self.attente
                or self.cap is None or not self.client_sens.service_is_ready()
                or (self.repos_jusqua is not None and self.maintenant() < self.repos_jusqua)):
            return
        droite = self.get_parameter('couleur_droite').value
        gauche = 'rouge' if droite == 'vert' else 'vert'
        self.attente = True
        futur = self.client_sens.call_async(
            SensCircuit.Request(couleur_droite=droite, couleur_gauche=gauche))
        futur.add_done_callback(self.on_sens)

    def on_sens(self, futur):
        self.attente = False
        r = futur.result()
        if r is None or not r.success or r.sens != -1:
            self.n_contresens = 0
            return
        self.n_contresens += 1
        if self.n_contresens >= self.N_CONTRESENS and self.demi_tour is None:
            self.get_logger().warning(f'contresens : demi-tour ({r.message})')
            self.demi_tour = {'cible': self.cap + math.pi, 't0': self.maintenant(),
                              'cote': None, 'phase': 'avant', 't_phase': self.maintenant()}
            self.n_contresens = 0

    # --- manœuvre ----------------------------------------------------------------
    def on_scan(self, msg: LaserScan):
        if self.demi_tour is None or self.etat != RaceState.RACING:
            super().on_scan(msg)                     # pilote de base (ou marche arrière)
            return
        angles, distances = scan_vers_tableaux(msg)
        vitesse, braquage = self.manoeuvrer(angles, distances)
        cmd = AckermannDriveStamped()
        cmd.header.stamp = msg.header.stamp
        cmd.drive.speed, cmd.drive.steering_angle = float(vitesse), float(braquage)
        self.pub_drive.publish(cmd)

    def manoeuvrer(self, angles, distances):
        d, t = self.demi_tour, self.maintenant()
        ecart = math.atan2(math.sin(d['cible'] - self.cap), math.cos(d['cible'] - self.cap))
        if abs(ecart) < self.TOLERANCE_CAP or t - d['t0'] > self.DUREE_MAX:
            fini = abs(ecart) < self.TOLERANCE_CAP
            self.get_logger().info(f"demi-tour {'terminé' if fini else 'abandonné'} "
                                   f"en {t - d['t0']:.1f} s")
            self.demi_tour, self.repos_jusqua = None, t + self.REPOS
            return 0.0, 0.0
        if d['cote'] is None:                        # tourner du côté le plus libre
            g = distance_secteur(angles, distances, 30, 150)
            dr = distance_secteur(angles, distances, -150, -30)
            d['cote'] = 1.0 if g >= dr else -1.0
        devant = min(distance_secteur(angles, distances, -25, 25), self.us.avant)
        arriere = min(distance_secteur(angles, distances, 155, -155), self.us.arriere)
        if d['phase'] == 'avant' and devant < 0.35:
            d['phase'], d['t_phase'] = 'arriere', t
        elif d['phase'] == 'arriere' and (arriere < 0.25 or t - d['t_phase'] > 1.5):
            d['phase'], d['t_phase'] = 'avant', t
        if d['phase'] == 'avant':
            return 0.5, d['cote'] * BRAQUAGE_MAX
        # en arrière, braquer à l'opposé fait pivoter le nez du même côté
        return -0.5, -d['cote'] * BRAQUAGE_MAX


def main(args=None, classe=Pilote):
    rclpy.init(args=args)
    noeud = classe()
    try:
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:                                             # 2e Ctrl+C : contexte déjà fermé
            noeud.destroy_node()
            rclpy.try_shutdown()
        except (Exception, KeyboardInterrupt):           # noqa: B902
            pass


def main_adversaire(args=None):
    main(args, classe=Adversaire)
