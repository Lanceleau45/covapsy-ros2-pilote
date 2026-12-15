"""
TP3 – Machine à états de course, services race/start et race/stop.

WAITING --start--> RACING --bloqué & arrière libre--> REVERSING --avant dégagé|t_max--> RACING
  « bloqué » : obstacle droit devant (front < d_block), OU voiture CALÉE : elle demande
  d'avancer mais ses roues ne tournent pas (odométrie), par exemple coincée de biais contre
  un mur ou une autre voiture alors que le lidar voit l'avant dégagé.
(tout état) --stop--> STOPPED --start--> RACING
(tout état) --reset--> WAITING   (nouvelle course, appelé par la direction de course)
"""
from covapsy_autonomy.common import declare, Params, RACE_STATE_QOS, run
from ackermann_msgs.msg import AckermannDriveStamped
from covapsy_interfaces.msg import RaceState, ScanSummary, Ultrasons
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

NAMES = {RaceState.WAITING: 'WAITING', RaceState.RACING: 'RACING',
         RaceState.REVERSING: 'REVERSING', RaceState.STOPPED: 'STOPPED'}


class RaceManager(Node):

    def __init__(self) -> None:
        super().__init__('race_manager')
        declare(self, 'd_block', 0.25, 'Bloqué si front < d_block (m)', 0.05, 2.0)
        declare(self, 't_block', 1.0, 'Durée de blocage avant marche arrière (s)', 0.1, 5.0)
        declare(self, 'd_rear_clear', 0.30, 'Marche arrière permise si rear > (m)', 0.05, 2.0)
        declare(self, 'd_clear', 0.6, 'Fin de marche arrière si front > (m)', 0.1, 3.0)
        declare(self, 't_reverse_max', 2.0, 'Durée maximale de marche arrière (s)', 0.2, 5.0)
        declare(self, 'use_ultrasound', True,
                'Combine lidar et ultrasons avant / arrière (topic ultrasons, min des deux)')
        declare(self, 'detect_stall', True,
                'Marche arrière aussi si la voiture est calée (avance demandée, roues arrêtées)')
        declare(self, 'v_stall', 0.05, 'Calée si |vitesse odométrie| < v_stall (m/s)', 0.0, 1.0)
        declare(self, 'cmd_stall', 0.2, '... alors que la vitesse commandée > cmd_stall (m/s)',
                0.0, 3.0)
        declare(self, 't_stall', 1.0, 'Durée calée avant marche arrière (s)', 0.1, 5.0)
        declare(self, 'd_rear_stall', 0.12,
                'Après un calage, marche arrière permise si rear > (m) : un recul de quelques cm '
                'suffit souvent à décoincer (safety_watchdog arrête le recul à d_emergency_rear)',
                0.0, 1.0)
        declare(self, 't_reverse_min_stall', 1.0,
                'Durée minimale de la marche arrière après un calage (s)', 0.0, 5.0)
        declare(self, 'autostart_delay', -1.0,
                'Si >= 0 : race/start automatique après ce délai (s), pour les essais')
        self.p = Params(self)

        self.state = RaceState.WAITING
        self.reason = 'initialisation'
        self.summary: ScanSummary | None = None
        self.us = {'front': float('inf'), 'rear': float('inf')}
        self.wrong_way = False
        self.blocked_since = None
        self.reverse_since = None
        self.v_odom = None           # vitesse mesurée aux roues (None : pas d'odométrie)
        self.v_cmd = 0.0             # vitesse commandée (sortie de safety_watchdog)
        self.stalled_since = None
        self.reverse_min = 0.0       # durée minimale de la marche arrière en cours (s)
        self.t0 = self.get_clock().now()

        self.pub = self.create_publisher(RaceState, 'race/state', RACE_STATE_QOS)
        self.create_subscription(ScanSummary, 'perception/scan_summary', self.on_summary, 10)
        self.create_subscription(Ultrasons, 'ultrasons', self.on_us, qos_profile_sensor_data)
        self.create_subscription(Bool, 'perception/wrong_way', self.on_wrong_way, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(AckermannDriveStamped, 'drive', self.on_drive, 10)
        self.create_service(Trigger, 'race/start', self.on_start)
        self.create_service(Trigger, 'race/stop', self.on_stop)
        self.create_service(Trigger, 'race/reset', self.on_reset)
        self.create_timer(0.1, self.on_timer)
        self.publish()

    # --- Entrées ---------------------------------------------------------------
    def on_summary(self, msg: ScanSummary) -> None:
        self.summary = msg

    def on_us(self, msg: Ultrasons) -> None:
        # les 4 ultrasons dans un message ; inf = rien à portée
        self.us['front'], self.us['rear'] = msg.avant, msg.arriere

    def on_odom(self, msg: Odometry) -> None:
        self.v_odom = msg.twist.twist.linear.x

    def on_drive(self, msg: AckermannDriveStamped) -> None:
        self.v_cmd = msg.drive.speed

    def on_wrong_way(self, msg: Bool) -> None:
        if msg.data and not self.wrong_way:
            self.get_logger().warn('Contresens détecté par la caméra')
            self.reason = 'alerte contresens'
            self.publish()
        self.wrong_way = msg.data

    def on_start(self, request, response):
        if self.state in (RaceState.WAITING, RaceState.STOPPED):
            self.transition(RaceState.RACING, 'race/start')
            response.success, response.message = True, 'départ'
        else:
            response.success, response.message = False, f'déjà en {NAMES[self.state]}'
        return response

    def on_stop(self, request, response):
        prev = NAMES[self.state]
        self.transition(RaceState.STOPPED, 'race/stop')
        response.success, response.message = True, f'arrêt (était {prev})'
        return response

    def on_reset(self, request, response):
        prev = NAMES[self.state]
        self.transition(RaceState.WAITING, 'race/reset')
        response.success, response.message = True, f'remise sur la grille (était {prev})'
        return response

    # --- Machine à états -------------------------------------------------------
    def transition(self, state, reason, reverse_min=0.0) -> None:
        if state != self.state:
            self.get_logger().info(f'{NAMES[self.state]} -> {NAMES[state]} ({reason})')
        self.state, self.reason = state, reason
        self.blocked_since = None
        self.stalled_since = None
        self.reverse_min = reverse_min
        self.reverse_since = self.get_clock().now() if state == RaceState.REVERSING else None
        self.publish()

    def distance(self, side) -> float:
        d = getattr(self.summary, side)
        if self.p.use_ultrasound:
            d = min(d, self.us[side])
        return d

    def on_timer(self) -> None:
        now = self.get_clock().now()
        if (self.p.autostart_delay >= 0.0 and self.state == RaceState.WAITING
                and now - self.t0 > Duration(seconds=self.p.autostart_delay)):
            self.transition(RaceState.RACING, 'autostart')

        if self.summary is not None and self.state == RaceState.RACING:
            front = self.distance('front')
            if front < self.p.d_block:
                if self.blocked_since is None:
                    self.blocked_since = now
                elif now - self.blocked_since > Duration(seconds=self.p.t_block):
                    rear = self.distance('rear')
                    if rear > self.p.d_rear_clear:
                        self.transition(RaceState.REVERSING, f'bloqué (front {front:.2f} m)')
                    else:
                        self.get_logger().warn(f'bloqué mais arrière occupé ({rear:.2f} m)',
                                               throttle_duration_sec=1.0)
            else:
                self.blocked_since = None
                self.check_stall(now)

        elif self.summary is not None and self.state == RaceState.REVERSING:
            front = self.distance('front')
            # après un calage, l'avant est souvent déjà dégagé : reculer au moins reverse_min
            assez = now - self.reverse_since >= Duration(seconds=self.reverse_min)
            if front > self.p.d_clear and assez:
                self.transition(RaceState.RACING, f'dégagé (front {front:.2f} m)')
            elif now - self.reverse_since > Duration(seconds=self.p.t_reverse_max):
                self.transition(RaceState.RACING, 'durée max de marche arrière')
            elif self.distance('rear') < 0.5 * self.p.d_rear_clear:
                self.transition(RaceState.RACING, 'obstacle derrière')
        self.publish()

    def check_stall(self, now) -> None:
        """Calage : avance demandée mais roues arrêtées pendant t_stall -> marche arrière."""
        stalled = (self.p.detect_stall and self.v_odom is not None
                   and self.v_cmd > self.p.cmd_stall and abs(self.v_odom) < self.p.v_stall)
        if not stalled:
            self.stalled_since = None
        elif self.stalled_since is None:
            self.stalled_since = now
        elif now - self.stalled_since > Duration(seconds=self.p.t_stall):
            rear = self.distance('rear')
            if rear > self.p.d_rear_stall:
                self.transition(RaceState.REVERSING, 'calée (roues arrêtées)',
                                reverse_min=self.p.t_reverse_min_stall)
            else:
                self.get_logger().warn(f'calée mais arrière occupé ({rear:.2f} m)',
                                       throttle_duration_sec=1.0)

    def publish(self) -> None:
        msg = RaceState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self.state
        msg.reason = self.reason + (' [contresens]' if self.wrong_way else '')
        self.pub.publish(msg)


def main(args=None) -> None:
    run(RaceManager, args)
