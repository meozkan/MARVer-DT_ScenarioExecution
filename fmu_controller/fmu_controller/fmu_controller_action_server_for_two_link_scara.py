import math
import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
import fmpy
import pandas as pd
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from fmu_controller_interfaces.action import JMove

JOINT_STATE_TOPIC = (
    '/world/TwoLinkSCARARobotArm_world/model/TwoLinkSCARARobotArm_model/joint_state'
)
CMD_FORCE_J1_TOPIC = '/model/TwoLinkSCARARobotArm_model/joint/joint1/cmd_force'
CMD_FORCE_J2_TOPIC = '/model/TwoLinkSCARARobotArm_model/joint/joint2/cmd_force'

STATE_INPUT_VARS = ('teta1', 'teta2', 'teta1_des', 'teta2_des', 'teta1_d', 'teta2_d')
PARAM_INPUT_DEFAULTS = {
    'p1': 0.75,      # m1
    'p2': 0.75,      # m2
    'p3': 0.5,       # L1
    'p4': 0.5,       # L2
    'p5': 0.25,      # Lc1
    'p6': 0.25,      # Lc2
    'p7': 0.062604,  # I1
    'p8': 0.062604,  # I2
    'kv11': 4.0,
    'kv12': 0.0,
    'kv21': 0.0,
    'kv22': 4.0,
    'kp11': 11.0,
    'kp12': 0.0,
    'kp21': 0.0,
    'kp22': 11.0,
}
OUTPUT_VARS = ('tau1', 'tau2')


class FMUControllerActionServer(Node):
    def __init__(self):
        super().__init__('fmu_controller_action_server')

        # --- Genel Parametreler ---
        self.declare_parameter('fmu_name', 'TwoLink_Controller.fmu')
        self.declare_parameter('dt', 0.001)
        self.declare_parameter('joint1_name', 'joint1')
        self.declare_parameter('joint2_name', 'joint2')
        self.declare_parameter('position_tolerance', 0.01)   # rad (~0.57°)
        self.declare_parameter('velocity_tolerance', 0.05)   # rad/s
        self.declare_parameter('settle_time', 0.5)           # s
        self.declare_parameter('timeout', 30.0)              # s
        self.declare_parameter('feedback_rate', 20.0)        # Hz

        # --- FMU Kontrolcü Parametreleri ---
        self.fmu_param_values = {}
        for name, default_val in PARAM_INPUT_DEFAULTS.items():
            self.declare_parameter(name, default_val)
            self.fmu_param_values[name] = float(self.get_parameter(name).value)

        fmu_name = self.get_parameter('fmu_name').value
        self.dt = float(self.get_parameter('dt').value)
        self.joint1_name = self.get_parameter('joint1_name').value
        self.joint2_name = self.get_parameter('joint2_name').value
        self.pos_tol = float(self.get_parameter('position_tolerance').value)
        self.vel_tol = float(self.get_parameter('velocity_tolerance').value)
        self.settle_time = float(self.get_parameter('settle_time').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.feedback_rate = float(self.get_parameter('feedback_rate').value)

        # Durum (callback'ler arası paylaşılan)
        self.lock = threading.Lock()
        self.t = 0.0
        self.target_teta1 = 0.0
        self.target_teta2 = 0.0
        self.active = False
        self.goal_in_progress = False
        self.current_teta1 = float('nan')
        self.current_teta2 = float('nan')
        self.current_teta1_d = 0.0
        self.current_teta2_d = 0.0
        self.prev_teta1 = None
        self.prev_teta2 = None
        self.prev_stamp_sec = None
        self.results = []

        # FMU Hazırlığı
        try:
            package_share_dir = get_package_share_directory('fmu_controller')
            fmu_filename = os.path.join(package_share_dir, fmu_name)
            if not os.path.exists(fmu_filename):
                raise FileNotFoundError(f'Share klasöründe bulunamadı: {fmu_filename}')
        except Exception:
            script_dir = os.path.dirname(os.path.abspath(__file__))
            fmu_filename = os.path.join(script_dir, fmu_name)

        self.get_logger().info(f'FMU yükleniyor: {fmu_filename}')
        if not os.path.exists(fmu_filename):
            self.get_logger().error(f'FMU DOSYASI BULUNAMADI! Aranan yol: {fmu_filename}')
            raise FileNotFoundError(f'FMU dosyası yok: {fmu_filename}')

        self.unzip_dir = fmpy.extract(fmu_filename)
        model_description = fmpy.read_model_description(self.unzip_dir)
        self.v_refs = {v.name: v.valueReference for v in model_description.modelVariables}

        self.param_names = tuple(PARAM_INPUT_DEFAULTS.keys())
        missing = [
            name for name in (*STATE_INPUT_VARS, *self.param_names, *OUTPUT_VARS)
            if name not in self.v_refs
        ]
        if missing:
            raise KeyError(f'FMU içinde beklenen değişkenler bulunamadı: {missing}')

        self.state_in_refs = [self.v_refs[name] for name in STATE_INPUT_VARS]
        self.param_in_refs = {name: self.v_refs[name] for name in self.param_names}
        self.out_refs = [self.v_refs[name] for name in OUTPUT_VARS]

        self.fmu_instance = fmpy.instantiate_fmu(
            self.unzip_dir, model_description, 'CoSimulation'
        )
        self._init_fmu()

        # Çalışma anında (runtime) parametre değişimini yakalamak için callback
        self.add_on_set_parameters_callback(self._on_parameter_change)

        # İletişim
        self.cb_group = ReentrantCallbackGroup()

        self.subscription = self.create_subscription(
            JointState,
            JOINT_STATE_TOPIC,
            self.joint_state_callback,
            1,
            callback_group=self.cb_group,
        )
        self.pub_joint1 = self.create_publisher(Float64, CMD_FORCE_J1_TOPIC, 10)
        self.pub_joint2 = self.create_publisher(Float64, CMD_FORCE_J2_TOPIC, 10)

        self._action_server = ActionServer(
            self,
            JMove,
            'jmove',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )

        self.get_logger().info("FMU Action Server hazır: 'move_to_position'")

    #  FMU
    def _init_fmu(self):
        self.fmu_instance.setupExperiment(startTime=0.0)
        self.fmu_instance.enterInitializationMode()
        # Güncel parametre değerlerini her init/reset işleminde FMU'ya aktar
        self.fmu_instance.setReal(
            list(self.param_in_refs.values()),
            [self.fmu_param_values[name] for name in self.param_names],
        )
        self.fmu_instance.exitInitializationMode()

    def _reset_fmu(self):
        self.fmu_instance.reset()
        self._init_fmu()
        self.t = 0.0

    def _on_parameter_change(self, params):
        updated_refs = []
        updated_vals = []

        with self.lock:
            for param in params:
                name = param.name
                if name in self.param_in_refs:
                    val = float(param.value)
                    self.fmu_param_values[name] = val
                    updated_refs.append(self.param_in_refs[name])
                    updated_vals.append(val)
                    self.get_logger().info(f'FMU parametresi güncellendi: {name} = {val}')

            if updated_refs:
                self.fmu_instance.setReal(updated_refs, updated_vals)

        return SetParametersResult(successful=True)

    @staticmethod
    def _extract_stamp_sec(msg):
        t_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return t_sec if t_sec > 0.0 else None

    def _get_velocities_locked(self, msg, idx1, idx2, teta1, teta2):
        stamp_sec = self._extract_stamp_sec(msg)
        if len(msg.velocity) > max(idx1, idx2):
            self.prev_teta1 = teta1
            self.prev_teta2 = teta2
            self.prev_stamp_sec = stamp_sec
            return float(msg.velocity[idx1]), float(msg.velocity[idx2])

        if self.prev_teta1 is None or self.prev_teta2 is None:
            vel1, vel2 = 0.0, 0.0
        else:
            dt_meas = (
                stamp_sec - self.prev_stamp_sec
                if stamp_sec is not None and self.prev_stamp_sec is not None
                else self.dt
            )
            if dt_meas > 1e-6:
                vel1 = (teta1 - self.prev_teta1) / dt_meas
                vel2 = (teta2 - self.prev_teta2) / dt_meas
            else:
                vel1, vel2 = 0.0, 0.0

        self.prev_teta1 = teta1
        self.prev_teta2 = teta2
        self.prev_stamp_sec = stamp_sec
        return vel1, vel2

    #  Kontrol döngüsü
    def joint_state_callback(self, msg):
        start_time = time.perf_counter()

        try:
            idx1 = msg.name.index(self.joint1_name)
            idx2 = msg.name.index(self.joint2_name)
        except ValueError:
            return

        if len(msg.position) <= max(idx1, idx2):
            return

        teta1 = float(msg.position[idx1])
        teta2 = float(msg.position[idx2])

        with self.lock:
            teta1_d, teta2_d = self._get_velocities_locked(msg, idx1, idx2, teta1, teta2)
            self.current_teta1 = teta1
            self.current_teta2 = teta2
            self.current_teta1_d = teta1_d
            self.current_teta2_d = teta2_d

            if not self.active:
                return

            self.fmu_instance.setReal(
                self.state_in_refs,
                [teta1, teta2, self.target_teta1, self.target_teta2, teta1_d, teta2_d],
            )
            self.fmu_instance.doStep(
                currentCommunicationPoint=self.t,
                communicationStepSize=self.dt,
            )
            tau1, tau2 = self.fmu_instance.getReal(self.out_refs)
            tau1 = float(tau1)
            tau2 = float(tau2)

            self.pub_joint1.publish(Float64(data=tau1))
            self.pub_joint2.publish(Float64(data=tau2))

            self.results.append([
                self.t, tau1, tau2,
                teta1, teta2, teta1_d, teta2_d,
                self.target_teta1, self.target_teta2,
            ])
            self.t += self.dt

        duration = time.perf_counter() - start_time
        if duration > self.dt:
            self.get_logger().warning(f'Gecikme: {duration:.4f}s > {self.dt}s')

    def _stop_control(self):
        with self.lock:
            self.active = False
            self.goal_in_progress = False
        if rclpy.ok():
            self.pub_joint1.publish(Float64(data=0.0))
            self.pub_joint2.publish(Float64(data=0.0))

    #  Action callbacks
    def goal_callback(self, goal_request):
        with self.lock:
            if self.goal_in_progress or self.active:
                self.get_logger().warning('Zaten aktif bir hedef var, yeni hedef reddedildi.')
                return GoalResponse.REJECT
            self.goal_in_progress = True

        self.get_logger().info(
            f'Hedef alındı -> teta1: {goal_request.target_teta1:.4f} rad '
            f'({math.degrees(goal_request.target_teta1):.1f}°), '
            f'teta2: {goal_request.target_teta2:.4f} rad '
            f'({math.degrees(goal_request.target_teta2):.1f}°)'
        )
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('İptal isteği alındı.')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        target1 = float(goal_handle.request.target_teta1)
        target2 = float(goal_handle.request.target_teta2)
        feedback = JMove.Feedback()
        result = JMove.Result()

        try:
            with self.lock:
                self._reset_fmu()
                self.target_teta1 = target1
                self.target_teta2 = target2
                self.active = True
        except Exception as exc:
            self._stop_control()
            self.get_logger().error(f'FMU sıfırlama hatası: {exc}')
            result.final_teta1 = 0.0
            result.final_teta2 = 0.0
            result.success = False
            goal_handle.abort()
            return result

        period = 1.0 / self.feedback_rate
        t_start = time.monotonic()
        settle_start = None

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self._stop_control()
                goal_handle.canceled()
                with self.lock:
                    result.final_teta1 = (
                        float(self.current_teta1) if not math.isnan(self.current_teta1) else 0.0
                    )
                    result.final_teta2 = (
                        float(self.current_teta2) if not math.isnan(self.current_teta2) else 0.0
                    )
                result.success = False
                self.get_logger().info('Hedef iptal edildi.')
                return result

            with self.lock:
                t1 = self.current_teta1
                t2 = self.current_teta2
                v1 = self.current_teta1_d
                v2 = self.current_teta2_d

            if not math.isnan(t1) and not math.isnan(t2):
                err1 = target1 - t1
                err2 = target2 - t2
                feedback.error_teta1 = float(err1)
                feedback.error_teta2 = float(err2)
                goal_handle.publish_feedback(feedback)

                in_pos_tol = abs(err1) < self.pos_tol and abs(err2) < self.pos_tol
                in_vel_tol = abs(v1) < self.vel_tol and abs(v2) < self.vel_tol

                if in_pos_tol and in_vel_tol:
                    if settle_start is None:
                        settle_start = time.monotonic()
                    elif time.monotonic() - settle_start >= self.settle_time:
                        self._stop_control()
                        result.final_teta1 = float(t1)
                        result.final_teta2 = float(t2)
                        result.success = True
                        goal_handle.succeed()
                        self.get_logger().info(
                            f'Hedefe ulaşıldı -> teta1: {t1:.4f} rad ({math.degrees(t1):.1f}°), '
                            f'teta2: {t2:.4f} rad ({math.degrees(t2):.1f}°)'
                        )
                        return result
                else:
                    settle_start = None

            if time.monotonic() - t_start > self.timeout:
                self._stop_control()
                result.final_teta1 = float(t1) if not math.isnan(t1) else 0.0
                result.final_teta2 = float(t2) if not math.isnan(t2) else 0.0
                result.success = False
                goal_handle.abort()
                self.get_logger().error('Zaman aşımı, hedef iptal edildi (abort).')
                return result

            time.sleep(period)

        self._stop_control()
        with self.lock:
            result.final_teta1 = (
                float(self.current_teta1) if not math.isnan(self.current_teta1) else 0.0
            )
            result.final_teta2 = (
                float(self.current_teta2) if not math.isnan(self.current_teta2) else 0.0
            )
        result.success = False
        goal_handle.abort()
        return result

    # ------------------------------------------------------------------ Kapanış
    def save_data(self):
        if self.results:
            df = pd.DataFrame(
                self.results,
                columns=[
                    'Zaman', 'Tau1', 'Tau2',
                    'Teta1', 'Teta2', 'Teta1_d', 'Teta2_d',
                    'Teta1_des', 'Teta2_des',
                ],
            )
            df.to_csv('FMU_ROSnode_data.csv', index=False)
            self.get_logger().info("Veriler 'FMU_ROSnode_data.csv' dosyasına kaydedildi.")

        self.fmu_instance.terminate()
        self.fmu_instance.freeInstance()
        fmpy.util.cleanup(self.unzip_dir)


def main(args=None):
    rclpy.init(args=args)
    node = FMUControllerActionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info('Durduruluyor...')
        node._stop_control()
    finally:
        node.save_data()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()