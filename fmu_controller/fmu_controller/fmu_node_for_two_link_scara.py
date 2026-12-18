import math
import os
import time

from ament_index_python.packages import get_package_share_directory
import fmpy
import pandas as pd
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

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


class FMUControllerNode(Node):
    def __init__(self):
        super().__init__('fmu_controller_node')

        # --- Genel Parametreler ---
        self.declare_parameter('fmu_name', 'TwoLink_Controller.fmu')
        self.declare_parameter('dt', 0.001)
        self.declare_parameter('target_teta1_deg', 30.0)
        self.declare_parameter('target_teta2_deg', 30.0)
        self.declare_parameter('joint1_name', 'joint1')
        self.declare_parameter('joint2_name', 'joint2')
        self.declare_parameter('manual_damping', 0.0)

        # --- FMU Kontrolcü Parametreleri ---
        self.fmu_param_values = {}
        for name, default_val in PARAM_INPUT_DEFAULTS.items():
            self.declare_parameter(name, default_val)
            self.fmu_param_values[name] = float(self.get_parameter(name).value)

        fmu_name = self.get_parameter('fmu_name').value
        self.dt = float(self.get_parameter('dt').value)
        self.target_teta1 = math.radians(float(self.get_parameter('target_teta1_deg').value))
        self.target_teta2 = math.radians(float(self.get_parameter('target_teta2_deg').value))
        self.joint1_name = self.get_parameter('joint1_name').value
        self.joint2_name = self.get_parameter('joint2_name').value
        self.manual_damping = float(self.get_parameter('manual_damping').value)

        self.t = 0.0
        self.prev_teta1 = None
        self.prev_teta2 = None
        self.prev_stamp_sec = None
        self.results = []

        # --- FMU Hazırlığı ---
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

        param_names = tuple(PARAM_INPUT_DEFAULTS.keys())
        missing = [
            name for name in (*STATE_INPUT_VARS, *param_names, *OUTPUT_VARS)
            if name not in self.v_refs
        ]
        if missing:
            raise KeyError(f'FMU içinde beklenen değişkenler bulunamadı: {missing}')

        self.state_in_refs = [self.v_refs[name] for name in STATE_INPUT_VARS]
        self.param_in_refs = {name: self.v_refs[name] for name in param_names}
        self.out_refs = [self.v_refs[name] for name in OUTPUT_VARS]

        self.fmu_instance = fmpy.instantiate_fmu(
            self.unzip_dir, model_description, 'CoSimulation'
        )
        self.fmu_instance.setupExperiment(startTime=0.0)
        self.fmu_instance.enterInitializationMode()
        # İlk parametre değerlerini initialization aşamasında FMU'ya yaz
        self.fmu_instance.setReal(
            list(self.param_in_refs.values()),
            [self.fmu_param_values[name] for name in param_names],
        )
        self.fmu_instance.exitInitializationMode()

        # Çalışma anında (runtime) parametre değişimini yakalamak için callback
        self.add_on_set_parameters_callback(self._on_parameter_change)

        # --- İletişim ---
        self.subscription = self.create_subscription(
            JointState,
            JOINT_STATE_TOPIC,
            self.joint_state_callback,
            1,
        )
        self.pub_joint1 = self.create_publisher(Float64, CMD_FORCE_J1_TOPIC, 10)
        self.pub_joint2 = self.create_publisher(Float64, CMD_FORCE_J2_TOPIC, 10)

        self.get_logger().info(
            f"FMU ROS 2 Controller başlatıldı. Dinlenen eklemler: '{self.joint1_name}', "
            f"'{self.joint2_name}' | Hedef: ({math.degrees(self.target_teta1):.1f}°, "
            f"{math.degrees(self.target_teta2):.1f}°)"
        )

    def _on_parameter_change(self, params):
        updated_refs = []
        updated_vals = []

        for param in params:
            name = param.name
            if name in self.param_in_refs:
                val = float(param.value)
                self.fmu_param_values[name] = val
                updated_refs.append(self.param_in_refs[name])
                updated_vals.append(val)
                self.get_logger().info(f'FMU parametresi güncellendi: {name} = {val}')
            elif name == 'target_teta1_deg':
                self.target_teta1 = math.radians(float(param.value))
                self.get_logger().info(f'Hedef teta1 güncellendi: {param.value}°')
            elif name == 'target_teta2_deg':
                self.target_teta2 = math.radians(float(param.value))
                self.get_logger().info(f'Hedef teta2 güncellendi: {param.value}°')
            elif name == 'manual_damping':
                self.manual_damping = float(param.value)
                self.get_logger().info(f'manual_damping güncellendi: {self.manual_damping}')

        if updated_refs:
            self.fmu_instance.setReal(updated_refs, updated_vals)

        return SetParametersResult(successful=True)

    @staticmethod
    def _extract_stamp_sec(msg):
        t_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return t_sec if t_sec > 0.0 else None

    def _get_velocities(self, msg, idx1, idx2, teta1, teta2):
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
        teta1_d, teta2_d = self._get_velocities(msg, idx1, idx2, teta1, teta2)

        self.fmu_instance.setReal(
            self.state_in_refs,
            [teta1, teta2, self.target_teta1, self.target_teta2, teta1_d, teta2_d],
        )
        self.fmu_instance.doStep(
            currentCommunicationPoint=self.t,
            communicationStepSize=self.dt,
        )
        tau1, tau2 = self.fmu_instance.getReal(self.out_refs)

        final_tau1 = float(tau1 - self.manual_damping * teta1_d)
        final_tau2 = float(tau2 - self.manual_damping * teta2_d)

        self.pub_joint1.publish(Float64(data=final_tau1))
        self.pub_joint2.publish(Float64(data=final_tau2))

        self.results.append([
            self.t, final_tau1, final_tau2,
            teta1, teta2, teta1_d, teta2_d,
            self.target_teta1, self.target_teta2,
        ])
        self.t += self.dt

        duration = time.perf_counter() - start_time
        if duration > self.dt:
            self.get_logger().warning(f'Gecikme: {duration:.4f}s > {self.dt}s')

    def publish_zero_torque(self):
        if rclpy.ok():
            self.pub_joint1.publish(Float64(data=0.0))
            self.pub_joint2.publish(Float64(data=0.0))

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
    node = FMUControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Durduruluyor...')
        node.publish_zero_torque()
    finally:
        node.save_data()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()