import os
import time

from ament_index_python.packages import get_package_share_directory
import fmpy
from geometry_msgs.msg import PointStamped
import pandas as pd
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_STATE_TOPIC = (
    '/world/TwoLinkSCARARobotArm_world/model/TwoLinkSCARARobotArm_model/joint_state'
)
STATE_INPUT_VARS = ('teta1', 'teta2')
PARAM_INPUT_DEFAULTS = {
    'p3': 0.5,  # L1
    'p4': 0.5,  # L2
}
OUTPUT_VARS = ('X', 'Y')


class FMUKinematicsNode(Node):
    def __init__(self):
        super().__init__('fmu_kinematics_node')

        # --- Genel Parametreler ---
        self.declare_parameter('fmu_name', 'TwoLink_Kinematics.fmu')
        self.declare_parameter('dt', 0.001)
        self.declare_parameter('joint1_name', 'joint1')
        self.declare_parameter('joint2_name', 'joint2')
        self.declare_parameter('output_topic', '/end_effector_position')
        self.declare_parameter('frame_id', 'world')
        self.declare_parameter('save_csv', True)
        self.declare_parameter('csv_filename', 'FMU_Kinematics_data.csv')

        # --- FMU Parametreleri ---
        self.fmu_param_values = {}
        for name, default_val in PARAM_INPUT_DEFAULTS.items():
            self.declare_parameter(name, default_val)
            self.fmu_param_values[name] = float(self.get_parameter(name).value)

        fmu_name = self.get_parameter('fmu_name').value
        self.dt = float(self.get_parameter('dt').value)
        self.joint1_name = self.get_parameter('joint1_name').value
        self.joint2_name = self.get_parameter('joint2_name').value
        output_topic = self.get_parameter('output_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.save_csv = bool(self.get_parameter('save_csv').value)
        self.csv_filename = self.get_parameter('csv_filename').value

        self.t = 0.0
        self.results = []
        self.unzip_dir = None
        self.fmu_instance = None

        # --- FMU Hazırlığı ---
        try:
            package_share_dir = get_package_share_directory('fmu_kinematics')
            fmu_filename = os.path.join(package_share_dir, fmu_name)
            if not os.path.exists(fmu_filename):
                raise FileNotFoundError(f'Share klasöründe bulunamadı: {fmu_filename}')
        except Exception:
            script_dir = os.path.dirname(os.path.abspath(__file__))
            fmu_filename = os.path.join(script_dir, fmu_name)

        self.get_logger().info(f'Kinematik FMU yükleniyor: {fmu_filename}')
        if not os.path.exists(fmu_filename):
            self.get_logger().error(f'FMU DOSYASI BULUNAMADI! Aranan yol: {fmu_filename}')
            raise FileNotFoundError(f'FMU dosyası yok: {fmu_filename}')

        try:
            self.unzip_dir = fmpy.extract(fmu_filename)
            model_description = fmpy.read_model_description(self.unzip_dir)
            v_refs = {v.name: v.valueReference for v in model_description.modelVariables}

            param_names = tuple(PARAM_INPUT_DEFAULTS.keys())
            missing = [
                name for name in (*STATE_INPUT_VARS, *param_names, *OUTPUT_VARS)
                if name not in v_refs
            ]
            if missing:
                raise KeyError(f'FMU içinde beklenen değişkenler bulunamadı: {missing}')

            self.state_in_refs = [v_refs[name] for name in STATE_INPUT_VARS]
            self.param_in_refs = {name: v_refs[name] for name in param_names}
            self.out_refs = [v_refs[name] for name in OUTPUT_VARS]

            self.fmu_instance = fmpy.instantiate_fmu(
                self.unzip_dir, model_description, 'CoSimulation'
            )
            self.fmu_instance.setupExperiment(startTime=0.0)
            self.fmu_instance.enterInitializationMode()
            # İlk parametre değerlerini (p3, p4) FMU'ya yaz
            self.fmu_instance.setReal(
                list(self.param_in_refs.values()),
                [self.fmu_param_values[name] for name in param_names],
            )
            self.fmu_instance.exitInitializationMode()
        except Exception:
            self._cleanup_fmu()
            raise

        # Çalışma anında (runtime) parametre değişimini yakalamak için callback
        self.add_on_set_parameters_callback(self._on_parameter_change)

        # --- İletişim ---
        self.subscription = self.create_subscription(
            JointState,
            JOINT_STATE_TOPIC,
            self.joint_state_callback,
            1,
        )
        self.publisher = self.create_publisher(PointStamped, output_topic, 10)

        self.get_logger().info(
            f"FMU Kinematics düğümü başlatıldı. Dinlenen eklemler: '{self.joint1_name}', "
            f"'{self.joint2_name}' | L1(p3)={self.fmu_param_values['p3']}, "
            f"L2(p4)={self.fmu_param_values['p4']} | Yayın topic'i: '{output_topic}'"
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

        if updated_refs:
            self.fmu_instance.setReal(updated_refs, updated_vals)

        return SetParametersResult(successful=True)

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

        self.fmu_instance.setReal(self.state_in_refs, [teta1, teta2])
        self.fmu_instance.doStep(
            currentCommunicationPoint=self.t,
            communicationStepSize=self.dt,
        )
        x_pos, y_pos = self.fmu_instance.getReal(self.out_refs)
        x_pos = float(x_pos)
        y_pos = float(y_pos)

        out_msg = PointStamped()
        if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
            out_msg.header.stamp = self.get_clock().now().to_msg()
        else:
            out_msg.header.stamp = msg.header.stamp
        out_msg.header.frame_id = self.frame_id
        out_msg.point.x = x_pos
        out_msg.point.y = y_pos
        out_msg.point.z = 0.0
        self.publisher.publish(out_msg)

    #    self.get_logger().info(
    #        f'teta1={teta1:.3f} rad, teta2={teta2:.3f} rad -> X={x_pos:.4f} m, Y={y_pos:.4f} m',
    #        throttle_duration_sec=0.5,
    #    )

        if self.save_csv:
            self.results.append([self.t, teta1, teta2, x_pos, y_pos])

        self.t += self.dt

        duration = time.perf_counter() - start_time
        if duration > self.dt:
            self.get_logger().warning(f'Gecikme: {duration:.4f}s > {self.dt}s')

    def _cleanup_fmu(self):
        if self.fmu_instance is not None:
            self.fmu_instance.terminate()
            self.fmu_instance.freeInstance()
            self.fmu_instance = None
        if self.unzip_dir is not None:
            fmpy.util.cleanup(self.unzip_dir)
            self.unzip_dir = None

    def save_data(self):
        if self.save_csv and self.results:
            df = pd.DataFrame(
                self.results,
                columns=['Zaman', 'Teta1', 'Teta2', 'X', 'Y'],
            )
            df.to_csv(self.csv_filename, index=False)
            self.get_logger().info(
                f"Kinematik verileri '{self.csv_filename}' dosyasına kaydedildi."
            )
        self._cleanup_fmu()


def main(args=None):
    rclpy.init(args=args)
    node = FMUKinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Durduruluyor...')
    finally:
        node.save_data()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()