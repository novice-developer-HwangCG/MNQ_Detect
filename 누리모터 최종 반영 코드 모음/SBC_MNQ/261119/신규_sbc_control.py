#!/usr/bin/python3
import time
import serial
import math
import rclpy

from rclpy.node import Node
from std_msgs.msg import Int32, Int32MultiArray, String, Float32, Float32MultiArray
from serial.serialutil import SerialException

class MNQController(Node):
    def __init__(self):
        super().__init__('mnq_control')

        # ------------------ Pico UART1 연결용 ------------------
        self.mnq_ser = serial.Serial(
            port="/dev/ttyMNQ",
            baudrate=115200,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.01
        )
        self.mnq_ser.reset_input_buffer()
        # self.current_time = self.get_clock().now()

        # ------------------ GUI → ROS2 수신 / Pico 송신 데이터 14바이트 (시작 0xFF 포함 총 9바이트) ------------------

        """
        topic name 
        mnq_settings → float Mutiarray로 들어옴
        mnq_scenario → string으로 들어옴    # 추 후 구현
        flinch → 마네킹 움찔    # 추 후 구현
        mnq_manual → 0 = 자동, 1 = 수동 UP, 2 = 수동 DOWN
        mnq_rst → 0 = None, 1 = zero move     // 현재 각도 읽고 UP상태 각도로 이동 (사용자가 육안으로 보았을 때 up상태에서 MNQ가 기울어 질 시)

        Receive_Data[0] → delay time 초기 값 0.5 [gui → sbc topic은 실수, sbc → pico data는 정수] 값 제한 없이 받고 최대 최소만 설정, 최소 0.1 ~ 최대 3.0 예) 0.0가 들어와도 0.1초로 제한, 10.0초가 들어와도 3.0초로 제한
        Receive_Data[1] → fall time 초기 값 1.0 [gui → sbc topic은 실수, sbc → pico data는 정수] 값 제한 없이 받고 최대 최소만 설정, 최소 0.8초 ~ 최대 1.2초, 예) 0.5가 들어와도 0.8초로 제한, 3.0초가 들어와도 1.2초로 제한
        Receive_Data[2] → angle set 0.0 ~ 90.0 초기 값 80.0, 0.0 = 모터 움직임 없이 감지만, 5.0 ~ 80.0 = UP 기준 DOWN 이동각, 81.0 ~ 90.0 = 80이상은 80으로 통일[gui → sbc topic은 실수, sbc → pico data는 정수]
        Receive_Data[3] → detect mode 0 = None, 1 = P1+P2 조합 감지, 2 = P2 단독 5ms 감지
        Receive_Data[4] → critical_set → 0 ~ 9
        Receive_Data[5] → non_cri_set → 0 ~ 9
        
        """

        # ------------------ subscription ------------------
        self.create_subscription(Int32, 'mnq_manual', self.mnq_manual_callback, 10) 
        self.create_subscription(Float32MultiArray, 'mnq_settings', self.mnq_settings_callback, 10)
        self.create_subscription(Int32, 'mnq_rst', self.mnq_zero_rst_callback, 10)


        # ------------------ publisher ------------------
        self.shot_signal_pub = self.create_publisher(Int32, 'shot_signal', 10)
        self.angle_pub = self.create_publisher(Float32, 'angle', 10)

        # mnq_settings list 순서 : delay time, fall time, angle set, detect mode, cri, non cri
        self.data = bytearray(8)

        self.motor_ctrl = 0
        self.cri_set = 1
        self.non_cri_set = 1

        self.mnq_rst = 0 # 그대로
        self.mnq_mode = 0   # 0=None, 1=P1+P2, 2=P2 only

        self.pre_angle = 0.0
        self.pre_shot_sig = 0

        self.delay_set = 0.5 # 초, def
        self.fall_set = 1.0 # 초, def
        self.angle_set = 80 # 각도, def

        self.anlge_set_min = 5  # 5이하의 값은 모두 5로 통일하여 보내기 (단, 0은 제외 0의 값은 모터 움직임 없이 감지만)
        self.angle_set_max = 80 # 80 이상의 값은 모두 80으로 제한하여 보내기
        self.delay_set_min = 0.1
        self.delay_set_max = 3.0
        self.fall_set_min = 0.8
        self.fall_set_max = 1.2
        self.ticks_ps = 10  # UART 1 count = 0.1 second
    
    """ ----------------- PUB&SUB ---------------- """    
    def mnq_manual_callback(self, msg: Int32):
        if msg.data in (0, 1, 2):
            self.motor_ctrl = int(msg.data)

    def mnq_settings_callback(self, msg: Float32MultiArray):
        if len(msg.data) != 6:
            self.get_logger().warning("mnq_settings: Need 6 data")
            return

        delay, fall, angle, mode, cri, non_cri = msg.data

        if not all(math.isfinite(v) for v in msg.data):
            self.get_logger().warning("mnq_settings: Worng Number")
            return

        if mode not in (0.0, 1.0, 2.0):
            self.get_logger().warning("mnq_settings: Worng Detect Mode")
            return

        # GUI 설정값 제한
        self.delay_set = max(self.delay_set_min, min(self.delay_set_max, delay))
        self.fall_set = max(self.fall_set_min, min(self.fall_set_max, fall))

        # Angle: 0은 감지만, 1~4는 5로 보정, 최대 80
        self.angle_set = 0 if angle <= 0 else int(max(5, min(80, round(angle))))

        self.mnq_mode = int(mode)
        self.cri_set = int(max(0, min(9, cri)))
        self.non_cri_set = int(max(0, min(9, non_cri)))

    def mnq_zero_rst_callback(self, msg: Int32):
        if msg.data in (0, 1):
            self.mnq_rst = int(msg.data)

    def uart_tx(self):
        data = self.data

        data[0] = self.motor_ctrl 
        data[1] = self.mnq_mode
        data[2] = int(round(self.delay_set * self.ticks_ps))
        data[3] = int(round(self.fall_set * self.ticks_ps))
        data[4] = self.angle_set
        data[5] = self.cri_set
        data[6] = self.non_cri_set
        data[7] = self.mnq_rst

        frame = bytes([0xFF]) + bytes(self.data)

        try:
            if self.mnq_ser.write(frame) == len(frame):
                self.mnq_rst = 0
        except serial.SerialException as e:
            self.get_logger().error(f"MNQ UART TX error: {e}")

    def uart_rx(self):
        if self.mnq_ser.in_waiting > 0:
            try:
                line = self.mnq_ser.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    return
                
                #print(line)
                shot, angle, cur_a = line.split(',')
                shot = int(shot)
                msg = Int32()
                msg.data = shot

                angle = float(angle)
                angle_msg = Float32()
                angle_msg.data = angle

                # publisher는 하지 않음
                cur_a = float(cur_a)
                cur_a_msg = Float32()
                cur_a_msg.data = cur_a

                if shot != self.pre_shot_sig:
                    #print(f"shot: {shot}")
                    self.shot_signal_pub.publish(msg)
                    #self.hit_log_pub.publish(hit_log_msg)
                    self.pre_shot_sig = shot

                if angle != self.pre_angle:
                    self.angle_pub.publish(angle_msg)
                    self.pre_angle = angle

            except SerialException as e:
                print(f"MNQ recv error: {e}")
            except ValueError:
                print(f"MNQ parse error: {line}")
        else:
            #print("MNQ Cant READ")
            pass

    """ ------------------ MAIN ----------------- """
    def run_loop(self):
        self.get_logger().info("Start MNQ control")
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            self.uart_tx()
            self.uart_rx()

            time.sleep(0.01)

def main():
    rclpy.init()
    mc = MNQController()
    try:
        mc.run_loop()
    except KeyboardInterrupt:
        try:
            mc.mnq_ser.write(bytes([0xFF, 0, 0, 5, 10, 0, 1, 1, 0]))
            mc.mnq_ser.flush()
        except (SerialException, OSError) as e:
            mc.get_logger().error(f"MNQ exit TX error: {e}")
    finally:
        try:
            if mc.mnq_ser.is_open:
                mc.mnq_ser.close()
        except Exception:
            pass

        mc.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()