#!/usr/bin/python3
import time
import serial
import math
import rclpy

from rclpy.node import Node
from std_msgs.msg import Int32, Int32MultiArray, String, Float32, UInt32MultiArray, Float32MultiArray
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
        self.current_time = self.get_clock().now()

        # ------------------ GUI → ROS2 수신 / Pico 송신 데이터 14바이트 (시작 0xFF 포함 총 15바이트) ------------------
        """
        # Receive_Data[0] motor_enable, 0 = 제어 off, 1 = on    // 코드 실행 시 자동으로 1 보내기
        # Receive_Data[1] motor_ctrl, 0 = 자동, 1 = 수동 UP, 2 = 수동 DOWN
        # Receive_Data[2] ch1_set → 0 = 1 채널 on, 1 = 1 채널 off
        # Receive_Data[3] ch2_set → 0 = 2 채널 on, 1 = 2 채널 off
        # Receive_Data[4] ch3_set → 0 = 3 채널 on, 1 = 3 채널 off
        # Receive_Data[5] gain_pwm → 0 ~ 254 = 신호 민감도
        # Receive_Data[6] critical_set → 0 ~ 9
        # Receive_Data[7] non_cri_set → 0 ~ 9
        # Receive_Data[8] mnq_rst → 0 = None, 1 = zero move     // 현재 각도 읽고 UP상태 각도로 이동 (up상태에서 MNQ가 기울어 질 시)
        # Receive_Data[9] stop_cmd → 0 = None, 1 = 모터 Stop
        # Receive_Data[10] mnq_mode → 0 = P1+P2 조합 감지, 1 = P2 단독 5ms 감지
        # Receive_Data[11] angle_set → 시작값 80. UI 0 = 감지 전용, 5~79 = UP 기준 DOWN 이동각, 80~90 = 시제 기본 FULL 코드 80
        # Receive_Data[12] delay_set → 0.1 ~ 3.0 = 1 ~ 30 [gui → sbc topic은 실수, sbc → pico data는 정수]
        # Receive_Data[13] fall_set → 0.1 ~ 10.0 = 1 ~ 100 [gui → sbc topic은 실수, sbc → pico data는 정수]
        # delay_set과 fall_set은 Float32(초)로 받고 UART에는 0.1초 단위 정수로 보냄
        """

        # 제어, 자동, ch1 on, ch2 on, ch3 on, gain, cri, non_cri, rst, stop, detect mode, angle_set, delay_set, fall_set
        self.data = bytearray([1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 80, 0, 0])
        self.pre_shot_sig = None

        # ------------------ subscription 추가 ------------------
        # self.create_subscription(Int32, 'stop', self.stopper_callback, 10)

        self.create_subscription(Int32, 'mnq_manual', self.mnq_manual_callback, 10)
        self.create_subscription(Int32MultiArray, 'ban_channel', self.ban_channel_callback, 10)
        self.create_subscription(Int32MultiArray, 'hit_scenario', self.hit_scenario_callback, 10)
        self.create_subscription(Int32, 'gain_pwm', self.gain_pwm_set_callback, 10)
        self.create_subscription(Int32, 'mnq_rst', self.mnq_zero_rst_callback, 10)
        self.create_subscription(Int32, 'mnq_stop', self.mnq_stop_callback, 10)
        self.create_subscription(Int32, 'mnq_mode', self.mnq_mode_callback, 10)

        self.create_subscription(Float32MultiArray, 'mnq_settings', self.mnq_settings_callback, 10)
        
        # self.create_subscription(Int32, 'angle_set', self.angle_set_callback, 10)
        # self.create_subscription(Float32, 'delay_set', self.delay_set_callback, 10)
        # self.create_subscription(Float32, 'fall_set', self.fall_set_callback, 10)

        self.shot_signal_pub = self.create_publisher(Int32, 'shot_signal', 10)
        self.angle_pub = self.create_publisher(Float32, 'angle', 10)
        self.current_a_pub = self.create_publisher(Float32, 'cur_a', 10)

        # self.p1_trace_pub = self.create_publisher(UInt32MultiArray, 'p1_trace', 10)

        self.motor_ctrl = 0
        self.ban_channel = [0,0,0]
        self.hit_scenario = [0,0]

        self.body_shot_time = 0
        self.head_shot_time = 0
        self.body_topic = 0

        self.stop = False
        self.ch1_set = 0
        self.ch2_set = 0
        self.ch3_set = 0
        self.gain = 0

        self.mnq_rst = 0
        self.mnq_stop = 0
        self.mnq_mode = 0

        self.cri_set = 1
        self.non_cri_set = 1
        self.pre_angle = 0.0
        self.pre_cur_a = 0.0
        self.pre_shot_sig = None

        self.angle_set = 80
        self.delay_set = 0.5  # seconds; default 0.5
        self.fall_set = 1.0  # seconds; default 1.0

        self.delay_set_min = 0.1
        self.delay_set_max = 3.0
        self.fall_set_min = 0.1
        self.fall_set_max = 10.0
        self.ticks_ps = 10  # UART 1 count = 0.1 second

    """ ----------------- PUB&SUB ---------------- """
    # def stopper_callback(self, msg:Int32):
    #     if msg.data == 0:
    #         self.stop = True
    #     elif msg.data == 1:
    #         self.stop = False

    def mnq_manual_callback(self, msg: Int32):
        if msg.data in (0, 1, 2):
            self.motor_ctrl = int(msg.data)

    def ban_channel_callback(self, msg):
        # ui 기준 좌 = ch3, 중앙 = ch1, 우 = ch2
        self.ch1_set = msg.data[1]
        self.ch2_set = msg.data[2]
        self.ch3_set = msg.data[0]

    def hit_scenario_callback(self, msg):
        self.cri_set = msg.data[0]
        self.non_cri_set = msg.data[1]
        #print(f"cri_set: {self.cri_set}, non_cri_set: {self.non_cri_set}")

    def mnq_zero_rst_callback(self, msg: Int32):
        self.mnq_rst = int(msg.data)

    def gain_pwm_set_callback(self, msg: Int32):
        self.gain = int(msg.data)

    def mnq_stop_callback(self, msg: Int32):
        if msg.data == 0:
            self.mnq_stop = 0
        elif msg.data == 1:
            self.mnq_stop = 1

    def mnq_mode_callback(self, msg: Int32):
        if msg.data == 0:
            self.mnq_mode = 0
        elif msg.data == 1:
            self.mnq_mode = 1

    def mnq_settings_callback(self, msg: Float32):
        delay_set = msg.data[0]
        fall_set = msg.data[1]
        angle_set = msg.data[2]


        delay_ticks = int(round(delay_set * self.ticks_ps))
        fall_ticks = int(round(fall_set * self.ticks_ps))

        self.delay_set = max(0.1, min(3.0, delay_ticks / self.ticks_ps))
        self.fall_set = max(0.1, min(10.0, fall_ticks / self.ticks_ps))
        self.angle_set = 0 if angle_set <= 0 else int(max(5, min(80, round(angle_set))))

    # def angle_set_callback(self, msg: Int32):
    #     value = int(msg.data)
    #     # 범위 밖이면 직전 설정을 유지
    #     if value == 0 or 5 <= value <= 90:
    #         self.angle_set = min(value, self.angle_default_code)

    # def delay_set_callback(self, msg: Float32):
    #     # [delay] 초 단위 수신 / 0.1초 단위 반올림
    #     value = float(msg.data)
    #     if not math.isfinite(value) or not (value == 0.0 or self.delay_set_min <= value <= self.delay_set_max):
    #         #self.get_logger().warning('delay_set must be 0 (default) or 0.1..3.0 seconds; ignored')
    #         return
    #     ticks = int(round(value * self.ticks_ps))
    #     self.delay_set = ticks / self.ticks_ps

    # def fall_set_callback(self, msg: Float32):
    #     # [fall] 초 단위 수신 / 0.1초 단위 반올림
    #     value = float(msg.data)
    #     if not math.isfinite(value) or not (value == 0.0 or self.fall_set_min <= value <= self.fall_set_max):
    #         #self.get_logger().warning('fall_set must be 0 (default) or 0.1..10.0 seconds; ignored')
    #         return
    #     ticks = int(round(value * self.ticks_ps))
    #     self.fall_set = ticks / self.ticks_ps

    """ ----------- CONNECTION WITH UI PICO (UART1) ----------- """
    def uart_tx(self):
        data = self.data

        if self.stop is True:
            self.mnq_ser.write(bytes([0xFF, 1, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 0, 0, 0]))
        else:
            data[0] = 1
            data[1] = self.motor_ctrl
            data[2] = self.ch1_set
            data[3] = self.ch2_set
            data[4] = self.ch3_set
            data[5] = self.gain
            data[6] = self.cri_set
            data[7] = self.non_cri_set
            data[8] = self.mnq_rst
            data[9] = self.mnq_stop
            data[10] = self.mnq_mode
            data[11] = int(self.angle_set)
            data[12] = int(round(self.delay_set * self.ticks_ps))
            data[13] = int(round(self.fall_set * self.ticks_ps))
            #print(self.motor_ctrl)
            self.data = data
            frame = bytes([0xFF]) + bytes(self.data)
            self.mnq_ser.write(frame)
            self.mnq_rst = 0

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
                print(f"MCU2 recv error: {e}")
            except ValueError:
                print(f"MCU2 parse error: {line}")
        else:
            #print("MCU2 Cant READ")
            pass

    """ ------------------ MAIN ----------------- """
    def run_loop(self):
        self.get_logger().info("Start mcu2")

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
            mc.mnq_ser.write(bytes([0xFF, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0]))
        except Exception:
            pass
    finally:
        try:
            if mc.mnq_ser.is_open:
                mc.mnq_ser.close()
        except Exception:
            pass

        mc.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
