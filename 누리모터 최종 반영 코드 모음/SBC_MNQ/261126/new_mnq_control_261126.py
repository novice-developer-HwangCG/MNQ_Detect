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
        self.mnq_ser = None
        self.rx_buffer = bytearray()
        self.next_serial_retry = 0.0
        self.last_serial_error_log = -1e9
        self.serial_retry_sec = 1.0
        self.try_connect_serial()
        # self.current_time = self.get_clock().now()

        # ------------------ GUI → ROS2 수신 / Pico 송신 데이터 8바이트 (시작 0xFF 포함 총 9바이트) ------------------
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
        #self.create_subscription(String, 'mnq_scenario', self.mnq_scenario_callback, 10)


        # ------------------ publisher ------------------
        self.shot_signal_pub = self.create_publisher(Int32, 'shot_signal', 10)
        self.angle_pub = self.create_publisher(Float32, 'angle', 10)

        # mnq_settings list 순서 : delay time, fall time, angle set, detect mode, cri, non cri
        self.data = bytearray(8)

        self.motor_ctrl = 0
        self.cri_set = 1
        self.non_cri_set = 1

        self.mnq_rst = 0
        self.rst_tx_remaining = 0  # RST=1을 총 5프레임 송신
        self.rst_repeat_frames = 5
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

    def mnq_scenario_callback(self, msg:String):
        if msg.data == 'DEF-GO':
            # 기본 상태 맞으면 down으로 넘어감
        elif msg.data == 'DEF-STOP':
            # cri 값이 3일 때 1, 2 까지는 설정된 각도로 넘어가고, 3 부터 기본 down 각도 까지 내려가고 올라오지 않음 [수동으로 up 올리기 또는 'DEF-GO'를 받으면 up]
        elif msg.data == 'DEF-FLINCH':
            # 30도 각도로 살짝만 움찔하였다가 복귀

        else


    def mnq_zero_rst_callback(self, msg: Int32):
        if msg.data == 1:
            # UI가 곧바로 0을 보내도 요청을 유지하고, 송신 성공 5회 후 해제
            self.rst_tx_remaining = self.rst_repeat_frames
            self.mnq_rst = 1
        elif msg.data == 0 and self.rst_tx_remaining == 0:
            self.mnq_rst = 0

    # ------------------ UART 재연결/오류 처리 ------------------
    def log_serial_error(self, context, exc):
        now = time.monotonic()
        if now - self.last_serial_error_log >= 5.0:
            self.get_logger().warning(f"MNQ UART {context}: {exc}")
            self.last_serial_error_log = now

    def try_connect_serial(self):
        if self.mnq_ser is not None or time.monotonic() < self.next_serial_retry:
            return
        try:
            ser = serial.Serial(
                port="/dev/ttyMNQ",
                baudrate=115200,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.01,
                write_timeout=0.05,
            )
            ser.reset_input_buffer()
            self.mnq_ser = ser
            self.rx_buffer.clear()
            self.get_logger().info("MNQ UART connected")
        except (SerialException, OSError) as exc:
            self.next_serial_retry = time.monotonic() + self.serial_retry_sec
            self.log_serial_error("connect error", exc)

    def disconnect_serial(self, context, exc):
        self.log_serial_error(context, exc)
        if self.mnq_ser is not None:
            try:
                self.mnq_ser.close()
            except (SerialException, OSError):
                pass
        self.mnq_ser = None
        self.rx_buffer.clear()
        self.next_serial_retry = time.monotonic() + self.serial_retry_sec

    def uart_tx(self):
        if self.mnq_ser is None:
            return
        data = self.data

        data[0] = self.motor_ctrl
        data[1] = self.mnq_mode
        data[2] = int(round(self.delay_set * self.ticks_ps))
        data[3] = int(round(self.fall_set * self.ticks_ps))
        data[4] = self.angle_set
        data[5] = self.cri_set
        data[6] = self.non_cri_set
        data[7] = 1 if self.rst_tx_remaining > 0 else 0

        frame = bytes([0xFF]) + bytes(self.data)

        try:
            if self.mnq_ser.write(frame) == len(frame) and self.rst_tx_remaining > 0:
                self.rst_tx_remaining -= 1
                if self.rst_tx_remaining == 0:
                    self.mnq_rst = 0
        except (SerialException, OSError) as exc:
            self.disconnect_serial("TX error", exc)

    def uart_rx(self):
        if self.mnq_ser is None:
            return
        try:
            available = self.mnq_ser.in_waiting
            if available <= 0:
                return
            chunk = self.mnq_ser.read(min(available, 256))
            if not chunk:
                return
            self.rx_buffer.extend(chunk)
        except (SerialException, OSError) as exc:
            self.disconnect_serial("RX error", exc)
            return

        while True:
            newline = self.rx_buffer.find(b'\n')
            if newline < 0:
                break
            raw_line = bytes(self.rx_buffer[:newline])
            del self.rx_buffer[:newline + 1]
            if not raw_line or len(raw_line) > 128:
                continue

            try:
                line = raw_line.decode('ascii').strip()
                shot_text, angle_text, current_text = line.split(',')
                shot = int(shot_text)
                angle = float(angle_text)
                current_a = float(current_text)  # 형식 검증만 (기존과 같이 미발행)
                if not (math.isfinite(angle) and math.isfinite(current_a)):
                    raise ValueError("non-finite telemetry")
            except (UnicodeDecodeError, ValueError) as exc:
                self.get_logger().warning(f"MNQ parse error: {raw_line!r} ({exc})")
                continue

            if shot != self.pre_shot_sig:
                msg = Int32()
                msg.data = shot
                self.shot_signal_pub.publish(msg)
                self.pre_shot_sig = shot

            if angle != self.pre_angle:
                angle_msg = Float32()
                angle_msg.data = angle
                self.angle_pub.publish(angle_msg)
                self.pre_angle = angle

        # Pico 출력이 손상되거나 개행이 사라지면 버퍼가 무한히 쌓이지 않도록 제한
        if len(self.rx_buffer) > 256:
            self.rx_buffer.clear()
            self.get_logger().warning("MNQ RX buffer overflow: discard incomplete line")

    """ ------------------ MAIN ----------------- """
    def run_loop(self):
        self.get_logger().info("Start MNQ control")
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            self.try_connect_serial()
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
            if mc.mnq_ser is not None:
                mc.mnq_ser.write(bytes([0xFF, 0, 0, 5, 10, 0, 1, 1, 0]))
                mc.mnq_ser.flush()
        except (SerialException, OSError) as e:
            mc.get_logger().error(f"MNQ exit TX error: {e}")
    finally:
        try:
            if mc.mnq_ser is not None and mc.mnq_ser.is_open:
                mc.mnq_ser.close()
        except Exception:
            pass

        mc.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()