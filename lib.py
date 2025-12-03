from pymavlink import mavutil
from gz.transport13 import Node
from gz.msgs10.pose_pb2 import Pose

from pymavlink import mavutil
from pymavlink.mavutil import mavfile

import sys
import math
import time

class Target:
    def __init__(self, TARGET_TOPIC):
        self.gz_node = Node()
        self.latest_pose = None
        self.TARGET_TOPIC = TARGET_TOPIC
        self._subscribe()

    def pose_callback(self, msg) -> tuple[3]:
        """
        return latest_pose = (ned_x, ned_y, ned_z)
        """
        # Read position 
        pose = msg.position

        print(f"TARGET GOT MESSAGE********\n{msg}")
        
        # Gazebo (Z-up) -> ArduPilot NED (Z-down)
        self.latest_pose = (pose.x, pose.y, -pose.z)
        return self.latest_pose

    def _subscribe(self):
        if not self.gz_node.subscribe(Pose, self.TARGET_TOPIC, self.pose_callback):
            print(f"HATA: Gazebo {self.TARGET_TOPIC} konusuna abone olunamadı.")
            # Programın devam etmesini sağlamak için burada bir hata yönetimi ekleyebilirsiniz.
        else:
            print(f"Gazebo: {self.TARGET_TOPIC} konusuna başarıyla abone olundu.")


class Arducopter:
    def __init__(self, connection_string):
        self.master:mavfile = mavutil.mavlink_connection(connection_string)
        self.master.wait_heartbeat()
        print("Arducopter connected.")

        self.KP = 0.3
        self.MAX_VELOCITY = 60
        self.MAX_Z_VELOCITY = 5
        self.DEADBAND_DISTANCE_M = 1


    def arm(self):
        if self.master.motors_armed():
            print("Drone is already armed!")
            return
        
        # while not self._is_ready_to_arm():
        #     time.sleep(1)
        
        self.master.arducopter_arm()
        print("Waiting for the vehicle to arm")
        while True:
            if self._ack_arm_command(): break
            time.sleep(5)
            self.master.arducopter_arm()
        self.master.motors_armed_wait()
        print("Armed!")

    def request_all_parameters(self):
        master = self.master
        master.mav.param_request_list_send(
            master.target_system, master.target_component
        )
        while True:
            try:
                message = master.recv_match(type='PARAM_VALUE', blocking=True).to_dict()
                print(message)
                # print('name: %s\tvalue: %d' % (message['param_id'],
                #                             message['param_value']))
            except Exception as error:
                print(error)
                break
                # sys.exit(0)


    def disarm(self):
        self.master.arducopter_disarm()
        print("Waiting for the vehicle to disarm")
        self.master.motors_disarmed_wait()
        print("Disarmed!")

    def change_mode(self, mode):
        """mode_mapping_acm = {
            0 : 'STABILIZE',
            1 : 'ACRO',
            2 : 'ALT_HOLD',
            3 : 'AUTO',
            4 : 'GUIDED',
            5 : 'LOITER',
            6 : 'RTL',
            7 : 'CIRCLE',
            8 : 'POSITION',
            9 : 'LAND',
            10 : 'OF_LOITER',
            11 : 'DRIFT',
            13 : 'SPORT',
            14 : 'FLIP',
            15 : 'AUTOTUNE',
            16 : 'POSHOLD',
            17 : 'BRAKE',
            18 : 'THROW',
            19 : 'AVOID_ADSB',
            20 : 'GUIDED_NOGPS',
            21 : 'SMART_RTL',
            22 : 'FLOWHOLD',
            23 : 'FOLLOW',
            24 : 'ZIGZAG',
            25 : 'SYSTEMID',
            26 : 'AUTOROTATE',
            27 : 'AUTO_RTL',
        }
        """
        # Check if mode is available
        if mode not in self.master.mode_mapping():
            print('Unknown mode : {}'.format(mode))
            print('Try:', list(self.master.mode_mapping().keys()))
            # TODO: try error handling?
            sys.exit(1)

        mode_id = self.master.mode_mapping()[mode]
        self.master.set_mode(mode_id)

        while True:
            # Wait for ACK command
            # Would be good to add mechanism to avoid endlessly blocking
            # if the autopilot sends a NACK or never receives the message
            ack_msg = self.master.recv_match(type='COMMAND_ACK', blocking=True)
            ack_msg = ack_msg.to_dict()

            # Continue waiting if the acknowledged command is not `set_mode`
            if ack_msg['command'] != mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                continue

            # Print the ACK result !
            print(mavutil.mavlink.enums['MAV_RESULT'][ack_msg['result']].description)
            break


    def takeoff(self, target_alt_meters:float, e=3, logging=True):
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0, target_alt_meters)

        print("Takeoff command send")
        # TODO: Check if command succeeded
        while True:
            msg = self.master.recv_match(type="GLOBAL_POSITION_INT", blocking=True)
            if not msg:
                continue

            print(msg)
            altitude = msg.relative_alt/1000
            if logging: print(f"Altitude {altitude}")
            if math.fabs(altitude - target_alt_meters) < e:
                print("Takeoff done")
                break
            

    def _ack_arm_command(self):
        while True:
            ack_msg = self.master.recv_match(type='COMMAND_ACK', blocking=True)
            ack_msg = ack_msg.to_dict()
            print(ack_msg)
            # Continue waiting if the acknowledged command is not `arm`
            if ack_msg['command'] != mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                continue
            # Print the ACK result !
            # print(mavutil.mavlink.enums['MAV_RESULT'][ack_msg['result']].description)
            # success?
            return ack_msg['result'] == 0



    def _is_ready_to_arm(self, timeout=10):
        # Drone ID ARM Status mesaj tipi ID'si
        ODID_ARM_STATUS_TYPE = 12918 
        # MAV_ODID_ARM_STATUS_READY (1) değeri ARM'a izin verir.
        ODID_ARM_STATUS_READY = 1 
        
        # --- 1. Temel Sistem Kontrolü: GUIDED Moda Geçiş ---
        # print("Ön-ARM kontrolü: Modu GUIDED olarak ayarlama...")
        # try:
        #     # 'GUIDED' moduna geçişi dener
        #     self.change_mode('GUIDED') 
        #     print("GUIDED moda geçiş başarılı.")
        # except Exception as e:
        #     print(f"HATA: GUIDED moda geçilemedi. Temel sistem hatası olabilir. {e}")
        #     return False
            
        # --- 2. Remote ID (ODID) Durum Kontrolü ---
        print("Remote ID ARM statüsü bekleniyor...")
        
        start_time = time.time()
        odid_status_ok = False
        
        while time.time() - start_time < timeout: 
            
            # Birden fazla mesaj tipini dinle: ODID_ARM_STATUS ve STATUSTEXT (hata mesajlarını yakalamak için)
            msg = self.master.recv_match(type=[ODID_ARM_STATUS_TYPE, 'STATUSTEXT'], blocking=False)
            
            if msg:
                if msg.get_type() == 'STATUSTEXT':
                    # PreArm hatalarını yakala (örn: "PreArm: Compass variance")
                    text = msg.text.strip()
                    if text.startswith('PreArm:') and 'passed' not in text.lower() and 'ok' not in text.lower():
                        print(f"SİLAHLANMA ENGELLENDİ (STATUSTEXT): {text}")
                        return False
                
                elif msg.get_type() == ODID_ARM_STATUS_TYPE:
                    # OPEN_DRONE_ID_ARM_STATUS mesajı
                    
                    # status alanını kontrol et
                    if msg.status == ODID_ARM_STATUS_READY:
                        print("Remote ID Durumu: Silahlanmaya HAZIR (Status OK).")
                        odid_status_ok = True
                        break # Başarılı, döngüden çık
                    else:
                        # Hata varsa, hata metnini yazdır
                        error_text = msg.error.strip('\x00') # Null karakterlerini temizle
                        print(f"SİLAHLANMA ENGELLENDİ (Remote ID): {error_text} (Status: {msg.status})")
                        return False # Remote ID bir engelleyici ise hemen çık
            
            time.sleep(0.1)
            
        if not odid_status_ok:
            print(f"HATA: Remote ID durumu {timeout} saniye içinde alınamadı veya hazır değil.")
            return False
            
        print("Ön-ARM kontrolü tamamlandı: Sistem hazır.")
        return True
    

    def _send_velocity_command(self, master, vx, vy, vz, yaw_rate=0):
        self.master.mav.set_position_target_local_ned_send(
            0, # timestamp (0 is OK)
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, # NED (North, East, Down)
            0b0000111111000111, # type_mask (vx, vy, vz)
            0, 0, 0, # x, y, z Positions
            vx, vy, vz, # Target Speeds (NED)
            0, 0, 0, # Acc
            0, yaw_rate) # Yaw and Yaw Speed



    def follow(self, target:Target, altitude = -10, frequency=20):
        sleep_time = max(1/frequency, 0.001)

        while True:

            m_msg = self.master.recv_match(type='LOCAL_POSITION_NED', blocking=False)
            if m_msg and target.latest_pose is not None:
            
                current_pos = (m_msg.x, m_msg.y, m_msg.z)
                target_ned = (
                    target.latest_pose[1],  # Gazebo y -> NED x (North)
                    target.latest_pose[0],  # Gazebo x -> NED y (East)
                    target.latest_pose[2]   # Gazebo z -> NED z (Down)
                )
                # P Kontrolü için Hata Hesapla
                error_x = target_ned[0] - current_pos[0]
                error_y = target_ned[1] - current_pos[1]
                error_z = altitude - current_pos[2]

                #Deadband
                # Vertical Err
                horizontal_error = math.sqrt(error_x**2 + error_y**2)
                if horizontal_error < self.DEADBAND_DISTANCE_M:
                    error_x = 0.0
                    error_y = 0.0

                # Horizontal Err
                if abs(error_z) < self.DEADBAND_DISTANCE_M: 
                    error_z = 0.0
                
                vx = error_x * self.KP
                vy = error_y * self.KP
                vz = error_z * self.KP
                
                # Speed Limit (Saturation)
                horizontal_vel = math.sqrt(vx**2 + vy**2)
                if horizontal_vel > self.MAX_VELOCITY:
                    ratio = self.MAX_VELOCITY / horizontal_vel
                    vx *= ratio
                    vy *= ratio
                if abs(vz) > self.MAX_Z_VELOCITY:
                    vz = math.copysign(self.MAX_Z_VELOCITY, vz) 

                print(f"VX: {vx:.5f} VY: {vy:.5f} VZ: {vz:.5f}\nYATAY: {horizontal_vel:.5f} TOTAL: {math.sqrt(vx**2 + vy**2 + vz**2):.5f}")
                self._send_velocity_command(self.master, vx, vy, vz)
                    
            time.sleep(sleep_time)
