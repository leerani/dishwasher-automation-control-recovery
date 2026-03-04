#!/usr/bin/env python3
# Dishwasher Automation Controller (ROS2) - Control & Recovery
# - Conveyor–Robot workflow control via ROS2 (event-driven state flow)
# - Recovery: collision/abnormal-state handling -> safe recovery routine (home/sink based)
# - Co-authored with teammate (same role). This repo focuses on logic/pipeline.
# - Hardware/SDK required: Doosan DSR_ROBOT2 environment (not included)
# - Optional integration: Firebase status/report publish (may be disabled)
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
import DR_init
try:
    from dishwasher_cobot.firebase_bridge.mainpc_bridge import update_dish_count
except Exception:
    update_dish_count = None  # optional integration

ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL  = "Tool Weight2"
ROBOT_TCP   = "GripperDA"
VELOCITY = 100
ACC      = 100

CLEAN_DISH_DEFAULT = 5  # 기본 세척 접시 개수

# 랙 기준 좌표 / 슬롯 간격
BASE_X = 548
BASE_Y = 230
H = 470
SLOT_GAP = 45

# 싱크대 근처 위치 기준
SINK_X = 350
SINK_Y = -400

HOME_POS_J = [0, 0, 90, 0, 90, 0]

DR_init.__dsr__id    = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


class RobotControl:
    def __init__(self, node: Node, dsr_api: dict):
        self.node = node
        self.log = node.get_logger()
        self.logger = self.log  # 실수 방지용 별칭

        # 현재 랙에 쌓은 접시 개수
        self.dish_cnt = 0

        # 총 세척해야 할 접시 개수
        self.clean_dish = CLEAN_DISH_DEFAULT
        self.first_dish_ready = False

        # CLEAN_DISH 값 topic
        self.sub_cmd = node.create_subscription(
            String, "/conveyor/command",
            self.cmd_callback, 10
        )

        # 첫 접시 신호
        self.sub_first = node.create_subscription(
            Bool, "/conveyor/first_dish",
            self.first_callback, 10
        )

        # DSR API 바인딩
        self.DR_MVS_VEL_NONE       = dsr_api["DR_MVS_VEL_NONE"]
        self.set_digital_output    = dsr_api["set_digital_output"]
        self.move_periodic         = dsr_api["move_periodic"]
        self.set_tool              = dsr_api["set_tool"]
        self.set_tcp               = dsr_api["set_tcp"]
        self.posj                  = dsr_api["posj"]
        self.posx                  = dsr_api["posx"]
        self.movej                 = dsr_api["movej"]
        self.movel                 = dsr_api["movel"]
        self.movesx                = dsr_api["movesx"]
        self.ON                    = dsr_api["ON"]
        self.OFF                   = dsr_api["OFF"]
        self.wait                  = dsr_api["wait"]
        self.task_compliance_ctrl  = dsr_api["task_compliance_ctrl"]
        self.set_desired_force     = dsr_api["set_desired_force"]
        self.check_force_condition = dsr_api["check_force_condition"]
        self.DR_AXIS_Z             = dsr_api["DR_AXIS_Z"]
        self.release_force         = dsr_api["release_force"]
        self.release_compliance_ctrl = dsr_api["release_compliance_ctrl"]

    # -------------------- 콜백 --------------------

    def cmd_callback(self, msg: String):
        """컨베이어 노드에서 CLEAN_DISH 설정값을 받음"""
        try:
            val = int(msg.data)
            if val > 0:
                self.clean_dish = val
                self.log.info(f"CLEAN_DISH set → {val}")
        except Exception:
            self.log.error("Invalid CLEAN_DISH input")

    def first_callback(self, msg: Bool):
        """첫 접시 도착 신호 수신"""
        if msg.data:
            self.first_dish_ready = True
            self.log.info("첫 접시 픽업 수신 → 로봇 시작 가능!")

    # -------------------- 로봇 동작 세트 --------------------

    def initialize_robot(self):
        self.log.info("Initializing robot...")
        self.set_tool(ROBOT_TOOL)
        self.set_tcp(ROBOT_TCP)
        self.log.info("Robot initialized.")

    def home_pos(self):
        """홈 자세 이동"""
        home = self.posj(*HOME_POS_J)
        self.movej(home, VELOCITY, ACC)
        self.log.info("Moved to home position.")

    def grip_open(self):
        self.set_digital_output(1, self.OFF)
        self.set_digital_output(2, self.ON)
        self.wait(1)

    def grip_close(self):
        self.set_digital_output(1, self.ON)
        self.set_digital_output(2, self.OFF)
        self.wait(1)

    def is_near_home(self, current_posj, target_posj):
        """현재 관절이 홈 근처인지 판별"""
        TOLERANCE = 0.1  # 허용 오차 (deg)
        for current_angle, target_angle in zip(current_posj, target_posj):
            if abs(current_angle - target_angle) > TOLERANCE:
                return False
        return True

    def is_near_sink(self, current_pos):
        """현재 위치가 싱크대 주변인지 판단"""
        TOLERANCE = 200  # ±5cm 허용 범위
        x, y = current_pos[0], current_pos[1]
        return (SINK_X - TOLERANCE <= x <= SINK_X + TOLERANCE) and \
               (SINK_Y - TOLERANCE <= y <= SINK_Y + TOLERANCE)

    def recover_to_sink(self):
        """홈으로 이동 후 웨이포인트 거쳐 싱크대로 복구"""
        WAYPOINT = self.posx(290, -410, 170.00, 180.00, -90.00, -180.00)
        WASH_POS = self.posx(290, -410, 200.00, 120.00, 180.00, 90.00)

        self.log.info("홈 이동 필요. 비정상 위치 복구")
        self.initialize_robot()
        self.grip_close()
        self.home_pos()
        self.movesx([WAYPOINT, WASH_POS],
                    vel=[100, 100],
                    acc=[80, 80],
                    vel_opt=self.DR_MVS_VEL_NONE)
        self.grip_open()
        self.home_pos()
        return True

    def recover_at_sink(self):
        """싱크대 주변에서 복구"""
        self.log.info("싱크대 주변. 홈 이동 없이 복구 루틴 실행.")
        waypoint = self.posx(350, -490, 170.00, 180.00, -90.00, -180.00)
        wash_pos = self.posx(290, -490, 150.00, 0.00, 150.00, 0.00)
        sink_path = [waypoint, wash_pos]

        self.movesx(sink_path,
                    vel=[130, 100],
                    acc=[110, 100],
                    vel_opt=self.DR_MVS_VEL_NONE)

        self.initialize_robot()
        self.grip_close()
        self.grip_open()
        self.home_pos()
        return True

    def move2belt(self):
        """컨베이어 상 접시 픽업 위치로 이동"""
        belt_posx = self.posx(480, -255.00, 170.00, 180.00, -110.00, -180.00)
        self.movel(belt_posx, 150, 80)
        belt_pos = self.posx(504, -255.00, 170.00, 180.00, -110.00, -180.00)
        self.movel(belt_pos, 150, 80)
        self.log.info("Moved to belt position.")

    def move2sink(self):
        """싱크대 세척 위치로 이동"""
        belt_posx = self.posx(500, -255.00, 190.00, 180.00, -110.00, -180.00)
        waypoint = self.posx(290, -410, 100.00, 180.00, -90.00, -180.00)
        wash_pos = self.posx(350, -510, 200.00, 120.00, 180.00, 90.00)

        sink_path = [belt_posx, waypoint, wash_pos]
        self.movesx(sink_path,
                    vel=[130, 100],
                    acc=[150, 100],
                    vel_opt=self.DR_MVS_VEL_NONE)
        self.log.info("Moved to sink position.")

    def dish_wash(self):
        """접시 세척 동작"""
        self.log.info("Dish washing...")

        # 1차 세척 동작
        self.move_periodic(
            amp=[20, 10, 0, 0, 5, 0],
            period=[1, 0.8, 0, 0, 2, 0],
            atime=0.15,
            repeat=3
        )

        # 2차 세척 동작
        self.move_periodic(
            amp=[7, 5, 0, 0, 10, 0],
            period=[1, 1, 0, 0, 1, 0],
            atime=0.5,
            repeat=5
        )

        # 헹굼 자세
        wash_pos2 = self.posx(350, -510, 400.00, 120.00, 180.00, 90.00)
        self.movel(wash_pos2, 100, 100)

        # 위아래 털기
        self.move_periodic(
            amp=[0, 0, 30, 0, 0, 0],
            period=[0, 0, 1, 0, 0, 0],
            atime=0.5,
            repeat=3
        )

        self.log.info("Dish cleaned.")

    def z_up(self):
        """세척 후 위로 상승"""
        z_up_pos = self.posx(360, -470, 500.00, 90.00, 180.00, 90.00)
        self.movel(z_up_pos, 200, 100)

    def move2rack(self):
        """
        현재 dish_cnt 슬롯으로 이동해서 접시를 랙에 꽂기.
        끝나면 dish_cnt를 +1하고 clean_dish 기준으로 0으로 롤링.
        """
        dish_cnt = self.dish_cnt

        # 싱크 근처에서 랙 쪽으로 나가는 경로
        wash_pos = self.posx(410, -470, 500.00, 90.00, 180.00, 90.00)
        self.movel(wash_pos, 100, 200)

        if dish_cnt == 0:
            # 첫 번째 슬롯은 살짝 다른 위치
            pos = self.posx(
                BASE_X - dish_cnt * SLOT_GAP - 54,
                BASE_Y,
                600.00,
                0.00, 160.00, 180.00
            )
            self.movel(pos, 200, 60)
            rack_pos = self.posx(
                BASE_X - dish_cnt * SLOT_GAP - 45,
                BASE_Y,
                H,
                0.00, 173.00, 180.00
            )
            self.movel(rack_pos, 30, 60)
            self.wait(0.3)
        else:
            # 나머지 슬롯 공통 경로
            waypoint = self.posx(
                BASE_X - dish_cnt * SLOT_GAP - 45,
                BASE_Y,
                600.00,
                0.00, 173.00, 180.00
            )
            self.movel(waypoint, 200, 60)
            rack_pos = self.posx(
                BASE_X - dish_cnt * SLOT_GAP - 45,
                BASE_Y,
                H,
                0.00, 173.00, 180.00
            )
            self.movel(rack_pos, 30, 60)
            self.wait(0.3)

        # 순응 제어로 살짝 눌러주기
        self.task_compliance_ctrl(stx=[3000, 3000, 50, 200, 200, 200])
        self.wait(1)
        self.release_force()
        self.release_compliance_ctrl()

        # 다음 슬롯 인덱스 계산
        dish_cnt += 1
        if dish_cnt >= self.clean_dish:
            dish_cnt = 0

        self.dish_cnt = dish_cnt
        self.log.info(f"Rack updated. Next slot index = {self.dish_cnt}")
        return dish_cnt

    def back(self):
        """랙에서 뒤로 살짝 빼기 (다음 동작을 위한 여유 공간)"""
        dish_cnt = self.dish_cnt
        rack_belt = self.posx(
            BASE_X - dish_cnt * SLOT_GAP - 40,
            BASE_Y - 200,
            H + 50,
            0.00, 165.00, 180.00
        )
        self.movel(rack_belt, 100, 200)

    def normal_routine(self):
        """접시 1개 처리 루틴 전체 (벨트 → 싱크 세척 → 랙 적재)"""
        self.initialize_robot()
        self.grip_open()
        self.home_pos()

        # 벨트에서 접시 집기
        self.move2belt()
        self.grip_close()

        # 싱크로 이동 + 세척
        self.move2sink()
        self.dish_wash()

        # 위로 상승 후 랙으로 이동
        self.z_up()
        self.move2rack()
        self.grip_open()
        self.back()

        # 다시 홈으로
        self.home_pos()


# --------------------------------------------------------------------
# main()
# --------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)

    node = rclpy.create_node("robot_control", namespace=ROBOT_ID)
    log = node.get_logger()

    DR_init.__dsr__node = node

    from DSR_ROBOT2 import (
        set_tool, set_tcp,
        posj, posx,
        movej, movel, movesx, move_periodic,
        DR_MVS_VEL_NONE,
        set_digital_output,
        ON, OFF, wait,
        task_compliance_ctrl, set_desired_force,
        check_force_condition, DR_AXIS_Z,
        release_force, release_compliance_ctrl,
        get_current_posj, get_current_posx,
    )

    api = {
        "DR_MVS_VEL_NONE": DR_MVS_VEL_NONE,
        "set_digital_output": set_digital_output,
        "set_tool": set_tool,
        "set_tcp": set_tcp,
        "posj": posj,
        "posx": posx,
        "movej": movej,
        "movel": movel,
        "movesx": movesx,
        "move_periodic": move_periodic,
        "ON": ON,
        "OFF": OFF,
        "wait": wait,
        "task_compliance_ctrl": task_compliance_ctrl,
        "set_desired_force": set_desired_force,
        "check_force_condition": check_force_condition,
        "DR_AXIS_Z": DR_AXIS_Z,
        "release_force": release_force,
        "release_compliance_ctrl": release_compliance_ctrl,
        "get_current_posj": get_current_posj,
        "get_current_posx": get_current_posx,
    }

    ctrl = RobotControl(node, api)

    # ----------------- CLEAN_DISH 대기 -----------------
    log.info("CLEAN_DISH 입력 대기 중...")
    t = 0.0
    while t < 5.0 and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        t += 0.1

    log.info(f"최종 CLEAN_DISH = {ctrl.clean_dish}")

    # ----------------- 첫 접시 픽업 신호 대기 -----------------
    log.info("첫 접시 픽업(LOW→HIGH) 신호 대기 중...")
    while not ctrl.first_dish_ready and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)

    log.info("첫 접시 도착 확인!! 로봇 시작합니다.")

    try:
        for i in range(ctrl.clean_dish):
            try:
                current_j_pos = get_current_posj()
                log.info(f"current_posj: {current_j_pos}")
                current_xyz = get_current_posx()
                log.info(f"current_xyz: {current_xyz}")

                # 🔹 첫 사이클(i == 0)에서는 복구 루틴 생략
                if i > 0 and (not ctrl.is_near_home(current_j_pos, HOME_POS_J)):
                    log.info("로봇 재구동. (비정상 위치 복구)")
                    recovered = False
                    current_xyz = get_current_posx()
                    xyz_list = current_xyz[0]

                    if ctrl.is_near_sink(xyz_list):
                        recovered = ctrl.recover_at_sink()
                    else:
                        recovered = ctrl.recover_to_sink()

                    if recovered:
                        log.info("복구 완료 -> 정상 루틴 실행")

                # 접시 1개 처리
                ctrl.normal_routine()
                if update_dish_count is not None:
                    update_dish_count(i + 1)

            except KeyboardInterrupt:
                log.info("Node interrupted by user. Shutting down...")
                break
            except Exception as e:
                log.error(f"An unexpected error occurred: {e}")

        ctrl.home_pos()

    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

