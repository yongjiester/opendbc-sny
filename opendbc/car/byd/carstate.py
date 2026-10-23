import copy
import numpy as np

#-----disabled for pytests-----
#from datetime import datetime, timedelta
#import subprocess
#from openpilot.common.time_helpers import system_time_valid
#from openpilot.common.swaglog import cloudlog

from opendbc.can import CANDefine, CANParser

from opendbc.car.common.conversions import Conversions as CV
#from opendbc.car.common.numpy_fast import mean
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.byd.values import DBC, CanBus, LKASConfig, CarControllerParams, PLATFORM_SONG_PLUS_25

import os
BYD_RADAR = os.getenv("BYD_RADAR") is not None

ButtonType = structs.CarState.ButtonEvent.Type

class CarState(CarStateBase):
    def __init__(self, CP, CP_SP):
        super().__init__(CP, CP_SP)

        self.is_song25 = CP.carFingerprint in PLATFORM_SONG_PLUS_25

        can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

        if self.is_song25:
            self.shifter_values = can_define.dv["DRIVE_STATE"]["GEAR"]
        else:
            self.shifter_values = can_define.dv["DRIVE_STATE"]["Gear"]

        self.speed_kph = 0

        self.mpc_lkas_config = 0

        self.acc_hud_adas_counter = 0
        self.acc_mpc_state_counter = 0
        self.acc_cmd_counter = 0
        self.eps_state_counter = 0

        self.eps_warning = False

        self.acc_active_last = False
        self.low_speed_alert = False
        self.lkas_allowed_speed = False

        self.lkas_prepared = False  #318, EPS to OP (Han); Song25 uses LKSPrepare on 0x1FC
        self.acc_state = 0
        self.adas_set_dist = 0

        self.mpc_laks_output = 0
        self.mpc_laks_active = False
        self.mpc_laks_reqprepare = False

        #self.prev_angle = 0

        self.cam_lkas = {}
        self.cam_lkas_angle = {}
        self.cam_lkas_mode = {}
        self.cam_acc = {}
        self.esc_eps = {}

        # Song25 caches
        self.cruise_activated = False
        self.lkas_mode = 0
        self.target_angle_deg = 0.0

        self.setTimeDelay = 100

        self.mrr_leading_dist = 0

        self.btn_acc_cancel = 0
        self.btn_acc_set_reset = 0
        self.btn_acc_dist_inc = 0
        self.btn_acc_dist_dec = 0

        self.prev_steeringAngleDeg = 0
        #self.steeringRate = 0.0
        self.steeringRateDegAbs = 0



    def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
        if self.is_song25:
            return self._update_song25(can_parsers)
        cp = can_parsers[Bus.pt]
        cp_cam = can_parsers[Bus.cam]

        ret = structs.CarState()
        ret_sp = structs.CarStateSP()

        self.lkas_prepared = cp.vl["ACC_EPS_STATE"]["LKAS_Prepared"]

        self.mpc_lkas_config = int(cp_cam.vl["ACC_MPC_STATE"]["LKAS_Config"])
        lkas_config_isAccOn = (self.mpc_lkas_config != LKASConfig.DISABLE)
        lkas_isMainSwOn = bool(cp.vl["PCM_BUTTONS"]["BTN_TOGGLE_ACC_OnOff"])

        lkas_hud_AccOn1 = bool(cp_cam.vl["ACC_HUD_ADAS"]["AccOn1"])
        self.acc_state  = cp_cam.vl["ACC_HUD_ADAS"]["AccState"]
        self.adas_set_dist = cp_cam.vl["ACC_HUD_ADAS"]["SetDistance"]

        prev_btn_acc_cancel = self.btn_acc_cancel
        prev_btn_acc_set_reset = self.btn_acc_set_reset
        prev_btn_acc_dist_inc = self.btn_acc_dist_inc
        prev_btn_acc_dist_dec = self.btn_acc_dist_dec

        self.btn_acc_cancel = cp.vl["PCM_BUTTONS"]["BTN_AccCancel"]
        self.btn_acc_set_reset = cp.vl["PCM_BUTTONS"]["BTN_AccCancel"]
        self.btn_acc_dist_inc = cp.vl["PCM_BUTTONS"]["BTN_AccDistanceIncrease"]
        self.btn_acc_dist_dec = cp.vl["PCM_BUTTONS"]["BTN_AccDistanceDecrease"]

        # use wheels averages if you like
        # ret.wheelSpeeds = self.get_wheel_speeds(
        #     cp.vl["IPB"]["WheelSpeed_FL"],
        #     cp.vl["IPB"]["WheelSpeed_FR"],
        #     cp.vl["IPB"]["WheelSpeed_RL"],
        #     cp.vl["IPB"]["WheelSpeed_RR"],
        # )
        #speed_kph = mean([ret.wheelSpeeds.fl, ret.wheelSpeeds.fr, ret.wheelSpeeds.rl, ret.wheelSpeeds.rr])

        # use dash speedo as speed reference
        speed_raw = int(cp.vl["CARSPEED"]["CarDisplaySpeed"])
        speed_raw_kph = speed_raw * CarControllerParams.K_DASHSPEED
        correct_factor = np.interp(speed_raw_kph, [30, 60, 90, 120], [1., 1., 1., 1.])
        self.speed_kph = speed_raw_kph * correct_factor

        ret.vEgoRaw = float(self.speed_kph * CV.KPH_TO_MS) # KPH to m/s
        ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

        ret.yawRate = cp.vl["YAW_RATE"]["YawRate"] - cp.vl["YAW_RATE"]["YawRateOffset"]

        ret.standstill = (speed_raw == 0)

        if self.CP.minSteerSpeed > 0:
            if self.speed_kph > 0.5:
                self.lkas_allowed_speed = True
            elif self.speed_kph < 0.1:
                self.lkas_allowed_speed = False
        else:
            self.lkas_allowed_speed = True

        can_gear = int(cp.vl["DRIVE_STATE"]["Gear"])
        ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

        ret.genericToggle = bool(cp.vl["STALKS"]["HeadLight"])
        if self.CP.enableBsm:
            ret.leftBlindspot = bool(cp.vl["BSD_RADAR"]["LEFT_APPROACH"])
            ret.rightBlindspot = bool(cp.vl["BSD_RADAR"]["RIGHT_APPROACH"])

        ret.leftBlinker = bool(cp.vl["STALKS"]["LeftIndicator"])
        ret.rightBlinker = bool(cp.vl["STALKS"]["RightIndicator"])

        ret.steeringAngleOffsetDeg = 0
        ret.steeringAngleDeg = cp.vl["EPS"]["SteeringAngle"]

        self.steeringRateDegAbs = cp.vl["EPS"]["SteeringAngleRate"]
        ret.steeringRateDeg = self.steeringRateDegAbs

        ret.steeringTorque = cp.vl["ACC_EPS_STATE"]["SteerDriverTorque"]
        ret.steeringTorqueEps = cp.vl["ACC_EPS_STATE"]["MainTorque"]
        self.eps_warning = bool(cp.vl["ACC_EPS_STATE"]["SteerWarning"]) #Todo: some firmware have SteerWarning field asserted.
        self.eps_state_counter = int(cp.vl["ACC_EPS_STATE"]["Counter"])

        ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 59, 5)

        ret.parkingBrake = (cp.vl["EPB"]["EPB_ActiveFlag"] == 1)

        ret.brake =  int(cp.vl["PEDAL"]["BrakePedal"])
        ret.brakePressed = (ret.brake > 0)

        ret.seatbeltUnlatched = (cp.vl["BELT"]["SeatBeat"] != 2) # 1:unfasten, 2:fasten

        ret.doorOpen = any([cp.vl["BCM"]["FrontLeftDoor"], cp.vl["BCM"]["FrontRightDoor"],
                            cp.vl["BCM"]["RearLeftDoor"],  cp.vl["BCM"]["RearRightDoor"]])

        ret.gasPressed = (int(cp.vl["PEDAL"]["AcceleratorPedal"]) > 0)

        ret.cruiseState.available = lkas_isMainSwOn and lkas_config_isAccOn and lkas_hud_AccOn1
        ret.cruiseState.enabled = self.acc_state in (3, 5)
        ret.cruiseState.standstill = ret.standstill
        ret.cruiseState.speed = cp_cam.vl["ACC_HUD_ADAS"]["SetSpeed"] * CV.KPH_TO_MS

        #Todo: some firmware have these fields asserted.
        ret.steerFaultTemporary = bool((self.acc_state == 7) or self.eps_warning)

        self.acc_active_last = ret.cruiseState.enabled

        self.mpc_laks_output = cp_cam.vl["ACC_MPC_STATE"]["LKAS_Output"] #use to fool mpc
        self.mpc_laks_reqprepare = cp_cam.vl["ACC_MPC_STATE"]["LKAS_ReqPrepare"] != 0 #use to fool mpc
        self.mpc_laks_active = cp_cam.vl["ACC_MPC_STATE"]["LKAS_Active"] != 0 #use to fool mpc

        self.acc_hud_adas_counter = cp_cam.vl["ACC_HUD_ADAS"]["Counter"]
        self.acc_mpc_state_counter = cp_cam.vl["ACC_MPC_STATE"]["Counter"]
        self.acc_cmd_counter = cp_cam.vl["ACC_CMD"]["Counter"]

        self.cam_lkas = copy.copy(cp_cam.vl["ACC_MPC_STATE"])
        self.cam_adas = copy.copy(cp_cam.vl["ACC_HUD_ADAS"])
        self.cam_acc = copy.copy(cp_cam.vl["ACC_CMD"])
        self.esc_eps = copy.copy(cp.vl["ACC_EPS_STATE"])

        if BYD_RADAR:
            mrr_id = int(cp_cam.vl["RADAR_MRR"]["TargetID"])

            if mrr_id == 2: #1:left, 2:front, 3:right
                if bool(cp_cam.vl["RADAR_MRR"]["IsValid"]):
                    self.mrr_leading_dist = int(cp_cam.vl["RADAR_MRR"]["LongDist"])
                else:
                    self.mrr_leading_dist = 199

        ret.steerFaultPermanent = bool(cp.vl["ACC_EPS_STATE"]["TorqueFailed"]) #EPS give up all inputs until restart

        # if self.setTimeDelay == 0:
        #     if not system_time_valid():
        #         yyyy = int(cp.vl["DATETIME"]["YY"] + 2000)
        #         MM = int(cp.vl["DATETIME"]["MM"])
        #         DD = int(cp.vl["DATETIME"]["DD"])
        #         hh = int(cp.vl["DATETIME"]["hh"])
        #         mm = int(cp.vl["DATETIME"]["mm"])
        #         ss = int(cp.vl["DATETIME"]["ss"])
        #         china_time = datetime(yyyy,MM,DD,hh,mm,ss)
        #         china_utc_offset = timedelta(hours=8)
        #         utc_time = china_time - china_utc_offset
        #         cloudlog.debug(f"Setting time to {utc_time}")
        #         try:
        #             subprocess.run(f"TZ=UTC date -s '{utc_time}'", shell=True, check=True)
        #         except subprocess.CalledProcessError:
        #             cloudlog.exception("timed.failed_setting_time")
        # else:
        #     self.setTimeDelay = self.setTimeDelay - 1

        ret.buttonEvents = [
            *create_button_events(self.btn_acc_cancel, prev_btn_acc_cancel, {1: ButtonType.cancel}),
            *create_button_events(self.btn_acc_set_reset, prev_btn_acc_set_reset, {1: ButtonType.decelCruise, 3: ButtonType.accelCruise}),
            *create_button_events(self.btn_acc_dist_inc, prev_btn_acc_dist_inc, {1: ButtonType.gapAdjustCruise}),
            *create_button_events(self.btn_acc_dist_dec, prev_btn_acc_dist_dec, {1: ButtonType.gapAdjustCruise}),
        ]

        return ret, ret_sp


    def _update_song25(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
        cp = can_parsers[Bus.pt]
        cp_cam = can_parsers[Bus.cam]

        ret = structs.CarState()
        ret_sp = structs.CarStateSP()

        eps = cp.vl["STEERING_TORQUE_ANGLE"]
        steer = cp.vl["STEER_MODULE"]
        lkas316 = cp_cam.vl["MPC_LKAS_CMD"]
        lkas1e2 = cp_cam.vl["MPC_LKAS_CMD_ANGLE"]
        hud = cp_cam.vl["ACC_HUD_ADAS"]

        self.cruise_activated = bool(eps["Cruise_Activated"])
        self.lkas_prepared = bool(eps["LKSPrepare"])
        self.lkas_mode = int(lkas316["LKAS_Mode"])
        self.mpc_laks_active = bool(lkas316["LKAS_ACTIVE"])
        self.mpc_laks_reqprepare = bool(lkas316["LKASPrepare"])
        self.mpc_laks_output = float(lkas1e2["LKAS_Output"])
        self.target_angle_deg = float(eps["TARGET_ANGLE"])
        self.eps_state_counter = int(eps["COUNTER"])
        self.acc_mpc_state_counter = int(lkas1e2["COUNTER"])
        self.acc_cmd_counter = int(cp_cam.vl["ACC_CMD"]["COUNTER"])
        self.acc_hud_adas_counter = int(hud["COUNTER"])
        self.acc_state = int(hud["CRUISE_STATE"])
        self.adas_set_dist = int(hud["SET_DISTANCE"])

        # Reliable engage: Cruise_Activated AND 316.LKAS_ACTIVE (usually Mode=3)
        stock_lat_engaged = self.cruise_activated and self.mpc_laks_active

        prev_btn_acc_cancel = self.btn_acc_cancel
        prev_btn_acc_set_reset = self.btn_acc_set_reset
        prev_btn_acc_dist_inc = self.btn_acc_dist_inc
        prev_btn_acc_dist_dec = self.btn_acc_dist_dec

        # Song25 PCM_BUTTONS naming differs from Han
        self.btn_acc_cancel = 0  # no dedicated cancel bit mapped reliably
        set_btn = int(cp.vl["PCM_BUTTONS"]["SET_BTN"])
        res_btn = int(cp.vl["PCM_BUTTONS"]["RES_BTN"])
        self.btn_acc_set_reset = 1 if set_btn else (3 if res_btn else 0)
        self.btn_acc_dist_inc = int(cp.vl["PCM_BUTTONS"]["BTN_DIST_UP"])
        self.btn_acc_dist_dec = int(cp.vl["PCM_BUTTONS"]["BTN_DIST_DOWN"])

        self.speed_kph = float(cp.vl["ESC"]["VEHICLE_SPEED"])
        ret.vEgoRaw = float(self.speed_kph * CV.KPH_TO_MS)
        ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
        ret.standstill = self.speed_kph < 0.1

        self.lkas_allowed_speed = True

        can_gear = int(cp.vl["DRIVE_STATE"]["GEAR"])
        ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

        turn_sw = int(cp.vl["STALKS"]["TURN_SIGNAL_SWITCH"])
        # VAL_: 1=center, 3≈left long, 5≈right long
        ret.leftBlinker = turn_sw in (2, 3)
        ret.rightBlinker = turn_sw in (4, 5)

        if self.CP.enableBsm:
            ret.leftBlindspot = bool(cp.vl["BSM"]["LEFT_APPROACH"])
            ret.rightBlindspot = bool(cp.vl["BSM"]["RIGHT_APPROACH"])

        # STEER_ANGLE sign is inverted vs OP convention
        ret.steeringAngleOffsetDeg = 0
        ret.steeringAngleDeg = -float(steer["STEER_ANGLE"])
        self.steeringRateDegAbs = float(steer["STEERING_RATE"])
        ret.steeringRateDeg = self.steeringRateDegAbs

        ret.steeringTorque = float(eps["Steer_Torque_Sensor"])
        ret.steeringTorqueEps = float(eps["MAIN_TORQUE"])
        ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 30, 5)

        ret.parkingBrake = int(cp.vl["EPB_NG"]["EPB_ACTIVE"]) in (2, 3)
        ret.brake = float(cp.vl["PEDAL"]["BRAKE_PEDAL"])
        ret.brakePressed = bool(cp.vl["DRIVE_STATE"]["BRAKE_PRESSED"]) or (ret.brake > 0.01)
        ret.gasPressed = float(cp.vl["PEDAL"]["GAS_PEDAL"]) > 0.01

        ret.seatbeltUnlatched = not bool(cp.vl["METER_CLUSTER"]["SEATBELT_DRIVER"])
        ret.doorOpen = any([
            cp.vl["METER_CLUSTER"]["FRONT_LEFT_DOOR"],
            cp.vl["METER_CLUSTER"]["FRONT_RIGHT_DOOR"],
            cp.vl["METER_CLUSTER"]["BACK_LEFT_DOOR"],
            cp.vl["METER_CLUSTER"]["BACK_RIGHT_DOOR"],
        ])

        # Available when ICC stand-by/active or HUD shows ACC on; enabled only when truly handed over
        ret.cruiseState.available = (self.lkas_mode in (3, 5)) or bool(hud["ACC_CONTROLLABLE_AND_ON"])
        ret.cruiseState.enabled = stock_lat_engaged
        ret.cruiseState.standstill = ret.standstill
        ret.cruiseState.speed = float(hud["SET_SPEED"]) * CV.KPH_TO_MS

        ret.steerFaultTemporary = bool(eps["TORQUE_FAILED"])
        ret.steerFaultPermanent = bool(eps["TORQUE_FAILED"])

        self.acc_active_last = ret.cruiseState.enabled

        self.cam_lkas_angle = copy.copy(lkas1e2)
        self.cam_lkas_mode = copy.copy(lkas316)
        self.cam_lkas = self.cam_lkas_angle  # alias for generic callers
        self.cam_acc = copy.copy(cp_cam.vl["ACC_CMD"])
        self.esc_eps = copy.copy(eps)

        ret.buttonEvents = [
            *create_button_events(self.btn_acc_cancel, prev_btn_acc_cancel, {1: ButtonType.cancel}),
            *create_button_events(self.btn_acc_set_reset, prev_btn_acc_set_reset, {1: ButtonType.decelCruise, 3: ButtonType.accelCruise}),
            *create_button_events(self.btn_acc_dist_inc, prev_btn_acc_dist_inc, {1: ButtonType.gapAdjustCruise}),
            *create_button_events(self.btn_acc_dist_dec, prev_btn_acc_dist_dec, {1: ButtonType.gapAdjustCruise}),
        ]

        return ret, ret_sp


    @staticmethod
    def get_can_parsers(CP, CP_SP):
        if CP.carFingerprint in PLATFORM_SONG_PLUS_25:
            pt_messages = [
                ("STEER_MODULE", 100),
                ("STEERING_TORQUE_ANGLE", 50),
                ("ESC", 50),
                ("PEDAL", 50),
                ("EPB_NG", 10),
                ("DRIVE_STATE", 50),
                ("STALKS", 20),
                ("METER_CLUSTER", 20),
                ("PCM_BUTTONS", 20),
            ]
            if CP.enableBsm:
                pt_messages.append(("BSM", 20))

            cam_messages = [
                ("ACC_HUD_ADAS", 50),
                ("ACC_CMD", 50),
                ("MPC_LKAS_CMD_ANGLE", 50),
                ("MPC_LKAS_CMD", 50),
            ]

            return {
                Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus.ESC),
                Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus.MPC),
            }

        pt_messages = [
            # sig_address, frequency
            ("EPS", 100),
            ("CARSPEED", 50),
            ("PEDAL", 50),
            ("EPB", 1),
            ("ACC_EPS_STATE", 50),
            ("DRIVE_STATE", 50),
            ("STALKS", 1),
            ("BCM", 1),
            ("PCM_BUTTONS", 20),
            ("DATETIME", 2),
            ("YAW_RATE", 50),
            ("BELT", 20),
        ]

        if CP.enableBsm:
            pt_messages.append(("BSD_RADAR", 20))

        cam_messages = [
            ("ACC_HUD_ADAS", 50),
            ("ACC_CMD", 50),
            ("ACC_MPC_STATE", 50),
        ]
        if BYD_RADAR:
            cam_messages.append(("RADAR_MRR", 60))

        return {
            Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus.ESC),
            Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus.MPC),
        }