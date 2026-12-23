from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car.structs import CarParams
from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, p16

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 2
  STEER_MAX = 253        # MK3 torque limit
  ACCEL_MAX = 2
  ACCEL_MIN = -3.5

  # MK4: angle control
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    360.,  # deg
    MAX_LATERAL_ACCEL=3.0,
    MAX_LATERAL_JERK=2.5,
    MAX_ANGLE_RATE=1.0,  # deg per 20 ms frame
  )

  # tighter rate at low speed, where the model's angle hunts (deg per frame)
  MK4_ANGLE_RATE_LOW = 0.6
  MK4_ANGLE_RATE_HIGH = 1.0
  MK4_ANGLE_RATE_V_LO = 25.0  # kph
  MK4_ANGLE_RATE_V_HI = 45.0  # kph
  # low-pass on the desired angle: the model's curvature alternates frame to frame, +-3 deg of wheel at 5 kph
  MK4_ANGLE_LPF_V = [0., 20., 50., 80.]  # kph
  MK4_ANGLE_LPF_TAU = [0.25, 0.15, 0.08, 0.06]  # s

  # largest lead of the command over the wheel: the EPS gives ~0.76 of an offset, and the model winds up on the rest
  MK4_ANGLE_ERROR_MAX = 4.0  # deg
  MK4_ANGLE_ERROR_MAX_NOT_OBEYING = 1.0  # deg, while A_RX_STEER_REQUESTED is not 1

  # MK4 standstill hold, as the stock ACC (2726 standstill frames of nGoline's drive 000000c8). Counts below the released
  # brake, 66 at ACCEL_MIN.
  MK4_HOLD_SPEED = 0.3        # m/s, below it a stopping openpilot holds
  MK4_HOLD_BRAKE = 40.        # counts
  MK4_HOLD_BRAKE_RATE = 10.   # counts/s

  # MK4 pull-away: the wheels turn ~1.1 s after the gas comes on, however much gas (nGoline's drive 000000ce), and by then
  # openpilot's planner may be stopping again. Once a start is clear, keep some gas on until they turn.
  MK4_START_MIN_ACCEL = 0.2         # m/s^2, asked for this long before it counts as a start
  MK4_START_CONFIRM_FRAMES = 25     # 0.25 s
  MK4_START_FRAMES = 150            # 1.5 s at most
  MK4_START_ACCEL = 0.67            # m/s^2: nGoline's GAS_CMD 1200, 1008 above MK4_GAS_COAST of the 3000 at ACCEL_MAX
  MK4_START_CANCEL_ACCEL = -0.5     # m/s^2, a real brake request
  MK4_START_MOVING_SPEED = 0.1      # m/s

  def __init__(self, CP: CarParams):
    self.STEER_DELTA_UP = 4
    self.STEER_DELTA_DOWN = 6
    self.STEER_ERROR_MAX = 80


class GwmSafetyFlags(IntFlag):
  LONG_CONTROL = 1
  # controls arm on the DOWN detent of the stalk (0xC7), not on 0xA1; STEER_CMD carries an angle, not a torque
  MK4 = 2
  # MK4: a gentle DOWN released before the detent arms steering only
  FLEX_ENGAGE = 4


@dataclass
class GWMCarDocs(CarDocs):
  package: str = "Adaptive Cruise Control (ACC) & Lane Assist"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.gwm]))


@dataclass
class GWMPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'gwm_haval_h6_mk3_generated',
  })


class CAR(Platforms):
  GWM_HAVAL_H6 = GWMPlatformConfig(
    [GWMCarDocs("Haval H6 2019-24")],
    CarSpecs(wheelbase=2.738, steerRatio=17.416),
  )
  GWM_HAVAL_H6_MK4 = GWMPlatformConfig(
    [GWMCarDocs("Haval H6 2026")],
    CarSpecs(wheelbase=2.738, steerRatio=18.0, centerToFrontRatio=0.420),
    dbc_dict={Bus.pt: 'gwm_haval_h6_mk4_generated'},
  )


GREATWALLMOTORS_VERSION_REQUEST_MULTI = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.VEHICLE_MANUFACTURER_SPARE_PART_NUMBER) + \
  p16(uds.DATA_IDENTIFIER_TYPE.VEHICLE_MANUFACTURER_ECU_SOFTWARE_VERSION_NUMBER) + \
  p16(uds.DATA_IDENTIFIER_TYPE.APPLICATION_DATA_IDENTIFICATION)
GREATWALLMOTORS_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40])

GREATWALLMOTORS_RX_OFFSET = 0x6a

FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"[\x00-\xff]*",
  requests=[request for bus, obd_multiplexing in [(1, True), (1, False), (0, False)] for request in [
    Request(
      [GREATWALLMOTORS_VERSION_REQUEST_MULTI],
      [GREATWALLMOTORS_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.engine],
      rx_offset=GREATWALLMOTORS_RX_OFFSET,
      bus=bus,
      obd_multiplexing=obd_multiplexing,
    ),
    Request(
      [GREATWALLMOTORS_VERSION_REQUEST_MULTI],
      [GREATWALLMOTORS_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.engine],
      bus=bus,
      obd_multiplexing=obd_multiplexing,
    ),
  ]],
)

DBC = CAR.create_dbc_map()


def flex_engage(CP: CarParams) -> bool:
  return CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4 and bool(CP.safetyConfigs[-1].safetyParam & GwmSafetyFlags.FLEX_ENGAGE)
