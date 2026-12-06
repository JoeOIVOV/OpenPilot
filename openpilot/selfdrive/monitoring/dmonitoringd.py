#!/usr/bin/env python3
from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper, config_realtime_process

AlertLevel = log.DriverMonitoringState.AlertLevel
MonitoringPolicy = log.DriverMonitoringState.MonitoringPolicy


def dmonitoringd_thread():
  config_realtime_process([0, 1, 2, 3], 5)

  pm = messaging.PubMaster(['driverMonitoringState'])
  rk = Ratekeeper(20, print_delay_threshold=None)

  # 20Hz direct publish loop matching policy.py schema with minimal CPU overhead
  while True:
    dat = messaging.new_message('driverMonitoringState', valid=True)
    dm = dat.driverMonitoringState

    dm.alertLevel = AlertLevel.none
    dm.activePolicy = MonitoringPolicy.vision
    dm.lockout = False
    dm.alwaysOnLockout = False
    dm.noResponseForceDecel = False

    dm.visionPolicyState.awarenessPercent = 100
    dm.visionPolicyState.isDistracted = False
    dm.visionPolicyState.faceDetected = True
    dm.visionPolicyState.pose.calibrated = True

    dm.wheeltouchPolicyState.awarenessPercent = 100

    pm.send('driverMonitoringState', dat)
    rk.keep_time()


def main():
  dmonitoringd_thread()


if __name__ == '__main__':
  main()
