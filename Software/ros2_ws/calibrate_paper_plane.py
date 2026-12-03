#!/usr/bin/env python3
"""Record contact points only; never arm or command motors."""
import argparse
import json
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'src', 'doghead_motion'))
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from doghead_interfaces.msg import McuState
from doghead_motion.kinematics import DogheadKinematics
from paper_plane import fit_paper_plane


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = Node('paper_contact_recorder')
    kin = DogheadKinematics()
    feedback = {'state': None, 'at': 0., 'boot': None, 'sequence': None}
    def receive(msg):
        if feedback['boot'] == msg.boot_id and feedback['sequence'] is not None:
            if not 0 < ((int(msg.state_sequence) - feedback['sequence']) & 0xffffffff) < 0x80000000:
                return
        feedback.update(state=msg, at=time.monotonic(), boot=msg.boot_id, sequence=int(msg.state_sequence))
    node.create_subscription(McuState, '/doghead/mcu/state', receive,
                             QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
    def spin():
        try: rclpy.spin(node)
        except ExternalShutdownException: pass
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    samples = []
    boot = None
    try:
        print('Use the adjustment tool to LIGHTLY touch the paper with the same pen tip at each point.')
        print('This recorder only reads feedback. Move with the adjustment tool; stop before recording.')
        for name in ('near left', 'near right', 'far left', 'far right', 'center'):
            input(f'{name}: gently touch paper, stop, then press Enter to record (Ctrl+C cancels): ')
            state = feedback['state']
            if state is None or time.monotonic() - feedback['at'] > .5:
                raise ValueError('No fresh MCU feedback')
            if state.protocol_version != 1 or not state.agent_connected or state.safety_state != 2 or state.fault_code:
                raise ValueError('MCU must be READY with no fault')
            if boot is not None and boot != state.boot_id:
                raise ValueError('MCU reset during calibration; restart calibration')
            boot = state.boot_id
            if len(state.measured_velocity_rad_s) != 3 or any(not math.isfinite(v) or abs(v) > .01 for v in state.measured_velocity_rad_s):
                raise ValueError('Stop all motion before recording')
            if len(state.measured_position_rad) != 3:
                raise ValueError('Invalid feedback')
            ok, xyz, reason = kin.forward_kinematics(*state.measured_position_rad)
            if not ok: raise ValueError(reason)
            point = [v * 1000 for v in xyz]
            samples.append(point)
            print('Recorded model TCP XYZ mm:', [round(v, 3) for v in point])
        plane = fit_paper_plane(samples)
        # Record geometry provenance; recalibrate after changing the pen or mechanism.
        plane['link_lengths_m'] = [kin.R1, kin.R2, kin.R3, kin.R_tool_fwd]
        if os.path.exists(args.output):
            raise ValueError('Output already exists; choose a new output filename')
        with open(args.output, 'x', encoding='utf-8') as stream:
            json.dump(plane, stream, indent=2)
        print('Saved', args.output, 'max residual mm:', plane['max_residual_mm'])
    finally:
        rclpy.try_shutdown()
        thread.join(timeout=2)
        node.destroy_node()


if __name__ == '__main__':
    main()
