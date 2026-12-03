#!/usr/bin/env python3
"""Explicit, bounded move to the writing centre for visual contact calibration.

This tool never searches for contact automatically. Each lower position requires
a separately requested invocation and human observation. No character is drawn.
"""
import argparse
import math
import threading
import time


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--x-mm',type=float,default=0.0)
    parser.add_argument('--y-mm',type=float,default=200.0)
    parser.add_argument('--z-mm',type=float,default=-29)
    parser.add_argument('--speed-deg-s',type=float,default=5.0)
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    if not math.isfinite(args.x_mm) or not -50 <= args.x_mm <= 50:
        parser.error('This visual check is bounded to X=-50..50 mm')
    if not math.isfinite(args.y_mm) or not 150 <= args.y_mm <= 250:
        parser.error('This visual check is bounded to Y=150..250 mm')
    if not math.isfinite(args.z_mm) or not -33 <= args.z_mm <= -23:
        parser.error('This visual check is bounded to Z=-33..-23 mm')
    if not math.isfinite(args.speed_deg_s) or not 1.0 <= args.speed_deg_s <= 10.0:
        parser.error('This visual check speed is bounded to 1..10 deg/s')
    if not args.execute:
        print(f'Offline only: requested tip XYZ=({args.x_mm:g},{args.y_mm:g},{args.z_mm:g}) mm. No automatic descent.')
        return
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from fine_adjust_test import FineAdjustment,make_position_generator,record_event
    from j3_tracking_monitor import J3TrackingMonitor
    from writing_height_guard import check_tip_z_m

    class Probe(FineAdjustment):
        def __init__(self):
            super().__init__();self.j3=J3TrackingMonitor(log_only=True)
        def _check_active(self,*params):
            state=super()._check_active(*params)
            if int(state.physical_enable_mask)==7:
                self.j3.update(dict(meas_q=list(state.measured_position_rad),
                                   target_q=list(state.target_position_rad),
                                   boot_id=int(state.boot_id),feedback_uptime_ms=int(state.uptime_ms)))
            return state

    check_tip_z_m(args.z_mm/1000)
    rclpy.init();node=Probe();node.generator=make_position_generator(args.speed_deg_s)
    def spin():
        try:rclpy.spin(node)
        except ExternalShutdownException:pass
    thread=threading.Thread(target=spin,daemon=True);thread.start()
    try:
        until=time.monotonic()+8
        while time.monotonic()<until and (node.state is None or node.session is None):time.sleep(.05)
        node.feedback()
        ok,q,reason=node.kin.inverse_kinematics(args.x_mm/1000,args.y_mm/1000,args.z_mm/1000)
        if not ok:raise ValueError(reason)
        record_event(node,'visual_contact_probe',target_xyz_mm=[args.x_mm,args.y_mm,args.z_mm])
        node.execute(q,writing_height_guard=True)
        state=node.feedback();_,xyz,_=node.kin.forward_kinematics(*state.measured_position_rad)
        print('Probe finished. Model tip XYZ mm: '+', '.join(f'{v*1000:.3f}' for v in xyz),flush=True)
        print('Observe whether bristles touch paper; no automatic lower step follows.',flush=True)
    finally:
        node.stop();node.recorder.close();rclpy.try_shutdown();thread.join(timeout=2);node.destroy_node()


if __name__=='__main__':main()
