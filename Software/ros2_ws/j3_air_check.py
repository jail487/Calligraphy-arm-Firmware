#!/usr/bin/env python3
"""Small bounded J3 check at the current raised pose. Explicit --execute required."""
import argparse
import math
import threading
import time


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    if not args.execute:
        print('No movement. J3 targets relative to current pose: +0.25, 0, -0.25, 0 degrees; nominal 0.5 deg/s.')
        return
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from fine_adjust_test import FineAdjustment,make_position_generator,record_event
    from robot_constants import PAPER_CONTACT_Z_MM

    class Check(FineAdjustment):
        anchor=None
        previous=None
        def _check_active(self,*a):
            state=super()._check_active(*a)
            if self.anchor is not None:
                q=list(map(float,state.measured_position_rad))
                if any(abs(math.degrees(q[i]-self.anchor[i])) > (.3 if i<2 else .5) for i in range(3)):
                    raise ValueError('Air check position envelope exceeded')
                timestamp=int(state.uptime_ms)
                if self.previous and timestamp>self.previous[0]:
                    speed=abs(math.degrees(q[2]-self.previous[1]))/((timestamp-self.previous[0])/1000)
                    if speed>5:
                        raise ValueError(f'J3 observed speed {speed:.2f} deg/s exceeds check limit')
                self.previous=(timestamp,q[2])
            return state

    rclpy.init(); node=Check(); node.generator=make_position_generator(.5)
    def spin():
        try:rclpy.spin(node)
        except ExternalShutdownException:pass
    thread=threading.Thread(target=spin,daemon=True);thread.start()
    try:
        until=time.monotonic()+8
        while time.monotonic()<until and (node.state is None or node.session is None):time.sleep(.05)
        state=node.feedback(); node.anchor=list(map(float,state.measured_position_rad))
        ok,xyz,_=node.kin.forward_kinematics(*node.anchor)
        if not ok or xyz[2]*1000<PAPER_CONTACT_Z_MM+30:
            raise ValueError('Pen is not already at least 30 mm above model paper. No movement authorized from this pose.')
        print(f'Raised pose verified, model tip Z={xyz[2]*1000:.2f} mm. Starting bounded J3 check.',flush=True)
        for offset in (.25,0,-.25,0):
            target=list(node.anchor);target[2]+=math.radians(offset)
            node.execute(target,writing_height_guard=True)
            state=node.feedback()
            error=math.degrees(target[2]-state.measured_position_rad[2])
            record_event(node,'j3_air_check_endpoint',offset_deg=offset,error_deg=error)
            if abs(error)>.12:
                raise ValueError(f'J3 did not reach tiny target accurately: error {error:.3f} deg')
            print(f'J3 offset={offset:+.2f} deg, error={error:+.3f} deg',flush=True)
            time.sleep(.5)
        print('J3 small check passed; this does not rule out trajectory-dependent anomalies.',flush=True)
    finally:
        node.stop();node.recorder.close();rclpy.try_shutdown();thread.join(timeout=2);node.destroy_node()


if __name__=='__main__':main()
