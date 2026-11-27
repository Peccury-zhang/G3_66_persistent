#!/usr/bin/env python3
"""Explicit, hardware-free CAN simulator for WBC UI and state-machine exercises.

Positions follow accepted targets instantly. This is not a mechanical dynamics,
load, collision or braking model. No vendor library or USB device is opened.
"""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from qyh_canfd_msgs.msg import CanFrame, CanRxStamped, CanTxBatch, CanTxResult


class FakeCan(Node):
    def __init__(self):
        super().__init__('posture_simulated_can')
        self.ids = list(self.declare_parameter('device_ids', [3,4,5,6]).value)
        self.epoch = time.monotonic_ns()
        self.raw = {i:0 for i in self.ids}
        self.word = {i:0 for i in self.ids}
        self.owner = ''
        self.last_sequence = 0
        self.barrier = False
        self.rx = self.create_publisher(CanRxStamped, 'canfd_device/ch0/rx_stamped', QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.legacy_rx = self.create_publisher(CanFrame, 'canfd_device/ch0/rx', 64)
        self.result = self.create_publisher(CanTxResult, 'canfd_device/ch0/tx_result', 64)
        self.batch = self.create_subscription(CanTxBatch, 'canfd_device/ch0/tx_batch', self.on_batch, 16)
        self.legacy = self.create_subscription(CanFrame, 'canfd_device/ch0/tx', self.on_legacy, 20)
        self.timer = self.create_timer(.005, self.feedback)
        self.get_logger().info('SIMULATION ONLY: instant position tracking; no USB/CAN hardware')

    def publish_rx(self, frame):
        self.rx.publish(CanRxStamped(frame=frame,brs=frame.is_fd,received_steady_ns=time.monotonic_ns(),device_epoch=self.epoch))
        self.legacy_rx.publish(frame)

    def feedback(self):
        for i in self.ids:
            f=CanFrame(can_id=0x300+i,is_fd=True,data_len=12)
            raw=self.raw[i]&65535
            f.data[0],f.data[1]=raw>>8,raw&255
            f.data[8],f.data[9]=1,144
            f.data[10]=(self.word[i]>>1)&15
            f.data[11]=(self.word[i]&0xc0)|0x10
            self.publish_rx(f)

    def apply(self, frame):
        i=frame.can_id-0x100
        if i in self.raw and frame.data_len==7:
            self.word[i]=frame.data[0]
            if self.word[i]&0x80:
                raw=(frame.data[1]<<8)|frame.data[2]
                self.raw[i]=raw if raw<32768 else raw-65536

    def on_batch(self,b):
        now=time.monotonic_ns()
        reason=''
        if b.device_epoch!=self.epoch: reason='wrong epoch'
        elif not b.owner_token or b.sequence<=self.last_sequence: reason='invalid owner or sequence'
        elif self.owner and b.owner_token!=self.owner: reason='another owner'
        elif b.deadline_steady_ns<=now: reason='expired batch'
        elif self.barrier and b.priority==0: reason='disable barrier'
        elif len(b.frames)!=len(b.brs): reason='invalid frame count'
        if not reason:
            self.owner=b.owner_token
            self.last_sequence=b.sequence
            if b.priority==2:self.barrier=True
            for f in b.frames:self.apply(f)
            if b.release_owner:
                self.owner='';self.barrier=False
        self.result.publish(CanTxResult(device_epoch=self.epoch,owner_token=b.owner_token,sequence=b.sequence,
            requested_count=len(b.frames),accepted_count=0 if reason else len(b.frames),
            enqueued_steady_ns=now,dequeued_steady_ns=now,dispatch_started_steady_ns=now,completed_steady_ns=time.monotonic_ns(),
            success=not reason,owner_released=b.release_owner and not reason,error=reason))

    def on_legacy(self,f):
        i=f.can_id-0x600
        if i in self.raw and f.data_len==8 and f.data[0]==0x40 and f.data[1]==0x0a:
            response=CanFrame(can_id=0x580+i,data_len=8)
            response.data[0:5]=[0x41,0x0a,0x10,0,7]
            self.publish_rx(response)
        elif i in self.raw and f.data_len==8 and f.data[0]==0x60:
            response=CanFrame(can_id=0x580+i,data_len=8)
            response.data[0]=1
            version=b'1.17.12' if i==self.ids[0] else b'1.17.13'
            for j,v in enumerate(version):response.data[j+1]=v
            self.publish_rx(response)
        elif not self.owner:
            self.apply(f)


def main():
    rclpy.init()
    n=FakeCan()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
