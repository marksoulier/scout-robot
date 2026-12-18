import time, rclpy, numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import Image, Imu
rclpy.init(); n=Node("claude_rs_check"); c={}; last={}
def sub(t, T):
    c[t]=0
    def cb(m): c[t]+=1; last[t]=m
    n.create_subscription(T, t, cb, Q)
sub("/camera/color/image_raw", Image); sub("/camera/depth/image_rect_raw", Image)
sub("/camera/aligned_depth_to_color/image_raw", Image); sub("/camera/imu", Imu)
t=time.time()
while time.time()-t<5: rclpy.spin_once(n, timeout_sec=0.05)
for k,v in c.items(): print(f"{k:45s} {v/5:5.1f} Hz")
d=last.get("/camera/depth/image_rect_raw")
if d:
    a=np.frombuffer(d.data,dtype=np.uint16).reshape(d.height,d.width).astype(float)/1000
    h,w=a.shape; ctr=a[h//2-20:h//2+20, w//2-20:w//2+20]; v=a[a>0]
    print(f"depth {d.width}x{d.height}: center {np.median(ctr[ctr>0]) if (ctr>0).any() else 0:.2f} m, valid {100*v.size/a.size:.0f}%, range {v.min():.2f}-{v.max():.2f} m")
i=last.get("/camera/imu")
if i: print(f"imu accel ({i.linear_acceleration.x:.2f},{i.linear_acceleration.y:.2f},{i.linear_acceleration.z:.2f}) m/s2")
