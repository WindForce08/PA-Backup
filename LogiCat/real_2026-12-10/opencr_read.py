# OpenCR(ID 200) 제어표 읽기만 — 쓰기 명령 없음. 2026-12-10
# Pi 에서: source /opt/ros/lyrical/setup.bash; source ~/LogiCat/install/setup.bash; python3 opencr_read.py
import math, struct, sys
from dynamixel_sdk import PortHandler, PacketHandler
port = PortHandler("/dev/ttyACM0"); pk = PacketHandler(2.0)
if not port.openPort() or not port.setBaudRate(1000000): sys.exit("포트를 못 엶")
def rd(addr, n):
    data, res, err = pk.readTxRx(port, 200, addr, n)
    if res != 0: sys.exit(f"읽기 실패 {addr}: {pk.getTxRxResult(res)}")
    return bytes(data)
a = rd(0, 60); b = rd(120, 60); c = rd(199, 147)
u8 = lambda buf, base, addr: buf[addr - base]
i16 = lambda buf, base, addr: struct.unpack_from('<h', buf, addr - base)[0]
i32 = lambda buf, base, addr: struct.unpack_from('<i', buf, addr - base)[0]
f32 = lambda buf, base, addr: struct.unpack_from('<f', buf, addr - base)[0]
port.closePort()
print("model", struct.unpack_from('<H', a, 0)[0], "| millis", i32(a, 0, 10))
print("connect_ROS2", u8(a, 0, 15), "| connect_manipulator", u8(a, 0, 16), "| connect_wheels", u8(b, 120, 148))
print("torque_wheels", u8(b, 120, 149), "| torque_joints", u8(c, 199, 199))
print(f"battery_voltage raw {i32(a,0,42)} / float {f32(a,0,42):.2f} | percentage raw {i32(a,0,46)} / float {f32(a,0,46):.1f}")
off = [math.pi/2, 0.0, 0.0, -0.733]; rest = [0.0, -2.05, 1.50, 0.62]
print("관절   tick   tick각도(deg)  team관절각(rad)  쉼자세(rad)  차이(deg)   전류raw  목표전류raw  프로파일속도")
for j in range(4):
    t = i32(c, 199, 224 + 4*j); q = (t - 2048) * math.pi / 2048 - off[j]
    print(f"joint{j+1} {t:6d} {math.degrees((t-2048)*math.pi/2048):10.1f} {q:14.3f} {rest[j]:12.2f} {math.degrees(q-rest[j]):10.1f} "
          f"{i16(c,199,264+2*j):9d} {i16(c,199,332+2*j):11d} {i32(c,199,308+4*j):10d}")
t = i32(c, 199, 240)
print(f"gripper tick {t} ({math.degrees((t-2048)*math.pi/2048):.1f} deg) | 전류raw {i16(c,199,272)} | 목표전류raw {i16(c,199,340)} | 프로파일속도 {i32(c,199,324)}")
print(f"wheels tick L {i32(b,120,136)} R {i32(b,120,140)} | 속도 L {i32(b,120,128)} R {i32(b,120,132)} | 전류 L {i32(b,120,120)} R {i32(b,120,124)}")
