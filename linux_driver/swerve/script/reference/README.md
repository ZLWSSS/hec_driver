# 四舵轮速度控制

## 网线实时动画

NUC 的 preview.py 独立读取手柄，复用 Pad 和 WheelSolver，仅向 SWERVE_PREVIEW 发布四轮角度、转速和底盘指令，不发 CHASSIS_CMD，不打开 USB。预览使用限速转向、上层速度规划和 config.json 里的几何尺寸，未标定轮位仅作 ±90° 预览。切勿同时运行实车手柄发布程序。当前两台机器已部署，关闭浏览器后可双击本机 预览.cmd 重开。仅本机可访问 http://127.0.0.1:8765/ 。

NUC 重启后在 ~/hec_link 中执行以下命令。路由只用于这个组播地址。首次部署或修改消息结构时运行 `lcm-gen -p wheel_preview_t.lcm` 并将生成的 wheel_preview_t.py 同步到本机。

```sh
cd ~/hec_link
sudo ip route replace 239.255.76.68/32 dev enp2s0 src 192.168.123.66
nohup python3 -u preview.py >preview.log 2>&1 </dev/null & echo $! >preview.pid
```

NUC 上用 `ps -p "$(cat preview.pid)" -o pid,args` 核实进程为 preview.py 后可用 `kill "$(cat preview.pid)"` 停止发布。Windows 端 viewer.py 通过 192.168.123.1 加入组播，接收 LC02 短帧，使用 LCM 生成的类型解码。300 ms 无新帧时界面显示离线。

### 速度和动画参数

- steer_max_deg_s 默认 180°/s，filter_tau_s 仅作用于转角，默认 0.06 s。G474 的转向速度换算暂用 65536 inc/rev 和 5:1，接 V1.0 时需核实这两个参数。
- 手柄在上层规划速度。解算保留转向误差余弦补偿和整车限幅，直接输出行走速度，不再低通。G474 不覆盖行走轴 0x6083/0x6084。Windows 按 rpm × 2π / 60 积分显示胎纹，展示的是指令而非实测运动。
- 实车为 V1.0。preview_max_rpm 的 300 rpm 仅作预览满量程，未经 V1.0 铭牌确认。实车 max_rpm 单独配置，当前 5 rpm。
- 修改 config.json 后重启 preview.py 生效。若使用独立的 gamepad.py --send，使用实车 max_rpm。

## 手柄到四轮的预览

在 NUC 的 `~/hec_link` 目录用两个终端运行。预览进程不打开 USB，手柄会发布真实的 CHASSIS_CMD，勿同时启动实车控制进程。

```sh
# 终端一
python3 chassis.py --preview config.json
# 终端二
python3 gamepad.py --send
```

摇杆居中后按住 LB 再推杆。输出依次为左前、右前、左后、右后，角度相对车头，转速是带符号的行走电机 rpm。预览假设舵轮下一周期已转到目标。未标定的轮只在预览中假设正前方为 0、可用范围 ±90°。前后和左右中心距分别在 config.json 的 wheelbase_m 和 track_m 修改，分别为 0.610 m、0.330 m。

### 转向换侧

前后、左右转向轴中心距分别为 610 mm、330 mm。机械范围未实测，预览采用 ±90°。横移越过边界不超过 limit_margin_deg（默认 4°）时允许保持原侧限位，按目标方向在轮轴上的投影给速度，存在最多 4° 的方向偏差。超过 120° 的大幅换侧要求持续 flip_confirm_s（默认 0.10 s），确认期间对应轮目标速度为零。持续越过容差后需要在机械限位内转向，无法保证所有方向都无换侧。

## G474 单轮零速保持

两颗 G474 都需使用带位置保持的同版固件。NUC 只下发各轮转向位置和行走速度。使能时，每路 G474 先向行走轴写入零速，实测转速在约 ±0.1 rpm 内持续约 80 ms 后，读取该行走轴的 0x6063，将该值作为绝对位置目标写入一次。转向目标仍然更新。非零速度请求先恢复零速的速度模式，再下发最新速度。保持期间不会重新捕获位置。

松开 LB 或按 B 后手柄进程持续发送零速。失去使能时退出保持并请求零速。该功能依赖供电和驱动器正常响应。终端 hold 四项表示各轮的保持触发写入已获 SDO 应答，不能证明实际无位移。首次接电机须核对行走轴是否接受带使能切换模式、绝对位置触发和退出动作。

## 无电机单路联调

关闭其他占用 USB 的程序，确认当前用户能读写 1111:2222。运行 `python3 link_test.py 3000`，只需要 PyUSB 和 libusb。程序始终发送零使能、零目标，两颗 G474 的序号最高位不同。SPI3 对应左前和右前，SPI1 对应左后和右后。单颗 G474 时只有对应通道应持续返回不同序号。检查 timeouts、bad 和 wrong slot 是否为零。matches 是本轮已发序号的回包次数，distinct 是去重后的序号数，lag 以写入次数为单位。

H7 将缺失通道清零，单路测试程序可独立校验各路。正式的 chassis.py 仍要求两路完整反馈。SPI4 不参与本版通讯。

## 手柄联调

先单独接手柄，在本目录运行 `python3 gamepad.py`。默认只在终端预览，不需要 LCM 或通讯板。默认设备为 `/dev/input/js0`，可用 `ls /dev/input/js*` 查看，使用 `--device /dev/input/js1` 切换。需要当前用户有读取权限。

1. 查看 axes 和 pressed，默认左摇杆上下、左右、右摇杆左右的编号依次为 1、0、3，LB、RB、B 依次为 4、5、1。如果右摇杆水平轴是 2，预览和正式运行都加 `--axes 1 0 2`。按键编号可用 `--buttons 4 5 1` 改写。
2. 摇杆居中后按住 LB，确认 armed 为 True。左杆向前应为 vx 正，向左为 vy 正，右杆向左为 wz 正。松开 LB 或按 B 立即给零速，再次操作需回中并重新按 LB。B 是软件停车，不会切断使能。
3. 完成下方固件、只读反馈和 config.json 标定后，终端一运行 `python3 chassis.py --drive config.json`，终端二运行 `python3 gamepad.py --send`。只保留一个 CHASSIS_CMD 发布者。首次居中按住 LB 后以 50 Hz 发布，等四个 ready 都为 1 再推杆。松开 LB 后持续发布零速，Ctrl+C 退出。

两档平移速度由轮径、传动比和转速上限换算，普通档取 normal_fraction，RB 档取全量。自转按 yaw_rad_s 两档和可用轮速共同限制。摇杆有 8% 死区和速度斜坡。底盘仍按 max_rpm 限速，按默认轮径和直驱换算，5 rpm 直行约 0.037 m/s。无线接收器若断联后仍保留设备且没有上报松键，程序无法从静止的事件流判断断联。首次架空测试时请核实这一行为。

## 底盘接线和启动

烧录 H750 的 Debug Internal 和前两颗 G474 的 Release Internal。第三颗保持原样。
两颗 G474 使用同一固件。按 H750 SPI3 的 CAN1、CAN2，再到 SPI1 的 CAN1、CAN2 接左前、右前、左后、右后。每路行走 ID 1、转向 ID 2，Classic CAN 1 Mbps。确认驱动器使用经典帧，V2.1 的 0x2F81:01 还列有 FD 选项。这里沿用 GD32 工程的 SDO，不写入永久参数。

在 NUC 本目录运行，需要 Python 3、PyUSB、libusb、LCM Python 绑定及 lcm-gen。先退出原 USB 进程并确认当前用户有 USB 接口权限。

```sh
lcm-gen -p swerve.lcm
python3 chassis.py
```

上电默认仅读取转向位置 0x6063 和行走速度 0x606C。确认四个 samples 持续增加。显示的 ready 指已完成使能写入，初次只读时为 0。若没有反馈，先检查 SPI 顺序、节点 ID、帧格式和波特率。

将车轮架空，核对正前方位置。config.json 的 wheelbase_m、track_m 为转向轴中心距，单位米。wheels 每行依次是正前方计数、可用最小计数、可用最大计数、转向符号、行走符号。使用实测且留有机械余量的绝对计数区间，符号取 1 或 -1。当前支持不跨 ±180° 回绕点的区间。手册 V2.1 第 50 页规定转向位置一圈 65536，速度换算才用 5 倍。轮径暂按 5.5 英寸，行走按直驱，试车上限 5 rpm。

```sh
python3 chassis.py --drive config.json
```

CHASSIS_CMD 使用 chassis_cmd_t，建议 50 Hz，vx 向前、vy 向左（m/s）、wz 逆时针（rad/s）。先发零速，确认 CHASSIS_STATE 四个 ready 均为 1。以下示例在另一个终端运行，只发零速。

```sh
python3 - <<'PY'
import lcm, time
from chassis_cmd_t import chassis_cmd_t
lc = lcm.LCM()
cmd = chassis_cmd_t()
for _ in range(100):
    lc.publish("CHASSIS_CMD", cmd.encode())
    time.sleep(0.02)
PY
```

四轮反馈顺序与接线顺序一致。speed_raw 乘 1875 / (512 × 4096) 得到行走电机 rpm。任何一轮无合法转角时四轮速度目标置零。LCM 超过 200 ms 无新指令或 G474 超过 150 ms 未收到新序号时请求零速。停止写入后驱动器仍可能处于使能状态。没有驻车锁定和故障管理。离线测试运行 python3 -m unittest -v。



