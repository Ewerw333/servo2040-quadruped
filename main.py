import sys
import time
import uselect
from servo import Servo, servo2040
from pimoroni import Analog, AnalogMux

cur_adc = Analog(
    servo2040.SHARED_ADC,
    servo2040.CURRENT_GAIN,
    servo2040.SHUNT_RESISTOR,
    servo2040.CURRENT_OFFSET,
)
mux = AnalogMux(servo2040.ADC_ADDR_0, servo2040.ADC_ADDR_1, servo2040.ADC_ADDR_2)

update_messages = True

# (min_deg, max_deg, trim_offset, inverted, home_deg, degree adjust scale rear is where battery connects
SERVO_CONFIG = [
    # Front Right Leg
    (-55.0, 60, 0.0, False, 0.0, 1), #Hip Joint
    (-90, 80.0, -7, True, -80, 1), #Thigh Joint
    (-90.0, 90.0, -17, False, 75, 1), #Knee Joint
    (-75.0, 90.0, 20, True, 10, 1), #Ankle Joint
    # Rear Right Leg
    (-55.0, 60, 0.0, False, 0.0, 1), #Hip Joint
    (-90, 80.0, 0, False, -80, 1), #Thigh Joint
    (-90.0, 90.0, 10, True, 75, 1), #Knee Joint
    (-75.0, 90.0, 10, False, 20, 1), #Ankle Joint
    # Rear Left Leg
    (-55.0, 60, 0.0, False, 0.0, 1), #Hip Joint
    (-90, 80.0, -20, True, -80, 1), #Thigh Joint
    (-90.0, 90.0, -20, False, 75, 1), #Knee Joint
    (-75.0, 90.0, 0, True, 0, 1), #Ankle Joint
    # Front Left Leg
    (-55.0, 60, 0.0, False, 0.0, 1), #Hip Joint
    (-90, 80.0, 0, False, -80, 1), #Thigh Joint
    (-90.0, 90.0, 0, True, 75, 1), #Knee Joint
    (-75.0, 90.0, 0, False, 10, 1), #Ankle Joint
]

ACTIVE_SERVO_CHANNELS_COUNT = len(SERVO_CONFIG)
servos = [Servo(i) for i in range(ACTIVE_SERVO_CHANNELS_COUNT)]

LOOP_DT_MS = 20
min_speed_dps = 50
speed_dps = 250.0
max_speed_dps = 600.0

clamp = False

current_deg = [cfg[4] for cfg in SERVO_CONFIG]
target_deg = [cfg[4] for cfg in SERVO_CONFIG]
known = [False] * ACTIVE_SERVO_CHANNELS_COUNT

def clamp_angle(idx, deg):
    min_d, max_d, _, _, _, _ = SERVO_CONFIG[idx]
    return max(min_d, min(max_d, deg))

def write_hw(idx, deg):
    _, _, trim, inverted, _, scale = SERVO_CONFIG[idx]
    phys_deg = ((-deg if inverted else deg) * scale) + trim
    servos[idx].value(phys_deg)

def set_target(idx, deg):
    clamped = clamp_angle(idx, deg)
    target_deg[idx] = clamped
    if not clamp:
        current_deg[idx] = clamped
        known[idx] = True
        write_hw(idx, clamped)

def update_message(msg):
    if(update_messages):
        print(msg)

poller = uselect.poll()
poller.register(sys.stdin, uselect.POLLIN)
running = True
last_ms = time.ticks_ms()

try:
    while running:
        if poller.poll(0):
            line = sys.stdin.readline().strip()
            if line:
                parts = line.split(",")
                cmd = parts[0].strip().upper()
                try:
                    if cmd == "EXIT":
                        running = False

                    elif cmd == "CLAMP" and len(parts) == 2 and parts[1].strip() in ("0", "1"):
                        clamp = (parts[1].strip() == "1")
                        if clamp:
                            if not all(known):
                                update_message("HOMING AND CLAMPING SPEED")
                                for i in range(ACTIVE_SERVO_CHANNELS_COUNT):
                                    home = clamp_angle(i, SERVO_CONFIG[i][4])
                                    current_deg[i] = target_deg[i] = home
                                    known[i] = True
                                    write_hw(i, home)
                            else:
                                update_message("CLAMPING SPEED")
                            update_message(f"SPD:{speed_dps}")
                        else:
                            for i in range(ACTIVE_SERVO_CHANNELS_COUNT):
                                if known[i]:
                                    current_deg[i] = target_deg[i]
                                    write_hw(i, current_deg[i])
                            update_message("SPEED CLAMPING OFF")

                    elif cmd == "SPD" and len(parts) == 2:
                        spd = float(parts[1])
                        if min_speed_dps <= spd <= max_speed_dps:
                            speed_dps = spd
                            update_message(f"SPD:{spd}")
                        else:
                            print(f"ERR,SPD range {min_speed_dps}..{max_speed_dps}")

                    elif cmd == "SET" and len(parts) >= 3 and (len(parts) - 1) % 2 == 0:
                        moves = [(int(parts[i]), float(parts[i + 1])) for i in range(1, len(parts), 2)]
                        for idx, _ in moves:
                            if not (0 <= idx < ACTIVE_SERVO_CHANNELS_COUNT):
                                raise IndexError("Servo index out of range")
                        for idx, deg in moves:
                            set_target(idx, deg)
                            update_message(f"SET SERVO {idx},{deg}")

                    elif cmd == "ALL" and len(parts) == ACTIVE_SERVO_CHANNELS_COUNT + 1:
                        vals = [float(parts[i + 1]) for i in range(ACTIVE_SERVO_CHANNELS_COUNT)]
                        for i, deg in enumerate(vals):
                            set_target(i, deg)

                    elif cmd == "HOME":
                        for i in range(ACTIVE_SERVO_CHANNELS_COUNT):
                            set_target(i, SERVO_CONFIG[i][4])

                    elif cmd == "CUR":
                        mux.select(servo2040.CURRENT_SENSE_ADDR)
                        amps = cur_adc.read_current()
                        update_message(f"CUR,{amps:.3f}")

                    elif cmd == "EN":
                        if len(parts) == 2 and parts[1] in ("0", "1"):
                            if parts[1] == "1":
                                for s in servos:
                                    s.enable()
                                update_message("EN,SERVOS ENABLED")
                            else:
                                for s in servos:
                                    s.disable()
                                known = [False] * len(SERVO_CONFIG)
                                target_degree = [None] * len(SERVO_CONFIG)
                                update_message("EN,SERVOS DISABLED")
                                clamp = 0
                        else:
                            print("ERR,EN requires 0 or 1")

                    else:
                        print("ERR,Bad command:", line)

                except Exception as e:
                    print("ERR,", e)

        now = time.ticks_ms()
        if time.ticks_diff(now, last_ms) >= LOOP_DT_MS:
            last_ms = now
            if clamp:
                step = speed_dps * (LOOP_DT_MS / 1000.0)
                for i in range(ACTIVE_SERVO_CHANNELS_COUNT):
                    diff = target_deg[i] - current_deg[i]
                    if diff != 0.0:
                        current_deg[i] = target_deg[i] if abs(diff) <= step else current_deg[i] + (step if diff > 0 else -step)
                        write_hw(i, current_deg[i])

finally:
    for s in servos:
        s.disable()
    print("Program exited successfully servos disabled")
