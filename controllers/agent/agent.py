from controller import Robot

MAX_SPEED = 6.28        # e-puck max wheel speed (rad/s)
OBSTACLE_THRESHOLD = 80.0

# e-puck proximity sensor layout (angles from front, clockwise):
#   ps0 ~10°  front-right      ps7 ~350° front-left
#   ps1 ~45°  right-front      ps6 ~315° left-front
#   ps2 ~90°  right            ps5 ~270° left
#   ps3 ~150° back-right       ps4 ~210° back-left
#
# Right-wall-follow priority (highest first):
#   1. Front blocked              → turn left in place
#   2. Right free (lost wall)     → arc right to re-acquire wall
#   3. Right blocked, front clear → go straight alongside wall

robot = Robot()
timestep = int(robot.getBasicTimeStep())

dist_sensors = []
for i in range(8):
    s = robot.getDevice(f"ps{i}")
    s.enable(timestep)
    dist_sensors.append(s)

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
for m in (left_motor, right_motor):
    m.setPosition(float("inf"))
    m.setVelocity(0.0)

emitter = robot.getDevice("emitter")
receiver = robot.getDevice("receiver")
receiver.enable(timestep)

# How many steps to remember recent right-wall contact
WALL_MEMORY_STEPS = 20
right_wall_timer = 0  # counts down after losing right-wall contact

while robot.step(timestep) != -1:
    ps = [s.getValue() for s in dist_sensors]

    front_blocked = ps[7] > OBSTACLE_THRESHOLD or ps[0] > OBSTACLE_THRESHOLD
    right_blocked = ps[1] > OBSTACLE_THRESHOLD or ps[2] > OBSTACLE_THRESHOLD
    wall_contact  = any(v > OBSTACLE_THRESHOLD for v in ps)

    if right_blocked:
        right_wall_timer = WALL_MEMORY_STEPS
    elif right_wall_timer > 0:
        right_wall_timer -= 1

    # Broadcast single state: 1 = wall contact, 0 = free
    emitter.send(bytes([int(wall_contact)]))

    # Drain incoming messages (no action taken yet)
    while receiver.getQueueLength() > 0:
        receiver.nextPacket()

    if front_blocked:
        # Turn left in place
        left_motor.setVelocity(-MAX_SPEED * 0.5)
        right_motor.setVelocity(MAX_SPEED * 0.5)
    elif not right_blocked and right_wall_timer > 0:
        # Right wall recently lost (corner) — arc right to re-acquire
        left_motor.setVelocity(MAX_SPEED)
        right_motor.setVelocity(MAX_SPEED * 0.3)
    else:
        # No wall context — go straight
        left_motor.setVelocity(MAX_SPEED)
        right_motor.setVelocity(MAX_SPEED)
