import time
import math
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# ================= KONFIGURASI =================
MAX_SPEED       = 10.0
KICK_DIST       = 0.4
ANGLE_THRESHOLD = 0.15
GOAL_NEAR       = 2.2
KEEPER_CHAIN    = 1.2
HOME_OFFSET     = 0.8
WHEEL_BASE      = 0.3
KP_LINEAR       = 4.0
KP_ANGULAR      = 6.0
# ===============================================

def get_robot_yaw(sim, handle):
    m = sim.getObjectMatrix(handle, -1)
    return math.atan2(m[4], m[0])

def set_wheels(sim, left, right, vl, vr):
    if left != -1 and right != -1:
        sim.setJointTargetVelocity(left, vl)
        sim.setJointTargetVelocity(right, vr)

def lw_to_wheels(v_lin, v_ang):
    wl = v_lin - v_ang * WHEEL_BASE / 2.0
    wr = v_lin + v_ang * WHEEL_BASE / 2.0
    return max(-MAX_SPEED, min(MAX_SPEED, wl)), max(-MAX_SPEED, min(MAX_SPEED, wr))

def control_keeper(sim, goal_h, ball_h):
    robot_h = sim.getObject('/Robot_Pemain')
    if robot_h == -1: return
    left = sim.getObject('/Robot_Pemain/Pemain_LeftMotor')
    right = sim.getObject('/Robot_Pemain/Pemain_RightMotor')
    if left == -1 or right == -1: return

    rpos = sim.getObjectPosition(robot_h, -1)
    gpos = sim.getObjectPosition(goal_h, -1)
    bpos = sim.getObjectPosition(ball_h, -1)
    yaw = get_robot_yaw(sim, robot_h)

    d_ball_goal = math.hypot(bpos[0]-gpos[0], bpos[1]-gpos[1])
    d_keeper_goal = math.hypot(rpos[0]-gpos[0], rpos[1]-gpos[1])

    if d_ball_goal < GOAL_NEAR:
        dx = bpos[0] - rpos[0]
        dy = bpos[1] - rpos[1]
        dist_ball = math.hypot(dx, dy)
        ang_ball = math.atan2(dy, dx)
        err = ang_ball - yaw
        err = math.atan2(math.sin(err), math.cos(err))

        if dist_ball < KICK_DIST:
            v_lin = MAX_SPEED
            v_ang = 0.0
        elif abs(err) > ANGLE_THRESHOLD:
            v_lin = 0.0
            v_ang = KP_ANGULAR * err
        else:
            v_lin = min(MAX_SPEED, KP_LINEAR * dist_ball)
            v_ang = KP_ANGULAR * err

        if d_keeper_goal > KEEPER_CHAIN:
            rad_x = (gpos[0] - rpos[0]) / d_keeper_goal
            rad_y = (gpos[1] - rpos[1]) / d_keeper_goal
            proj = math.cos(yaw)*rad_x + math.sin(yaw)*rad_y
            if proj > 0:
                v_lin = max(0, v_lin - proj * KP_LINEAR)
            v_lin = max(0, min(MAX_SPEED*0.5, v_lin))
    else:
        dxb = bpos[0] - gpos[0]
        dyb = bpos[1] - gpos[1]
        dist_ball_goal = math.hypot(dxb, dyb)
        if dist_ball_goal < 0.01:
            tx = gpos[0] + HOME_OFFSET
            ty = gpos[1]
        else:
            dir_x = dxb / dist_ball_goal
            dir_y = dyb / dist_ball_goal
            tx = gpos[0] + dir_x * min(HOME_OFFSET, KEEPER_CHAIN*0.7)
            ty = gpos[1] + dir_y * min(HOME_OFFSET, KEEPER_CHAIN*0.7)

        d_target = math.hypot(tx - rpos[0], ty - rpos[1])
        ang_target = math.atan2(ty - rpos[1], tx - rpos[0])
        err = ang_target - yaw
        err = math.atan2(math.sin(err), math.cos(err))

        if d_target < 0.15:
            ang_ball = math.atan2(bpos[1]-rpos[1], bpos[0]-rpos[0])
            err = ang_ball - yaw
            err = math.atan2(math.sin(err), math.cos(err))
            v_lin = 0.0
            v_ang = KP_ANGULAR * err
        else:
            v_lin = min(MAX_SPEED*0.6, KP_LINEAR * d_target)
            v_ang = KP_ANGULAR * err

    vl, vr = lw_to_wheels(v_lin, v_ang)
    set_wheels(sim, left, right, vl, vr)

def control_striker(sim, robot_path, ball_h, goal_h):
    robot_h = sim.getObject(robot_path)
    if robot_h == -1: return
    if 'Lawan_01' in robot_path:
        left = sim.getObject(f'{robot_path}/Lawan1_LeftMotor')
        right = sim.getObject(f'{robot_path}/Lawan1_RightMotor')
    elif 'Lawan_02' in robot_path:
        left = sim.getObject(f'{robot_path}/Lawan2_LeftMotor')
        right = sim.getObject(f'{robot_path}/Lawan2_RightMotor')
    else:
        left = sim.getObject(f'{robot_path}/leftMotor')
        right = sim.getObject(f'{robot_path}/rightMotor')
    if left == -1 or right == -1: return

    rpos = sim.getObjectPosition(robot_h, -1)
    bpos = sim.getObjectPosition(ball_h, -1)
    gpos = sim.getObjectPosition(goal_h, -1)
    yaw = get_robot_yaw(sim, robot_h)

    dx_b = bpos[0] - rpos[0]
    dy_b = bpos[1] - rpos[1]
    dist_b = math.hypot(dx_b, dy_b)
    ang_b = math.atan2(dy_b, dx_b)
    err_b = ang_b - yaw
    err_b = math.atan2(math.sin(err_b), math.cos(err_b))

    dx_g = gpos[0] - rpos[0]
    dy_g = gpos[1] - rpos[1]
    ang_g = math.atan2(dy_g, dx_g)
    err_g = ang_g - yaw
    err_g = math.atan2(math.sin(err_g), math.cos(err_g))

    if dist_b >= KICK_DIST:
        if abs(err_b) > ANGLE_THRESHOLD:
            v_lin = 0.0
            v_ang = KP_ANGULAR * err_b
        else:
            v_lin = min(MAX_SPEED, KP_LINEAR * dist_b)
            v_ang = KP_ANGULAR * err_b
    else:
        if abs(err_g) > ANGLE_THRESHOLD:
            v_lin = 0.0
            v_ang = KP_ANGULAR * err_g
        else:
            v_lin = MAX_SPEED
            v_ang = 0.0

    vl, vr = lw_to_wheels(v_lin, v_ang)
    set_wheels(sim, left, right, vl, vr)

def main():
    client = RemoteAPIClient()
    sim = client.getObject('sim')
    sim.startSimulation()
    goal_h = sim.getObject('/Gawang_Putih')
    ball_h = sim.getObject('/Bola_Merah')
    try:
        while True:
            control_keeper(sim, goal_h, ball_h)
            control_striker(sim, '/Robot_Lawan_01', ball_h, goal_h)
            control_striker(sim, '/Robot_Lawan_02', ball_h, goal_h)
            time.sleep(0.05)
    except KeyboardInterrupt:
        sim.stopSimulation()

if __name__ == '__main__':
    main()