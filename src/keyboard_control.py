from bimanual import SingleArm
from typing import Dict, Any
import numpy as np
import time
import curses

arm_config: Dict[str, Any] = {
    "can_port": "can1",
    "urdf_name": "a5.urdf",
}
single_arm = SingleArm(arm_config)
STEP = 0.002
ROTATE_STEP = 0.01

def keyboard_control(stdscr):

    curses.curs_set(0)  # 不显示光标
    stdscr.nodelay(1)   # 设置为非阻塞模式
    stdscr.timeout(10)  # 设置读取键盘的超时
    global target_pose
    curses.mousemask(0)  # 禁用鼠标事件
    xyzrpy = np.zeros(6)
    gripper =0
    # “热爱无需多言"
    big_text = [
        "  AAAAA        RRRRR         X   X     ",
        " A     A       R    R         X X      ",
        " AAAAAAA       RRRRR           X       ",
        " A     A       R  R           X X      ",
        " A     A       R   RR        X   X     ",
        " A     A       R    R       X     X    "
    ]
    
    while True:
        key = stdscr.getch()  # 获取键盘输入
        stdscr.clear()
        # 对每个返回值中的元素进行格式化
        ee_pose = single_arm.get_ee_pose_xyzrpy()
        joint_pos = single_arm.get_joint_positions()
        joint_vel = single_arm.get_joint_velocities()
        joint_curr = single_arm.get_joint_currents()

        # 格式化并显示
        stdscr.addstr(0, 0, f"EE_POSE: [{' '.join([f'{val:.3f}' for val in ee_pose])}]")
        stdscr.addstr(2, 0, f"JOINT_POS: [{' '.join([f'{val:.3f}' for val in joint_pos])}]")
        stdscr.addstr(4, 0, f"JOINT_VEL: [{' '.join([f'{val:.3f}' for val in joint_vel])}]")
        stdscr.addstr(6, 0, f"JOINT_CURR: [{' '.join([f'{val:.3f}' for val in joint_curr])}]")
        
        if key == ord('q'):  # 按 'q' 退出程序
            break
        if key == -1:  # 按 'q' 退出程序
            continue     
        elif key == ord('g'): 
            single_arm.gravity_compensation()
            value=single_arm.get_ee_pose_xyzrpy()

        elif key == ord('w'): 
            xyzrpy[0] += STEP  # 机械臂前移
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == ord('s'): 
            xyzrpy[0] -= STEP  # 机械臂后移
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == ord('a'):
            xyzrpy[1] += STEP  # 机械臂左移
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == ord('d'):  
            xyzrpy[1] -= STEP  # 机械臂右移
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == curses.KEY_UP: 
            xyzrpy[2] += STEP  # 机械臂上移
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == curses.KEY_DOWN: 
            xyzrpy[2] -= STEP  # 机械臂下移
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == curses.KEY_LEFT: 
            xyzrpy[1] += STEP  # 机械臂左移
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)  
        elif key == curses.KEY_RIGHT: 
             xyzrpy[1] -= STEP  # 机械臂右移
             single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)  
        elif key == ord('j'): 
            xyzrpy[5] += ROTATE_STEP  # 机械臂yaw减少
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == ord('l'): 
            xyzrpy[5] -= ROTATE_STEP  # 机械臂yaw增加
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == ord('n'): 
            xyzrpy[3] += ROTATE_STEP  # 机械臂roll增加
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == ord('m'): 
            xyzrpy[3] -= ROTATE_STEP  # 机械臂roll减少
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == ord('k'): 
            xyzrpy[4] += ROTATE_STEP  # 机械臂pitch增加
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == ord('i'): 
            xyzrpy[4] -= ROTATE_STEP  # 机械臂pitch减少
            single_arm.set_ee_pose_xyzrpy(xyzrpy=xyzrpy)
        elif key == ord('c'): 
            single_arm.set_gripper_pos(0)
            # if 0>=gripper>=-3.14:
            #     gripper -= 0.2  # 闭合
            #     single_arm.set_gripper_pos(pos=gripper)
        elif key == ord('v'): 
            single_arm.set_gripper_pos(-3.14)
            # print("="*40)
            # if -3.14<= gripper <= 0:
            #     gripper += 0.2  # 张开
            #     single_arm.set_gripper_pos(pos=gripper)
        elif key == ord('r'): 
            xyzrpy = np.zeros(6)
            single_arm.go_home()
            print('回到原点\n')
        else:
            stdscr.addstr(0, 0, f"ILLEGAL KEY!!! Please input legal key")
        time.sleep(0.01)
        # height, width = stdscr.getmaxyx()

        # 更新屏幕显示当前目标位姿
        # stdscr.addstr(0, 0, f"Current Target Pose: {xyzrpy}")
        # for i, line in enumerate(big_text):
        #     stdscr.addstr(height // 2 - 3 + i, (width - len(line)) // 2, line)

        # stdscr.refresh()


# def test_single_arm(single_arm: SingleArm, duration: float = 10.0, dt: float = 0.01):
#     #single_arm.go_home()
#     while(1):

#         #################
#         #positions = [0.1, 0.1, -0.1, 0.1, 0.1, 0.1]  # 指定每个关节的位置
#         #joint_names = ["joint1", "joint2", "joint3","joint4", "joint5", "joint6"]  # 对应关节的名称
#         #success = single_arm.set_joint_positions(positions=positions, joint_names=joint_names)        
#         #single_arm.set_gripper_pos(-3.14)

#         #################
#         for i in range(100):
#             position = np.array([0.0, 0.0, 0.001*i])  # x, y, z 位置
#             quaternion = np.array([1.0, 0.0, 0.0, 0.0])  # 四元数表示方向
#             single_arm.set_ee_pose(pos=position, quat=quaternion)
#             time.sleep(0.1)
#         for i in range(100):
#             position = np.array([0.0, 0.0, 0.001*(100-i)])  # x, y, z 位置
#             quaternion = np.array([1.0, 0.0, 0.0, 0.0])  # 四元数表示方向
#             single_arm.set_ee_pose(pos=position, quat=quaternion)
#             time.sleep(0.1)
#         single_arm.set_gripper_pos(-1)

        ################# pos control
        # xyzrpy = np.array([0.0, 0.0, 0.03,0.0, 0.0, 0.0])  # x, y, z 位置
        # single_arm.set_ee_pose_xyzrpy(xyzrpy)
        # #####(0 ,-3.14)
        # single_arm.set_gripper_pos(-1)

        #################MIT joint control
        # single_arm.mit_joint_control(1,150,1,0,0,0)
        # single_arm.mit_joint_control(2,150,1,0,0,0)
        # single_arm.mit_joint_control(3,150,1,0,0,0)
        # single_arm.mit_joint_control(4,30,1,0,0,0)
        # single_arm.mit_joint_control(5,15,1,0,0,0)
        # single_arm.mit_joint_control(6,15,1,0,0,0)
        # single_arm.mit_joint_control(7,3,0.1,-1,0,0)


        #################
        # single_arm.gravity_compensation()

        #################
        # print(single_arm.get_ee_pose_xyzrpy())
        # print(single_arm.get_joint_positions())
        # print(single_arm.get_joint_velocities())
        # print(single_arm.get_joint_currents())
        # print(single_arm.get_ee_pose()) 

        
if __name__ == "__main__":
    curses.wrapper(keyboard_control)
