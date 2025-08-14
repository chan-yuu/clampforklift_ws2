import subprocess
import time


def is_program_running(program_name):
    """
    检查指定程序是否正在运行。

    通过执行系统命令来查找包含指定程序名的进程数量，以此判断程序是否正在运行。
    如果找到的进程数量大于0，则表示程序正在运行，返回True；否则返回False。

    参数:
    program_name (str): 要检查的程序名称（通常是进程名或者相关的启动文件名等）。

    返回:
    bool: 如果程序正在运行返回True，否则返回False。
    """
    try:
        result = subprocess.check_output(f"ps -ef | grep {program_name} | grep -v grep | wc -l", shell=True)
        count = int(result.decode('utf-8').strip())
        return count > 0
    except subprocess.CalledProcessError as e:
        # 打印异常信息，方便排查问题
        print(f"检查程序运行状态时出现错误: {e}")
        return False


def start_button_clicked():
    """
    点击启动按钮后执行的函数，用于检查多个节点程序是否正在运行，并构建对应的状态字典。
    """
    # 需要检查的程序
    node_names_to_check = [
        "sim.launch",
        "fusion_pointclouds.launch",
        "location_ndt_gps.launch",
        "camera_node.launch",
        "fusion_pointclouds.launch",
        "run_hybrid_a_star.launch",
        "vehicle_control.launch",
        "smach_fork.launch",
        "v2n.launch"
    ]

    sim_status = is_program_running("sim.launch")
    fusion_pointclouds_status = is_program_running("fusion_pointclouds.launch")
    location_ndt_gps_status = is_program_running("location_ndt_gps.launch")
    camera_node_status = is_program_running("camera_node.launch")
    lidar_camera_det_status = is_program_running("lidar_camera_det.launch")
    run_hybrid_a_star_status = is_program_running("run_hybrid_a_star.launch")
    vehicle_control_status = is_program_running("vehicle_control.launch")
    smach_fork_status = is_program_running("smach_fork.launch")
    v2n_status = is_program_running("v2n.launch")

    driverless_state = {
        "timestamp": int(time.time()),
        "sim": sim_status,
        "fusion_pointclouds": fusion_pointclouds_status,
        "location_ndt_gps": location_ndt_gps_status,
        "camera_node": camera_node_status,
        "lidar_camera_det": lidar_camera_det_status,
        "run_hybrid_a_star": run_hybrid_a_star_status,
        "vehicle_control": vehicle_control_status,
        "smach_fork": smach_fork_status,
        "v2n": v2n_status
    }

    print(driverless_state)


if __name__ == "__main__":
    start_button_clicked()
    