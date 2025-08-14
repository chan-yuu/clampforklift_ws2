import subprocess
import os

# 定义每个分割文件的大小（以字节为单位，这里设置为1GB）
split_size = 100 # MB

# 定义初始的文件名后缀
file_suffix = 0
# 定义基础的命令
base_command = "rosbag record -a"

while True:
    # 生成当前分割文件的文件名
    file_name = f"rosbag_{file_suffix}.bag"
    # 构建完整的命令，添加分割选项
    command = f"{base_command} --split --size={split_size} -O {file_name}"
    print(f"Executing command: {command}")
    try:
        # 执行命令
        subprocess.run(command, shell=True, check=True)
    except subprocess.CalledProcessError as e:
        print(f"Error occurred while running the command: {e}")
        break

    file_suffix += 1