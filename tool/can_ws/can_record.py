'''
Author: CYUN && cyun@tju.enu.cn
Date: 2024-09-20 18:32:34
LastEditors: CYUN && cyun@tju.enu.cn
LastEditTime: 2024-09-26 17:09:33
FilePath: /undefined/home/nvidia/clamp_forklift_ws/tool/can_record.py
Description: 

Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
'''
import csv
import can

def read_can_and_save_to_csv(can_interface, csv_filename):
    # 打开 CAN 接口
    bus = can.interface.Bus(channel=can_interface, bustype='socketcan')

    # 打开 CSV 文件，准备写入数据
    with open(csv_filename, mode='w', newline='') as file:
        writer = csv.writer(file)
        # 写入 CSV 文件的头部
        writer.writerow(["Timestamp", "CAN ID", "DLC", "Data"])

        # 开始监听并记录 CAN 消息
        while True:
            try:
                # 读取 CAN 消息
                message = bus.recv()

                # 提取 CAN 消息信息
                timestamp = message.timestamp
                can_id = hex(message.arbitration_id)
                dlc = message.dlc
                data = ' '.join(f'{byte:02X}' for byte in message.data)

                # 写入 CSV 文件
                writer.writerow([timestamp, can_id, dlc, data])

                # 打印到控制台
                print(f"Timestamp: {timestamp}, CAN ID: {can_id}, DLC: {dlc}, Data: {data}")

            except KeyboardInterrupt:
                print("Terminating...")
                break

if __name__ == "__main__":
    can_interface = 'can0'  # 替换为你实际的 CAN 接口
    csv_filename = 'message_record_can0.csv'
    read_can_and_save_to_csv(can_interface, csv_filename)
