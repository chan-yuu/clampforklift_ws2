import csv
import can
import time

def send_can_messages_from_csv(csv_file, can_interface):
    # 打开 CAN 接口
    bus = can.interface.Bus(can_interface, bustype='socketcan')

    # 打开 CSV 文件并读取内容
    with open(csv_file, 'r') as file:
        reader = csv.DictReader(file)
        for row in reader:
            # 获取 CAN 报文的 ID、DLC 和数据
            can_id = int(row['ID'], 16)  # 16 进制 ID
            dlc = int(row['DLC'])
            data = [int(byte, 16) for byte in row['Data'].split()]

            # 创建 CAN 报文
            message = can.Message(arbitration_id=can_id,
                                  data=data[:dlc],
                                  is_extended_id=False)

            # 发送 CAN 报文
            try:
                bus.send(message)
                print(f"Message sent on {can_interface}: {message}")
            except can.CanError:
                print("Message not sent")

            # 每个报文间隔一段时间
            time.sleep(0.1)

if __name__ == '__main__':
    csv_file = 'can_messages.csv'  # CSV 文件路径
    can_interface = 'vcan0'  # 虚拟 CAN 接口

    send_can_messages_from_csv(csv_file, can_interface)

