#!/usr/bin/expect -f
# 设置超时时间
set timeout -1
# 启动 sudo apt autoremove 命令
spawn sudo apt autoremove
# 等待 "password" 提示
expect "nvidia 的密码："
# 替换 [your_username] 为你的系统用户名
# 提供密码
send -- "q\r"
# 交云交互模式，等待命令执行完成
interact