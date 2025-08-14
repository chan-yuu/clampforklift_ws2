
#!/bin/bash

# 创建 pip 配置文件目录
mkdir -p ~/.pip

# 写入清华源配置到 pip.conf 文件
cat > ~/.pip/pip.conf <<EOL
[global]
index-url = https://pypi.tuna.tsinghua.edu.cn/simple
EOL

echo -e "\033[32mPip source changed to Tsinghua mirror successfully!\033[0m"

# 把下命令添加到 ~/.bashrc 文件中，使其在每次登录shell时生效
# export https_proxy=http://127.0.0.1:7890 http_proxy=http://127.0.0.1:7890 all_proxy=socks5://127.0.0.1:7890
