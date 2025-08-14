#!/bin/bash

# 安装一些依赖
sudo apt update
sudo apt install -y python3-virtualenv python3-pip

# 获取 Python3 的次版本号
python3_version=$(python3 -c 'import sys; print(sys.version_info[1])')

if [ -z $python3_version ]; then
    echo -e "\033[31m Could not find python3 version. \033[0m"
    exit
fi

if ! command -v virtualenv &> /dev/null; then
    echo -e "\033[31m Could not find virtualenv command. Please install it.\033[0m"
    exit
fi

if ! command -v pip3 &> /dev/null; then 
    echo -e "\033[31m Could not find pip3 command. Please install it.\033[0m"
    exit
fi

# exit if any errors occur
set -e 

# 使用当前目录进行安装
current_dir=$(pwd)
echo "Installing acados in the current directory: $current_dir"

printf "\n\t--Cloning acados--\n"
# git clone https://github.com/acados/acados.git acados
cd acados
acados_dir=$PWD
# git submodule update --recursive --init
# printf "\n\t--Installing with CMake--\n"
mkdir -p build
cd build
cmake -DACADOS_WITH_QPOASES=ON .. 
# 添加更多可选参数，例如 -DACADOS_WITH_OSQP=OFF/ON -DACADOS_INSTALL_DIR=<path_to_acados_installation_folder> 
make install -j8

printf "\n\t--Setting up python interface--\n"
virtualenv env --python=/usr/bin/python3.$python3_version
source env/bin/activate
pip3 install -e $acados_dir/interfaces/acados_template
pip3 install pyyaml

printf "\n\t--Adding variables to ~/.bashrc--\n"
echo 'export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:'${acados_dir}/lib >> ~/.bashrc
echo "export ACADOS_SOURCE_DIR=$acados_dir" >> ~/.bashrc
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:${acados_dir}/lib
export ACADOS_SOURCE_DIR=$acados_dir

cd acados
acados_dir=$PWD
printf "\n\t--Running an example to test that it works as expected--\n"
source $acados_dir/build/env/bin/activate
cd $acados_dir/examples/acados_python/getting_started
# 自动回答yes安装 t_renderer
yes | python3 minimal_example_closed_loop.py

printf "\nInstallation seems successful. Now you can try building the mpc as described in the readme.\n"

