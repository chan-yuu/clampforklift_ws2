#!/bin/bash
###
 # @Author: CYUN && cyun@tju.enu.cn
 # @Date: 2024-09-21 11:00:22
 # @LastEditors: CYUN && cyun@tju.enu.cn
 # @LastEditTime: 2024-09-21 11:13:58
 # @FilePath: /undefined/home/nvidia/clamp_forklift_ws/lib/install2.sh
 # @Description: 
 # 
 # Copyright (c) 2024 by Tianjin University, All Rights Reserved. 
### 
cd acados
acados_dir=$PWD
printf "\n\t--Running an example to test that it works as expected--\n"
source $acados_dir/build/env/bin/activate
cd $acados_dir/examples/acados_python/getting_started
# 自动回答yes安装 t_renderer
yes | python3 minimal_example_closed_loop.py

printf "\nInstallation seems successful. Now you can try building the mpc as described in the readme.\n"

