#!/bin/sh
# DEC-H OpenPro v6.5 主机模拟回归测试构建与运行（需要 g++ 支持 C++17）
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -DHOST_SIM -I stubs -I ../main/src -I ../main/src/probe test_main.cpp -o test_main.exe
./test_main.exe
