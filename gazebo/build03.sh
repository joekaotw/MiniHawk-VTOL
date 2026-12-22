#!/bin/sh
set -eu
mkdir -p /tmp/minihawk03
g++ -O2 -shared -fPIC gazebo/mh03.cc -o /tmp/minihawk03/libmh03.so \
  $(pkg-config --cflags --libs gz-sim8 gz-plugin2) -std=c++17
